#include "irmv/transport/external_target_transport.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <mutex>
#include <string>
#include <thread>

#include "dds_loop.hpp"
#include "irmv/transport/bounded_channel.hpp"

namespace irmv::transport {
namespace {

namespace wire = irmv::protocol::wire;

// A source slot is only reused after this much silence: four default freshness
// windows. A producer process instance is process-lifetime, so a stream silent
// this long cannot still be an eligible candidate under the default window. If
// a deployment configures a longer freshness, recycling only costs that source
// a fresh slot on its next sample; it can never overwrite another live source.
// Reuse is a diagnostic, not a discovery pressure event.
inline constexpr protocol::TimeUs kSourceSlotHoldUs =
    4 * protocol::kExternalTargetFreshnessUs;

template <typename WireText>
void ToWireText(const protocol::Text64 &source, WireText &target) {
  const std::size_t capacity = target.bytes().size();
  const std::size_t count = std::min<std::size_t>(source.count, capacity);
  target.count(static_cast<std::uint32_t>(count));
  target.bytes().fill(0);
  std::copy_n(source.bytes.begin(), count, target.bytes().begin());
}

bool FromWireText(const wire::Text64 &source, protocol::Text64 &target) {
  const std::size_t count = source.count();
  if (count > target.bytes.size()) {
    return false;
  }
  target.count = static_cast<std::uint32_t>(count);
  target.bytes.fill(0);
  std::copy_n(source.bytes().begin(), count, target.bytes.begin());
  return true;
}

void ToWireJoints(const protocol::JointVector &source,
                  wire::JointVector &target) {
  const std::size_t count =
      std::min<std::size_t>(source.count, protocol::kMaxJoints);
  target.count(static_cast<std::uint32_t>(count));
  target.q().fill(0.0);
  target.dq().fill(0.0);
  target.tau_ff().fill(0.0);
  target.kp().fill(0.0);
  target.kd().fill(0.0);
  std::copy_n(source.q.begin(), count, target.q().begin());
  std::copy_n(source.dq.begin(), count, target.dq().begin());
  std::copy_n(source.tau_ff.begin(), count, target.tau_ff().begin());
  std::copy_n(source.kp.begin(), count, target.kp().begin());
  std::copy_n(source.kd.begin(), count, target.kd().begin());
}

bool FromWireJoints(const wire::JointVector &source,
                    protocol::JointVector &target) {
  const std::size_t count = source.count();
  if (count > protocol::kMaxJoints) {
    return false;
  }
  target.count = static_cast<std::uint32_t>(count);
  target.q.fill(0.0);
  target.dq.fill(0.0);
  target.tau_ff.fill(0.0);
  target.kp.fill(0.0);
  target.kd.fill(0.0);
  std::copy_n(source.q().begin(), count, target.q.begin());
  std::copy_n(source.dq().begin(), count, target.dq.begin());
  std::copy_n(source.tau_ff().begin(), count, target.tau_ff.begin());
  std::copy_n(source.kp().begin(), count, target.kp.begin());
  std::copy_n(source.kd().begin(), count, target.kd.begin());
  return true;
}

// One newest sample per keyed producer, with instance headroom over the fixed
// catalog so an excess identity is seen by the catalog and becomes an
// observable overflow instead of a silently trimmed DDS instance.
template <typename Qos>
void ApplyExternalTargetQos(Qos &qos) {
  const protocol::TopicQos &frozen = protocol::kExternalTargetTopic.qos;
  qos << dds::core::policy::Durability::Volatile()
      << dds::core::policy::History::KeepLast(frozen.history_depth)
      << dds::core::policy::ResourceLimits(
             static_cast<std::int32_t>(protocol::kExternalTargetDdsCapacity),
             static_cast<std::int32_t>(protocol::kExternalTargetDdsCapacity),
             1);
  if (frozen.reliability == protocol::Reliability::Reliable) {
    qos << dds::core::policy::Reliability::Reliable(
        dds::core::Duration::from_microsecs(
            static_cast<int64_t>(frozen.max_blocking_time_us)));
  } else {
    qos << dds::core::policy::Reliability::BestEffort();
  }
}

}  // namespace

namespace external_target_codec {

void ToWire(const protocol::ExternalTarget &source,
            protocol::wire::ExternalTarget &target) {
  target.protocol_version(source.protocol_version);
  target.runtime_id(source.runtime_id);
  target.producer_id(source.producer_id);
  target.sequence(source.sequence);
  target.source_state_seq(source.source_state_seq);
  target.stamp_us(source.stamp_us);
  ToWireText(source.layout_id, target.layout_id());
  ToWireJoints(source.joints, target.joints());
}

bool FromWire(const protocol::wire::ExternalTarget &source,
              protocol::ExternalTarget &target) {
  protocol::ExternalTarget candidate;
  candidate.protocol_version = source.protocol_version();
  candidate.runtime_id = source.runtime_id();
  candidate.producer_id = source.producer_id();
  candidate.sequence = source.sequence();
  candidate.source_state_seq = source.source_state_seq();
  candidate.stamp_us = source.stamp_us();
  if (!FromWireText(source.layout_id(), candidate.layout_id)) {
    return false;
  }
  if (!FromWireJoints(source.joints(), candidate.joints)) {
    return false;
  }
  if (!protocol::IsValidExternalTarget(candidate)) {
    return false;
  }
  target = candidate;
  return true;
}

dds::sub::qos::DataReaderQos ReaderQos() {
  dds::sub::qos::DataReaderQos target;
  ApplyExternalTargetQos(target);
  return target;
}

dds::pub::qos::DataWriterQos WriterQos() {
  dds::pub::qos::DataWriterQos target;
  ApplyExternalTargetQos(target);
  return target;
}

}  // namespace external_target_codec

// Every DDS entity lives here and is created by the constructor, which only
// runs from Start(). The transport thread owns all of them after that: one
// reader, one WaitSet and one thread, with no writer and no discovery claim.
struct ExternalTargetTransport::Impl {
  Impl(std::uint32_t domain, const std::string &interface,
       ExternalTargetTransport &owner)
      : owner(owner),
        participant(
            domain, dds::domain::qos::DomainParticipantQos(), nullptr,
            dds::core::status::StatusMask::none(),
            interface.empty() ? std::string() : InterfaceConfig(interface)),
        subscriber(participant),
        topic(participant, std::string(protocol::kExternalTargetTopic.name)),
        reader(subscriber, topic, external_target_codec::ReaderQos()),
        condition(reader, dds::sub::status::DataState::any()) {
    waitset += condition;
  }

  // The handoff is one fixed slot per full source identity, each a newest-value
  // channel with exactly one producer (the DDS thread) and one consumer (the
  // control thread). A fast source therefore replaces only its own slot.
  struct SourceSlot {
    protocol::Id runtime_id{};
    protocol::Id producer_id{};
    protocol::TimeUs last_received_us{0};
    // Writer-side high-water marks survive drains. They are what prevents an
    // older or duplicate A:10 from replacing an unread A:11 before the catalog
    // ever sees it.
    protocol::Sequence high_sequence{0};
    protocol::Sequence high_source_state_seq{0};
    protocol::TimeUs high_stamp_us{0};
    bool occupied{false};
    LatestValueChannel<ExternalTargetSample> channel;
  };

  void Start() { thread = std::thread(&Impl::Run, this); }

  void Run() {
    while (!stop_requested.load(std::memory_order_relaxed)) {
      bool data_available = false;
      try {
        data_available =
            !waitset.wait(dds::core::Duration::from_millisecs(kWaitTimeoutMs))
                 .empty();
      } catch (const dds::core::TimeoutError &) {
        data_available = false;
      } catch (const std::exception &) {
        MarkPressure();
        owner.read_failures_.fetch_add(1, std::memory_order_relaxed);
        break;
      }
      if (data_available) {
        try {
          ReadSamples();
        } catch (const std::exception &) {
          MarkPressure();
          owner.read_failures_.fetch_add(1, std::memory_order_relaxed);
          break;
        }
      }
      CheckReaderRejections();
    }

    {
      const std::lock_guard<std::mutex> lock(done_mutex);
      finished = true;
    }
    done_cv.notify_all();
    owner.started_.store(false, std::memory_order_release);
  }

  // DDS can reject a sample before the codec ever sees it when the reader's
  // instance or sample resource limit is reached. The total count is the only
  // truthful signal for a source population beyond the configured headroom, so
  // it raises the same fail-closed fence as a codec rejection.
  void CheckReaderRejections() {
    try {
      const auto status = reader.sample_rejected_status();
      const auto total = static_cast<std::uint64_t>(status.total_count());
      if (total > last_reader_rejected_total_) {
        owner.reader_rejected_samples_.fetch_add(
            total - last_reader_rejected_total_, std::memory_order_relaxed);
        last_reader_rejected_total_ = total;
        MarkPressure();
      }
    } catch (const std::exception &) {
      // A status query is diagnostic here; it must not end the read loop.
    }
  }

  void ReadSamples() {
    auto samples =
        reader.select()
            .max_samples(static_cast<int>(protocol::kExternalTargetDdsCapacity))
            .state(dds::sub::status::DataState::any())
            .take();
    for (const auto &sample : samples) {
      if (!sample.info().valid()) {
        continue;
      }
      protocol::ExternalTarget target;
      if (!external_target_codec::FromWire(sample.data(), target)) {
        owner.rejected_samples_.fetch_add(1, std::memory_order_relaxed);
        MarkPressure();
        continue;
      }
      ExternalTargetSample received;
      received.target = target;
      received.received_us = NowUs();
      Publish(received);
    }
  }

  SourceSlot *Find(const ExternalTargetSample &sample) {
    for (SourceSlot &slot : slots) {
      if (slot.occupied && slot.runtime_id == sample.target.runtime_id &&
          slot.producer_id == sample.target.producer_id) {
        return &slot;
      }
    }
    return nullptr;
  }

  SourceSlot *ClaimSlot(protocol::TimeUs now_us) {
    for (SourceSlot &slot : slots) {
      if (!slot.occupied) {
        return &slot;
      }
    }
    // Only a stream that has been silent longer than the hold window may be
    // replaced. A live source is never displaced for a new identity.
    SourceSlot *oldest = nullptr;
    for (SourceSlot &slot : slots) {
      if (oldest == nullptr ||
          slot.last_received_us < oldest->last_received_us) {
        oldest = &slot;
      }
    }
    if (oldest != nullptr &&
        now_us > oldest->last_received_us + kSourceSlotHoldUs) {
      owner.slot_recycles_.fetch_add(1, std::memory_order_relaxed);
      return oldest;
    }
    return nullptr;
  }

  void Publish(const ExternalTargetSample &sample) {
    SourceSlot *slot = Find(sample);
    const bool new_binding = slot == nullptr;
    if (new_binding) {
      slot = ClaimSlot(sample.received_us);
    }
    if (slot == nullptr) {
      owner.slot_pressure_.fetch_add(1, std::memory_order_relaxed);
      MarkPressure();
      return;
    }
    if (new_binding) {
      // A recycled slot still carries its previous key. Rebind it before any
      // ordering check, or a later A would find the slot by A's old key and
      // overwrite the unread B that now belongs there.
      if (!slot->occupied) {
        owner.source_slots_.fetch_add(1, std::memory_order_relaxed);
      }
      slot->occupied = true;
      slot->runtime_id = sample.target.runtime_id;
      slot->producer_id = sample.target.producer_id;
      slot->last_received_us = 0;
      slot->high_sequence = 0;
      slot->high_source_state_seq = 0;
      slot->high_stamp_us = 0;
    } else {
      // High-water ordering is enforced at the handoff, not only later in the
      // catalog: an older or duplicate sample must not replace a newer sample
      // that no consumer has taken yet.
      if (sample.received_us < slot->last_received_us ||
          sample.target.sequence < slot->high_sequence ||
          sample.target.sequence == slot->high_sequence ||
          sample.target.stamp_us < slot->high_stamp_us ||
          sample.target.source_state_seq < slot->high_source_state_seq) {
        owner.stale_samples_.fetch_add(1, std::memory_order_relaxed);
        return;
      }
    }

    bool evicted = false;
    if (!slot->channel.Publish(sample, &evicted)) {
      owner.dropped_samples_.fetch_add(1, std::memory_order_relaxed);
      MarkPressure();
      return;
    }
    slot->last_received_us = sample.received_us;
    slot->high_sequence = sample.target.sequence;
    slot->high_stamp_us = sample.target.stamp_us;
    slot->high_source_state_seq = sample.target.source_state_seq;
    if (evicted) {
      // The same source replaced a sample nobody had taken yet. That is the
      // newest-value contract, not a discovery loss.
      owner.superseded_samples_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  void MarkPressure() {
    owner.discovery_incomplete_.store(true, std::memory_order_relaxed);
  }

  void Stop() {
    stop_requested.store(true, std::memory_order_relaxed);
    if (!thread.joinable()) {
      return;
    }
    {
      std::unique_lock<std::mutex> lock(done_mutex);
      done_cv.wait_for(lock, std::chrono::milliseconds(kStopTimeoutMs),
                       [this] { return finished; });
    }
    thread.join();
  }

  ExternalTargetTransport &owner;
  dds::domain::DomainParticipant participant;
  dds::sub::Subscriber subscriber;
  dds::topic::Topic<wire::ExternalTarget> topic;
  dds::sub::DataReader<wire::ExternalTarget> reader;
  dds::sub::cond::ReadCondition condition;
  dds::core::cond::WaitSet waitset;
  std::array<SourceSlot, protocol::kExternalSourceCapacity> slots{};
  std::thread thread;
  std::atomic<bool> stop_requested{false};
  std::mutex done_mutex;
  std::condition_variable done_cv;
  std::uint64_t last_reader_rejected_total_{0};
  bool finished{false};
};

ExternalTargetTransport::ExternalTargetTransport(
    const configuration::ApplicationConfig &config)
    : ExternalTargetTransport(config.runtime) {}

ExternalTargetTransport::ExternalTargetTransport(
    const configuration::RuntimeConfig &config)
    : domain_(config.dds.domain), interface_(config.dds.interface) {}

ExternalTargetTransport::~ExternalTargetTransport() { Stop(); }

void ExternalTargetTransport::Start() {
  if (impl_) {
    return;
  }
  std::unique_ptr<Impl> impl =
      std::make_unique<Impl>(domain_, interface_, *this);
  impl_ = std::move(impl);
  // A start creates a fresh, empty slot table; the diagnostic must not inherit
  // bindings from a previous run.
  source_slots_.store(0, std::memory_order_relaxed);
  started_.store(true, std::memory_order_release);
  try {
    impl_->Start();
  } catch (...) {
    started_.store(false, std::memory_order_release);
    impl_.reset();
    throw;
  }
}

void ExternalTargetTransport::Stop() {
  if (!impl_) {
    return;
  }
  impl_->Stop();
  impl_.reset();
  started_.store(false, std::memory_order_release);
}

bool ExternalTargetTransport::started() const {
  return started_.load(std::memory_order_acquire);
}

ExternalTargetBatch ExternalTargetTransport::TakeSamples(
    ExternalTargetSample *samples, std::size_t capacity) {
  ExternalTargetBatch batch;
  if (impl_ != nullptr && samples != nullptr && capacity != 0) {
    // One pass over the fixed slots; a source with nothing new costs one atomic
    // load and is left untouched. A caller that provides less room than there
    // are sources leaves the rest in their slots for the next drain instead of
    // losing them.
    for (Impl::SourceSlot &slot : impl_->slots) {
      if (batch.count == capacity) {
        break;
      }
      ExternalTargetSample sample;
      if (slot.channel.TryTake(sample)) {
        samples[batch.count] = sample;
        ++batch.count;
      }
    }
  }
  // Exchange only after the scan: a refusal or loss that happened before or
  // during this drain must travel with the samples it returned, not be consumed
  // and reported on an empty next batch.
  batch.discovery_incomplete =
      discovery_incomplete_.exchange(false, std::memory_order_relaxed);
  return batch;
}

std::uint64_t ExternalTargetTransport::superseded_sample_count() const {
  return superseded_samples_.load(std::memory_order_relaxed);
}

std::uint64_t ExternalTargetTransport::stale_sample_count() const {
  return stale_samples_.load(std::memory_order_relaxed);
}

std::uint64_t ExternalTargetTransport::dropped_sample_count() const {
  return dropped_samples_.load(std::memory_order_relaxed);
}

std::uint64_t ExternalTargetTransport::rejected_sample_count() const {
  return rejected_samples_.load(std::memory_order_relaxed);
}

std::uint64_t ExternalTargetTransport::reader_rejected_sample_count() const {
  return reader_rejected_samples_.load(std::memory_order_relaxed);
}

std::uint64_t ExternalTargetTransport::slot_pressure_count() const {
  return slot_pressure_.load(std::memory_order_relaxed);
}

std::uint64_t ExternalTargetTransport::slot_recycle_count() const {
  return slot_recycles_.load(std::memory_order_relaxed);
}

std::size_t ExternalTargetTransport::source_slot_count() const {
  return source_slots_.load(std::memory_order_relaxed);
}

std::uint64_t ExternalTargetTransport::read_failure_count() const {
  return read_failures_.load(std::memory_order_relaxed);
}

}  // namespace irmv::transport
