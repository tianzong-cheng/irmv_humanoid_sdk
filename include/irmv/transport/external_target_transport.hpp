#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <dds/dds.hpp>
#include <memory>
#include <string>

#include "external_target.hpp"
#include "irmv/configuration/application_config.hpp"
#include "irmv/configuration/config.hpp"
#include "irmv/protocol/external_target.hpp"

// The SDK side of the independent external target feed: one reader on
// `irmv/v1/external_target`, owned by one transport thread.
//
// Direction and ownership are deliberately narrow. Producer processes publish;
// this transport only reads. It creates no writer, claims no source and draws
// no conclusion from DDS discovery - being listed as a matched endpoint is not
// evidence that a source is usable. The consumer's catalog decides eligibility.
//
// The transport thread is the only DDS owner. It decodes each sample whole,
// rejects a malformed payload instead of partially applying it, stamps the
// local monotonic receive time at that point, and publishes the sample into a
// per-source handoff slot. The slots are keyed by the same full identity as the
// topic, so an arbitrarily fast second producer can replace only its own unread
// sample and can never evict an already-buffered sample of another source.
//
// The control thread calls `TakeSamples`, which copies at most one newest
// sample per source out of those slots. Neither direction performs a DDS call
// from the control thread and neither allocates or locks in the runtime tick.
//
// Pressure is not hidden. A rejected sample, a handoff failure, a read failure
// or a new identity that found no source slot increments its own counter and
// raises the batch's `discovery_incomplete` fence; a consumer turns that into
// `ExternalSourceCatalog::MarkDiscoveryIncomplete()` so selection fails closed
// instead of guessing from a partial list.
namespace irmv::transport {

// One decoded target plus the trusted local receive timestamp. The publisher's
// `target.stamp_us` is preserved untouched inside `target`.
struct ExternalTargetSample {
  protocol::ExternalTarget target;
  protocol::TimeUs received_us{0};
};

// One drain. `count` samples were copied into the caller's array;
// `discovery_incomplete` reports pressure accumulated since the previous take,
// including pressure raised while this drain was scanning, and is cleared by
// this call. The cumulative counters below remain available for diagnostics.
struct ExternalTargetBatch {
  std::size_t count{0};
  bool discovery_incomplete{false};
};

namespace external_target_codec {

// Sample and endpoint conversion between the protocol type and the generated
// wire type from protocol/external_target.idl. ToWire copies an already
// validated value and clamps the joint count; FromWire trusts nothing and
// returns false with `target` untouched for a payload the protocol cannot
// accept.
void ToWire(const protocol::ExternalTarget &source,
            protocol::wire::ExternalTarget &target);
bool FromWire(const protocol::wire::ExternalTarget &source,
              protocol::ExternalTarget &target);

// The frozen endpoint policies: best effort, volatile, KEEP_LAST 1 per keyed
// producer instance, with `kExternalTargetDdsCapacity` instance headroom over
// the catalog and one sample per instance. Exposed so a producer-side writer
// and the live interoperability test use exactly the policies the transport
// reads.
dds::sub::qos::DataReaderQos ReaderQos();
dds::pub::qos::DataWriterQos WriterQos();

}  // namespace external_target_codec

class ExternalTargetTransport {
 public:
  // Stores the DDS domain and interface of the configuration snapshot; the
  // referenced configuration need not outlive the transport. No DDS entity is
  // created before Start(). Both overloads exist because the runtime owns a
  // RuntimeConfig while the application owns an ApplicationConfig, and the
  // reader only needs the DDS section either way.
  explicit ExternalTargetTransport(
      const configuration::ApplicationConfig &config);
  explicit ExternalTargetTransport(const configuration::RuntimeConfig &config);
  ~ExternalTargetTransport();

  ExternalTargetTransport(const ExternalTargetTransport &) = delete;
  ExternalTargetTransport &operator=(const ExternalTargetTransport &) = delete;

  // Creates the participant, the reader and the transport thread. Idempotent;
  // throws dds::core::Error when any of them cannot be created.
  void Start();

  // Asks the transport thread to stop and joins it. Idempotent, safe on a
  // transport that was never started, and also called by the destructor.
  void Stop();

  bool started() const;

  // Copies the newest unread sample of each source into the caller's array and
  // returns this drain's count and pressure fence. Never blocks, never touches
  // DDS and never allocates. Called only by the consumer thread and never
  // concurrently with Stop().
  ExternalTargetBatch TakeSamples(ExternalTargetSample *samples,
                                  std::size_t capacity);

  // A valid decoded sample replaced an unread older sample of the same source.
  // That is the declared newest-value loss, not a discovery pressure event.
  std::uint64_t superseded_sample_count() const;
  // An older or duplicate sample of an already stored source was refused at the
  // handoff high-water mark, so it could not overwrite a newer unread sample.
  // Stale data, not a discovery pressure event.
  std::uint64_t stale_sample_count() const;
  // A valid sample could not be stored in its per-source handoff slot.
  std::uint64_t dropped_sample_count() const;
  // A payload failed the codec and was discarded whole.
  std::uint64_t rejected_sample_count() const;
  // DDS itself rejected a sample (for example the reader's instance or sample
  // resource limit was reached). This is the backstop for a source count beyond
  // the reader's configured headroom.
  std::uint64_t reader_rejected_sample_count() const;
  // A new full identity arrived with every source slot still live, so it could
  // not be represented. This is the key-churn/overflow pressure the catalog
  // fence must see.
  std::uint64_t slot_pressure_count() const;
  // A silent source's slot was rebound to a new full identity after the hold
  // window. Diagnostic only.
  std::uint64_t slot_recycle_count() const;
  // Number of handoff slots currently bound to a source identity. Writer-side
  // ownership makes this a safe approximate diagnostic for tests.
  std::size_t source_slot_count() const;
  // A read or WaitSet call failed and ended the transport loop.
  std::uint64_t read_failure_count() const;

 private:
  struct Impl;

  std::uint32_t domain_{0};
  std::string interface_;
  std::unique_ptr<Impl> impl_;
  std::atomic<bool> started_{false};
  std::atomic<bool> discovery_incomplete_{false};
  std::atomic<std::uint64_t> superseded_samples_{0};
  std::atomic<std::uint64_t> stale_samples_{0};
  std::atomic<std::uint64_t> dropped_samples_{0};
  std::atomic<std::uint64_t> rejected_samples_{0};
  std::atomic<std::uint64_t> reader_rejected_samples_{0};
  std::atomic<std::uint64_t> slot_pressure_{0};
  std::atomic<std::uint64_t> slot_recycles_{0};
  std::atomic<std::size_t> source_slots_{0};
  std::atomic<std::uint64_t> read_failures_{0};
};

}  // namespace irmv::transport
