// The external target feed over a real loopback DDS domain: a producer-side
// writer publishes keyed targets while the SDK-side transport reads them, and
// the test verifies the properties the interface promises: independent
// KEEP_LAST 1 per producer instance, local receive timestamps that are not the
// publisher stamp, whole-sample rejection of malformed payloads, per-source
// handoff isolation under a faster second source, and the discovery-pressure
// fence a consumer uses to fail closed.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <dds/dds.hpp>
#include <exception>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>

#include "external_target.hpp"
#include "irmv/configuration/application_config.hpp"
#include "irmv/configuration/config.hpp"
#include "irmv/protocol/external_source_catalog.hpp"
#include "irmv/protocol/external_target.hpp"
#include "irmv/transport/external_target_transport.hpp"
#include "support/check.hpp"

namespace {

namespace wire = irmv::protocol::wire;
using namespace irmv::protocol;
using irmv::configuration::ApplicationConfig;
using irmv::configuration::ConfigOverrides;
using irmv::configuration::LoadApplicationConfig;
using irmv::transport::ExternalTargetSample;
using irmv::transport::ExternalTargetTransport;
using irmv::transport::external_target_codec::ReaderQos;
using irmv::transport::external_target_codec::WriterQos;

constexpr std::uint8_t kRuntimeSeed = 0x40;
constexpr std::uint8_t kProducerASeed = 0x11;
constexpr std::uint8_t kProducerBSeed = 0x22;
constexpr std::uint8_t kIntruderSeed = 0x33;
constexpr std::size_t kJointCount = 7;

Id MakeId(std::uint8_t seed) {
  Id id{};
  for (std::size_t index = 0; index < id.size(); ++index) {
    id[index] = static_cast<std::uint8_t>(seed + index * 3);
  }
  return id;
}

std::uint32_t Domain() {
  if (const char *override_domain = std::getenv("IRMV_TEST_DDS_DOMAIN")) {
    return static_cast<std::uint32_t>(
        std::strtoul(override_domain, nullptr, 10));
  }
  // This test's own band, next to producer_codec_test's fixed 110. It stays
  // outside the scenario allocator's 190..229 band.
  return 111;
}

std::string InterfaceName() {
  const char *interface = std::getenv("IRMV_TEST_DDS_INTERFACE");
  return interface != nullptr && *interface != '\0' ? std::string(interface)
                                                    : std::string("lo");
}

std::string InterfaceConfig() {
  return "<CycloneDDS><Domain><General><Interfaces><NetworkInterface "
         "name=\"" +
         InterfaceName() +
         "\" priority=\"default\"/></Interfaces></General></Domain>"
         "</CycloneDDS>";
}

TimeUs NowUs() {
  return static_cast<TimeUs>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

void SetText(wire::Text64 &target, std::string_view value) {
  target.count(static_cast<std::uint32_t>(value.size()));
  target.bytes().fill(0);
  std::copy(value.begin(), value.end(), target.bytes().begin());
}

wire::ExternalTarget MakeWire(std::uint8_t producer, Sequence sequence,
                              TimeUs stamp_us, std::string_view layout) {
  wire::ExternalTarget target;
  target.protocol_version(kExternalTargetProtocolVersion);
  target.runtime_id(MakeId(kRuntimeSeed));
  target.producer_id(MakeId(producer));
  target.sequence(sequence);
  target.source_state_seq(100 + sequence);
  target.stamp_us(stamp_us);
  SetText(target.layout_id(), layout);
  target.joints().count(static_cast<std::uint32_t>(kJointCount));
  for (std::size_t index = 0; index < kJointCount; ++index) {
    const double value = static_cast<double>(producer) + 0.01 * index;
    target.joints().q()[index] = value;
    target.joints().dq()[index] = value * 0.1;
    target.joints().tau_ff()[index] = value * 0.2;
    target.joints().kp()[index] = value * 10.0;
    target.joints().kd()[index] = value * 0.5;
  }
  return target;
}

bool SameId(const Id &left, const Id &right) { return left == right; }

// The frozen policies carry one newest sample per keyed producer and bounded
// headroom over the catalog so an excess identity can still reach the catalog.
template <typename Qos>
bool HasExternalTargetPolicies(const Qos &qos) {
  const auto reliability =
      qos.template policy<dds::core::policy::Reliability>();
  const auto durability = qos.template policy<dds::core::policy::Durability>();
  const auto history = qos.template policy<dds::core::policy::History>();
  const auto limits = qos.template policy<dds::core::policy::ResourceLimits>();
  return reliability.kind() ==
             dds::core::policy::ReliabilityKind::BEST_EFFORT &&
         durability.kind() == dds::core::policy::DurabilityKind::VOLATILE &&
         history.kind() == dds::core::policy::HistoryKind::KEEP_LAST &&
         history.depth() == 1 &&
         limits.max_samples() ==
             static_cast<std::int32_t>(kExternalTargetDdsCapacity) &&
         limits.max_instances() ==
             static_cast<std::int32_t>(kExternalTargetDdsCapacity) &&
         limits.max_samples_per_instance() == 1;
}

struct Received {
  bool saw_a{false};
  bool saw_b{false};
  bool saw_intruder{false};
  Sequence a_sequence{0};
  Sequence b_sequence{0};
  TimeUs a_received_us{0};
  TimeUs b_received_us{0};
  TimeUs a_stamp_us{0};
  TimeUs b_stamp_us{0};
  bool pressure{false};

  void Drain(ExternalTargetTransport &transport, TimeUs test_start_us) {
    std::array<ExternalTargetSample, kExternalTargetDdsCapacity> samples;
    const auto batch = transport.TakeSamples(samples.data(), samples.size());
    pressure = pressure || batch.discovery_incomplete;
    for (std::size_t index = 0; index < batch.count; ++index) {
      const ExternalTargetSample &sample = samples[index];
      if (sample.received_us < test_start_us) {
        continue;
      }
      if (SameId(sample.target.producer_id, MakeId(kProducerASeed))) {
        if (!saw_a || sample.target.sequence >= a_sequence) {
          saw_a = true;
          a_sequence = sample.target.sequence;
          a_received_us = sample.received_us;
          a_stamp_us = sample.target.stamp_us;
        }
      } else if (SameId(sample.target.producer_id, MakeId(kProducerBSeed))) {
        if (!saw_b || sample.target.sequence >= b_sequence) {
          saw_b = true;
          b_sequence = sample.target.sequence;
          b_received_us = sample.received_us;
          b_stamp_us = sample.target.stamp_us;
        }
      } else if (SameId(sample.target.producer_id, MakeId(kIntruderSeed))) {
        saw_intruder = true;
      }
    }
  }
};

template <typename Send, typename Poll>
bool RepeatUntil(Send send, Poll poll, int timeout_ms = 3'000) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    send();
    if (poll()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return poll();
}

}  // namespace

int main() {
  CHECK(HasExternalTargetPolicies(ReaderQos()));
  CHECK(HasExternalTargetPolicies(WriterQos()));

  const std::uint32_t domain = Domain();
  ConfigOverrides overrides;
  overrides.dds_domain = domain;
  ApplicationConfig config =
      LoadApplicationConfig("config/fake/run.json", overrides);
  config.runtime.dds.interface = InterfaceName();

  // The runtime slice owns a RuntimeConfig, not an ApplicationConfig; the
  // reader-only transport accepts either snapshot and owns no DDS entity before
  // Start.
  ExternalTargetTransport runtime_config_transport(config.runtime);
  CHECK(!runtime_config_transport.started());

  const TimeUs test_start_us = NowUs();
  ExternalTargetTransport transport(config);
  CHECK(!transport.started());
  {
    ExternalTargetSample sample;
    const auto empty = transport.TakeSamples(&sample, 1);
    CHECK(empty.count == 0);
    CHECK(!empty.discovery_incomplete);
  }
  transport.Start();
  CHECK(transport.started());

  // A second participant is the remote producer this test talks to.
  dds::domain::DomainParticipant participant(
      domain, dds::domain::qos::DomainParticipantQos(), nullptr,
      dds::core::status::StatusMask::none(), InterfaceConfig());
  dds::pub::Publisher publisher(participant);
  dds::topic::Topic<wire::ExternalTarget> topic(
      participant, std::string(kExternalTargetTopic.name));
  dds::pub::DataWriter<wire::ExternalTarget> writer(publisher, topic,
                                                    WriterQos());

  const TimeUs a_stamp = (std::max)(test_start_us, NowUs());
  const TimeUs b_stamp = (std::max)(test_start_us, NowUs());
  const wire::ExternalTarget a1 =
      MakeWire(kProducerASeed, 1, a_stamp, "layout-a");
  const wire::ExternalTarget b1 =
      MakeWire(kProducerBSeed, 1, b_stamp, "layout-a");

  // If the topic were unkeyed, the writer's KEEP_LAST 1 would leave only one
  // of these two samples and the other producer could never be seen.
  Received received;
  const bool both_seen = RepeatUntil(
      [&]() {
        writer.write(a1);
        writer.write(b1);
      },
      [&]() {
        received.Drain(transport, test_start_us);
        return received.saw_a && received.saw_b;
      });
  CHECK(both_seen);
  CHECK(received.a_stamp_us == a_stamp);
  CHECK(received.b_stamp_us == b_stamp);
  CHECK(received.a_received_us >= test_start_us);
  CHECK(received.b_received_us >= test_start_us);
  CHECK(received.a_received_us <= NowUs() + 100'000);
  CHECK(received.b_received_us <= NowUs() + 100'000);
  // The consumer timestamp is the local read time, never the publisher stamp.
  CHECK(received.a_received_us != a_stamp || received.b_received_us != b_stamp);
  std::cout << "[external_target_dds_test] domain=" << domain
            << " interface=" << InterfaceName()
            << " a_rx=" << received.a_received_us
            << " b_rx=" << received.b_received_us << " a_stamp=" << a_stamp
            << " b_stamp=" << b_stamp << '\n';

  // A's newer sample must survive a fast B flood while the consumer is not
  // taking: per-source handoff slots keep one newest sample each, so B's rate
  // cannot evict A's already-buffered target.
  const TimeUs a2_stamp = NowUs();
  const wire::ExternalTarget a2 =
      MakeWire(kProducerASeed, 2, a2_stamp, "layout-a");
  writer.write(a2);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  for (Sequence sequence = 2; sequence < 600; ++sequence) {
    writer.write(MakeWire(kProducerBSeed, sequence, NowUs(), "layout-a"));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  received = Received{};
  received.Drain(transport, test_start_us);
  CHECK(received.saw_a);
  CHECK(received.a_sequence == 2);
  CHECK(received.saw_b);
  CHECK(received.b_sequence >= 2);
  std::cout << "[external_target_dds_test] after B flood a_seq="
            << received.a_sequence << " b_seq=" << received.b_sequence << '\n';

  // A malformed payload is rejected whole, counted, and raises the pressure
  // fence the consumer turns into a fail-closed selection.
  const wire::ExternalTarget invalid =
      MakeWire(kIntruderSeed, 12345, NowUs(), "layout-a");
  wire::ExternalTarget invalid_wire = invalid;
  invalid_wire.protocol_version(99);
  bool pressure_seen = false;
  const bool rejected = RepeatUntil(
      [&]() { writer.write(invalid_wire); },
      [&]() {
        Received probe;
        probe.Drain(transport, test_start_us);
        pressure_seen = pressure_seen || probe.pressure;
        return transport.rejected_sample_count() > 0 && pressure_seen;
      });
  CHECK(rejected);
  CHECK(transport.rejected_sample_count() > 0);
  CHECK(pressure_seen);
  Received invalid_probe;
  invalid_probe.Drain(transport, test_start_us);
  CHECK(!invalid_probe.saw_intruder);
  std::cout << "[external_target_dds_test] rejected="
            << transport.rejected_sample_count()
            << " pressure_fence=" << pressure_seen << '\n';

  // Fresh live samples of both full identities feed the catalog end to end:
  // both are eligible, so a keypress-time enumeration is ambiguous rather than
  // a pick, and each exact-ID lookup still returns its own newest sample.
  Text64 layout;
  CHECK(layout.Assign("layout-a"));
  ExternalSourceCatalog catalog(MakeId(kRuntimeSeed), layout, 10'000'000);
  bool catalog_saw_a = false;
  bool catalog_saw_b = false;
  std::array<ExternalTargetSample, kExternalTargetDdsCapacity> samples;
  const bool catalog_fed = RepeatUntil(
      [&]() {
        writer.write(MakeWire(kProducerASeed, 3, NowUs(), "layout-a"));
        writer.write(MakeWire(kProducerBSeed, 700, NowUs(), "layout-a"));
      },
      [&]() {
        const auto batch =
            transport.TakeSamples(samples.data(), samples.size());
        if (batch.discovery_incomplete) {
          catalog.MarkDiscoveryIncomplete();
        }
        for (std::size_t index = 0; index < batch.count; ++index) {
          const auto result =
              catalog.Offer(samples[index].target, samples[index].received_us);
          if (result == ExternalOfferResult::Accepted ||
              result == ExternalOfferResult::Replaced) {
            catalog_saw_a =
                catalog_saw_a || SameId(samples[index].target.producer_id,
                                        MakeId(kProducerASeed));
            catalog_saw_b =
                catalog_saw_b || SameId(samples[index].target.producer_id,
                                        MakeId(kProducerBSeed));
          }
        }
        return catalog_saw_a && catalog_saw_b;
      });
  CHECK(catalog_fed);
  CHECK(catalog.size() == 2);
  CHECK(catalog.Select(NowUs()).kind == ExternalSelectionKind::Ambiguous);
  ExternalSourceView latest;
  CHECK(catalog.LatestFor(MakeId(kProducerASeed), NowUs(), &latest));
  CHECK(latest.target.sequence >= 3);
  CHECK(catalog.LatestFor(MakeId(kProducerBSeed), NowUs(), &latest));
  CHECK(latest.target.sequence >= 700);

  transport.Stop();
  CHECK(!transport.started());
  std::cout << "[external_target_dds_test] all live cases passed on domain "
            << domain << '\n';
  return 0;
}
