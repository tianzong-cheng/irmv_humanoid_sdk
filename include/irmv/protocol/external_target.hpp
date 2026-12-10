#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "irmv/protocol/types.hpp"

// The independent external target feed: the sample a producer publishes as an
// unarmed suggestion, and the frozen endpoint it travels on.
//
// It is deliberately not one of the execution messages and not one of the
// producer lifecycle messages. A producer needs no session, no epoch and no
// preparation number to publish here, and the SDK transport that reads it
// grants nothing: only a later execution request can move the robot.
//
// Two clocks travel with every sample and they mean different things:
//   * `stamp_us` is the producer's host-monotonic send time, carried as
//     provenance and used to reject a sample that was already old when it
//     arrived;
//   * the local receive time is stamped by the SDK transport when it reads the
//     sample and is never taken from the publisher.
// A target is eligible only while both are inside the consumer's freshness
// window; a cached or replayed sample cannot extend either deadline.
namespace irmv::protocol {

// The version of this feed, frozen with the topic below.
inline constexpr std::uint32_t kExternalTargetProtocolVersion = 1;

// How many full source identities the bounded catalog retains. The DDS reader
// is deliberately configured with more instances than this so an excess
// producer reaches the catalog and becomes an observable overflow instead of
// being trimmed silently inside DDS.
inline constexpr std::size_t kExternalSourceCapacity = 8;
inline constexpr std::size_t kExternalTargetDdsCapacity = 64;

// A generous default freshness window: a target and its source state are
// worthless once the producer stopped publishing, but the exact value is a
// deployment setting. Freshness is judged against both the publisher stamp and
// the local receive time by ExternalSourceCatalog.
inline constexpr TimeUs kExternalTargetFreshnessUs = 250'000;

// One complete target frame. `producer_id` is the process instance (a
// process-lifetime random value, not a display name), and `source_state_seq` is
// the state identity the producer actually used to generate the frame, so a
// consumer can trace the target back to the feedback it was computed from.
struct ExternalTarget {
  std::uint32_t protocol_version{kExternalTargetProtocolVersion};
  Id runtime_id{};
  Id producer_id{};
  Sequence sequence{0};
  Sequence source_state_seq{0};
  TimeUs stamp_us{0};
  Text64 layout_id;
  JointVector joints;
};

// Structural validity of one sample, independent of any consumer's runtime,
// layout or freshness window. `stamp_us` is not part of the shape: a zero or
// old stamp is a stale sample, not a malformed one, and the catalog classifies
// it as such.
inline bool IsValidExternalTarget(const ExternalTarget &target) {
  if (target.protocol_version != kExternalTargetProtocolVersion) {
    return false;
  }
  if (target.runtime_id == kNoId || target.producer_id == kNoId) {
    return false;
  }
  // Both sequences are identities, and the default-constructed zero is what a
  // message that was never filled in carries.
  if (target.sequence == 0 || target.source_state_seq == 0) {
    return false;
  }
  if (target.layout_id.count > target.layout_id.bytes.size()) {
    return false;
  }
  const std::uint32_t count = target.joints.count;
  if (count == 0 || count > kMaxJoints) {
    return false;
  }
  for (std::uint32_t index = 0; index < count; ++index) {
    if (!std::isfinite(target.joints.q[index]) ||
        !std::isfinite(target.joints.dq[index]) ||
        !std::isfinite(target.joints.tau_ff[index]) ||
        !std::isfinite(target.joints.kp[index]) ||
        !std::isfinite(target.joints.kd[index])) {
      return false;
    }
  }
  return true;
}

// The frozen endpoint. One newest sample per (runtime, producer) key: the topic
// is keyed by both identities, so a later sample of one producer never
// overwrites another producer's instance. Best effort and volatile are the
// newest-value policy: an older target that lost the race is worthless, and
// waiting for one would only delay the next.
inline constexpr TopicDescriptor kExternalTargetTopic{
    "irmv/v1/external_target",
    {Reliability::BestEffort, Durability::Volatile, 1, 0}};

}  // namespace irmv::protocol
