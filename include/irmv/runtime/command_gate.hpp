#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "irmv/configuration/config.hpp"
#include "irmv/protocol/types.hpp"

namespace irmv::runtime {

// A payload together with the host receive timestamp of the packet that carried
// it. The timestamp is the transport receive stamp, not the time the payload is
// consumed.
template <typename T>
struct Received {
  T value{};
  protocol::TimeUs rx_us{0};
};

enum class GateDecision : std::uint32_t {
  Accepted = 0,
  Ignored = 1,
  InvalidOwnerCommand = 2,
};

struct GateResult {
  GateDecision decision{GateDecision::Ignored};
  protocol::RejectReason reason{protocol::RejectReason::None};

  bool accepted() const { return decision == GateDecision::Accepted; }

  bool invalid_owner_command() const {
    return decision == GateDecision::InvalidOwnerCommand;
  }
};

// Gates incoming joint commands on ownership, sequence and source freshness,
// and tracks the deadlines of the last accepted target. All times are passed in
// by the caller: the gate reads no clock, allocates nothing and never throws.
//
// The gate stores a const reference to the immutable configuration snapshot,
// which is loaded once at startup and never mutated; the referenced config must
// outlive the gate. The state index, the accepted target and the owner context
// are owned by value and bounded to fixed storage.
class CommandGate {
 public:
  // Hard cap on the source-state index, independent of the configuration.
  static constexpr std::size_t kMaxStateWindowCapacity = 8192;

  explicit CommandGate(const configuration::RuntimeConfig &config);

  // Records a locally generated state snapshot. The index keeps at most
  // min(config.state_window_capacity, kMaxStateWindowCapacity) distinct
  // sequences; sequences that are not strictly newer than the newest recorded
  // one are ignored.
  void RecordState(protocol::Sequence snapshot_seq,
                   protocol::TimeUs generation_us);

  // Takes ownership for the given runtime instance, session, producer and
  // epoch, and clears the accepted target so that the first identity-matching
  // packet of the new epoch is accepted regardless of its command_seq.
  void Authorize(protocol::Id runtime_id, protocol::Id session_id,
                 protocol::Id producer_id, protocol::Sequence epoch);

  // Marks the start of one Tick's command batch. The runtime calls this once
  // per tick before accepting that tick's commands. It discards the per-tick
  // slew snapshot so the first bounded packet snapshots the committed target
  // and the interval since that target was accepted; later packets of the same
  // tick reuse that immutable snapshot. It allocates nothing and does no work
  // when the slew bound is disabled.
  void BeginCommandBatch();

  // Classifies one received packet. Only an Accepted packet refreshes the
  // command deadline, the stored source generation time and the in-session
  // slew reference.
  //
  // `slew_feedback` is the measured state of the tick evaluating the packet. A
  // configured in-session slew bound compares every packet of one tick against
  // the same committed target and the runtime-clock interval since that target
  // was accepted, and needs the same measured state for both command torques.
  // The caller starts that tick with BeginCommandBatch(); a distinct tick is a
  // distinct batch even if it carries the same clock stamp.
  // Several packets of a tick that each stay inside that budget are accepted,
  // so the last one wins without their changes accumulating. The first frame
  // of an authorization is not slew-bounded: entry continuity judges it
  // against the measured state and the output it replaces; further frames of
  // that same tick are bounded against it with a zero interval. The pointer
  // may be null while the bound is disabled or no target exists; a bound that
  // cannot be evaluated refuses the packet instead of being skipped.
  GateResult Accept(const Received<protocol::JointCommand> &packet,
                    protocol::TimeUs now_us,
                    const protocol::FeedbackSnapshot *slew_feedback = nullptr);

  // Deadline of the accepted target, checked in this order: no authorization or
  // no accepted target reports None, the command timeout takes precedence over
  // the source-state timeout. Both comparisons are strict.
  protocol::StopReason ExpireReason(protocol::TimeUs now_us) const;

  // Looks up the generation time of a recorded snapshot sequence. The lookup
  // has no side effect: it neither records nor evicts anything, so a caller can
  // validate a source reference before changing the owner context. A sequence
  // that was never recorded, or whose entry has been evicted, reports false.
  bool GenerationOf(protocol::Sequence snapshot_seq,
                    protocol::TimeUs *generation_us) const;

  // Drops the owner context, the accepted target and all deadlines.
  void Revoke();

  bool authorized() const { return authorized_; }

  bool has_target() const { return has_target_; }

  // Last accepted frame; a default-constructed command while has_target() is
  // false.
  const protocol::JointCommand &current_target() const { return target_; }

  // Transport receive stamp of the last accepted frame, zero while no target
  // has been accepted.
  protocol::TimeUs last_valid_command_rx_us() const {
    return last_valid_rx_us_;
  }

  // Generation time of the source state of the last accepted frame, zero while
  // no target has been accepted. It survives eviction of its index entry.
  protocol::TimeUs current_source_generation_us() const {
    return source_generation_us_;
  }

 private:
  struct StateEntry {
    protocol::Sequence seq{0};
    protocol::TimeUs generation_us{0};
  };

  // Looks up the generation time of a recorded snapshot sequence.
  bool FindGeneration(protocol::Sequence snapshot_seq,
                      protocol::TimeUs *generation_us) const;

  const configuration::RuntimeConfig &config_;
  std::array<StateEntry, kMaxStateWindowCapacity> entries_{};
  std::size_t head_{0};
  std::size_t size_{0};
  std::size_t capacity_{0};
  protocol::Sequence newest_seq_{0};
  bool has_state_{false};

  bool authorized_{false};
  protocol::Id owner_runtime_{};
  protocol::Id owner_session_{};
  protocol::Id owner_producer_{};
  protocol::Sequence owner_epoch_{0};

  protocol::JointCommand target_{};
  bool has_target_{false};
  protocol::Sequence last_command_seq_{0};
  protocol::TimeUs last_valid_rx_us_{0};
  protocol::TimeUs source_generation_us_{0};
  // Runtime tick time of the last accepted target. The in-session slew bound
  // measures from this stamp, never from the transport receive stamp, so a
  // backlogged packet cannot buy extra motion budget. Cleared with the target.
  protocol::TimeUs last_accept_us_{0};

  // Immutable per-tick slew reference. BeginCommandBatch invalidates it; the
  // first packet of the tick that reaches the bound snapshots the committed
  // target and its torque, and every later packet of that tick reuses it. The
  // arrays are bounded by kMaxJoints and allocated only with the object; a
  // disabled configuration never fills them.
  bool slew_batch_valid_{false};
  protocol::TimeUs slew_batch_base_us_{0};
  configuration::JointArray slew_base_position_{};
  configuration::JointArray slew_base_velocity_{};
  configuration::JointArray slew_base_torque_{};
};

}  // namespace irmv::runtime
