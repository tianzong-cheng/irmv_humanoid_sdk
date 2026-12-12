#include "irmv/runtime/command_gate.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>

#include "irmv/configuration/config.hpp"
#include "irmv/protocol/types.hpp"
#include "support/check.hpp"

namespace {

using irmv::configuration::LoadConfig;
using irmv::configuration::RuntimeConfig;
using irmv::protocol::FeedbackSnapshot;
using irmv::protocol::Id;
using irmv::protocol::JointCommand;
using irmv::protocol::kProtocolVersion;
using irmv::protocol::RejectReason;
using irmv::protocol::Sequence;
using irmv::protocol::StopReason;
using irmv::protocol::TimeUs;
using irmv::runtime::CommandGate;
using irmv::runtime::GateDecision;
using irmv::runtime::GateResult;

// The fixture timeouts the literals below rely on.
constexpr TimeUs kCommandTimeoutUs = 100'000;
constexpr TimeUs kSourceTimeoutUs = 150'000;
constexpr irmv::protocol::Sequence kOwnerEpoch = 1;

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

Id MakeId(std::uint8_t seed) {
  Id id{};
  id.fill(seed);
  return id;
}

Id RuntimeId() { return MakeId(0x11); }
Id SessionId() { return MakeId(0x22); }
Id ProducerId() { return MakeId(0x33); }
Id OtherProducerId() { return MakeId(0x77); }
Id ForeignRuntimeId() { return MakeId(0x99); }
Id ForeignSessionId() { return MakeId(0x98); }

// A frame of the authorized owner with the identity and epoch the plan example
// authorizes (`Authorize(runtime, session, producer, 1)`).
JointCommand CommandFor(const RuntimeConfig &config) {
  JointCommand command;
  command.protocol_version = kProtocolVersion;
  command.runtime_id = RuntimeId();
  command.session_id = SessionId();
  command.producer_id = ProducerId();
  command.epoch = kOwnerEpoch;
  command.joints.count = static_cast<std::uint32_t>(config.joint_count());
  static_cast<void>(command.layout_id.Assign(config.layout_id));
  return command;
}

// Feeds one owner frame that must be rejected as an invalid owner command and
// verifies that neither the accepted target nor any deadline was refreshed.
int CheckRejectedOwnerFrame(const RuntimeConfig &config, const Id &runtime,
                            const Id &session, const Id &producer,
                            JointCommand frame, RejectReason expected) {
  CommandGate gate(config);
  gate.RecordState(10, 55'000);
  gate.Authorize(runtime, session, producer, 1);

  JointCommand valid = CommandFor(config);
  valid.command_seq = 3;
  valid.source_state_seq = 10;
  CHECK(gate.Accept({valid, 60'000}, 60'000).accepted());
  CHECK(gate.current_target().command_seq == 3);
  CHECK(gate.current_source_generation_us() == 55'000);

  frame.source_state_seq = 10;
  frame.command_seq = 9;
  const GateResult result = gate.Accept({frame, 200'000}, 200'000);
  CHECK(!result.accepted());
  CHECK(result.decision == GateDecision::InvalidOwnerCommand);
  CHECK(result.reason == expected);

  // The rejected frame refreshed nothing: deadline, target and stored source
  // generation time are all unchanged.
  CHECK(gate.last_valid_command_rx_us() == 60'000);
  CHECK(gate.current_source_generation_us() == 55'000);
  CHECK(gate.current_target().command_seq == 3);
  CHECK(gate.ExpireReason(160'000) == StopReason::None);
  CHECK(gate.ExpireReason(160'001) == StopReason::CommandTimeout);

  // Because the rejected frame did not advance the accepted sequence, the same
  // sequence is still usable once the payload is valid again.
  JointCommand retry = valid;
  retry.command_seq = 9;
  CHECK(gate.Accept({retry, 70'000}, 70'000).accepted());
  CHECK(gate.last_valid_command_rx_us() == 70'000);
  return 0;
}

// Arms the optional in-session slew bound with the same rate on every joint.
RuntimeConfig SlewConfig(RuntimeConfig config, double position_rate,
                         double velocity_rate, double torque_rate) {
  config.command_slew_limits.enabled = true;
  for (std::size_t index = 0; index < config.joint_count(); ++index) {
    config.command_slew_limits.position_rate[index] = position_rate;
    config.command_slew_limits.velocity_rate[index] = velocity_rate;
    config.command_slew_limits.torque_rate[index] = torque_rate;
  }
  return config;
}

// The measured state the command-induced torque expression is evaluated at.
FeedbackSnapshot FeedbackFor(const RuntimeConfig &config, double q, double dq) {
  FeedbackSnapshot feedback;
  feedback.count = static_cast<std::uint32_t>(config.joint_count());
  feedback.joints[0].q = q;
  feedback.joints[0].dq = dq;
  return feedback;
}

// Publishes one fresh source-state record for the runtime tick and points the
// command at it, so the slew decision is never pre-empted by source staleness.
void StampSource(CommandGate &gate, JointCommand &command, TimeUs now_us,
                 Sequence *source_seq) {
  ++*source_seq;
  gate.RecordState(*source_seq, now_us > 1'000 ? now_us - 1'000 : 0);
  command.source_state_seq = *source_seq;
}

// A deployment may disable only the command position-target bound. Velocity,
// gain and feed-forward bounds and measured-feedback protection stay in force.
int CheckTargetPositionSwitch() {
  const RuntimeConfig config = LoadConfig("config/fake/run.json");
  CHECK(config.enforce_target_position_limits);
  const auto outside = [](const RuntimeConfig &limits) {
    JointCommand command = CommandFor(limits);
    command.command_seq = 1;
    command.source_state_seq = 10;
    command.joints.q[0] = limits.position_max[0] + 0.5;
    return command;
  };
  {
    CommandGate gate(config);
    gate.RecordState(10, 0);
    gate.Authorize(RuntimeId(), SessionId(), ProducerId(), 1);
    const GateResult result = gate.Accept({outside(config), 1000}, 1000);
    CHECK(!result.accepted());
    CHECK(result.reason == RejectReason::InvalidCommand);
  }
  RuntimeConfig relaxed = config;
  relaxed.enforce_target_position_limits = false;
  {
    CommandGate gate(relaxed);
    gate.RecordState(10, 0);
    gate.Authorize(RuntimeId(), SessionId(), ProducerId(), 1);
    CHECK(gate.Accept({outside(relaxed), 1000}, 1000).accepted());
  }
  {
    CommandGate gate(relaxed);
    gate.RecordState(10, 0);
    gate.Authorize(RuntimeId(), SessionId(), ProducerId(), 1);
    JointCommand fast = outside(relaxed);
    fast.joints.dq[0] = relaxed.target_velocity_limits[0] + 0.5;
    const GateResult result = gate.Accept({fast, 1000}, 1000);
    CHECK(!result.accepted());
    CHECK(result.reason == RejectReason::InvalidCommand);
  }
  return 0;
}

}  // namespace

int main() {
  const RuntimeConfig config = LoadConfig("config/fake/run.json");
  CHECK(config.joint_count() == 2);
  CHECK(config.timeouts.command_us == kCommandTimeoutUs);
  CHECK(config.timeouts.source_state_us == kSourceTimeoutUs);
  CHECK(config.state_window_capacity == 1024);
  CHECK(config.position_max[0] == 2.0);
  CHECK(config.target_velocity_limits[0] == 10.0);
  CHECK(CheckTargetPositionSwitch() == 0);

  const Id runtime = RuntimeId();
  const Id session = SessionId();
  const Id producer = ProducerId();

  // ---- plan example ----
  {
    CommandGate gate(config);
    JointCommand command = CommandFor(config);
    gate.RecordState(10, 1000);
    gate.Authorize(runtime, session, producer, 1);
    command.source_state_seq = 10;
    CHECK(gate.Accept({command, 2000}, 2000).accepted());
    CHECK(!gate.Accept({command, 90000}, 90000).accepted());
    CHECK(gate.ExpireReason(102001) == StopReason::CommandTimeout);
  }

  // ---- sequence monotonicity and the queue wait ----
  {
    CommandGate gate(config);
    gate.RecordState(10, 2'000);
    gate.RecordState(11, 53'000);
    gate.Authorize(runtime, session, producer, 1);

    JointCommand first = CommandFor(config);
    first.source_state_seq = 10;
    first.command_seq = 5;

    // The packet waited in the queue: it is accepted long after it was
    // received, and the validity origin is the transport receive stamp.
    CHECK(gate.Accept({first, 2'000}, 50'000).accepted());
    CHECK(gate.last_valid_command_rx_us() == 2'000);
    CHECK(gate.current_source_generation_us() == 2'000);
    CHECK(gate.ExpireReason(2'000 + kCommandTimeoutUs) == StopReason::None);
    CHECK(gate.ExpireReason(2'001 + kCommandTimeoutUs) ==
          StopReason::CommandTimeout);

    // A repeated sequence is ignored and must not refresh the deadline.
    const GateResult duplicate = gate.Accept({first, 51'000}, 51'000);
    CHECK(!duplicate.accepted());
    CHECK(duplicate.decision == GateDecision::Ignored);
    CHECK(duplicate.reason == RejectReason::StaleRequest);
    CHECK(gate.last_valid_command_rx_us() == 2'000);

    JointCommand older = first;
    older.command_seq = 4;
    CHECK(gate.Accept({older, 52'000}, 52'000).reason ==
          RejectReason::StaleRequest);
    CHECK(gate.last_valid_command_rx_us() == 2'000);

    JointCommand newer = first;
    newer.command_seq = 6;
    newer.source_state_seq = 11;
    CHECK(gate.Accept({newer, 53'000}, 53'000).accepted());
    CHECK(gate.last_valid_command_rx_us() == 53'000);
    CHECK(gate.current_source_generation_us() == 53'000);
    CHECK(gate.ExpireReason(53'000 + kCommandTimeoutUs) == StopReason::None);
    CHECK(gate.ExpireReason(53'001 + kCommandTimeoutUs) ==
          StopReason::CommandTimeout);
  }

  // ---- source state index: unknown, ignored records, stale, fresh ----
  {
    CommandGate gate(config);
    gate.RecordState(10, 1'000);
    // Equal and older sequences are ignored, so the generation time of
    // sequence 10 stays the first recorded one.
    gate.RecordState(10, 2'000);
    gate.RecordState(9, 3'000);
    gate.Authorize(runtime, session, producer, 1);

    JointCommand command = CommandFor(config);

    command.source_state_seq = 9;
    const GateResult unknown = gate.Accept({command, 151'500}, 151'500);
    CHECK(unknown.decision == GateDecision::Ignored);
    CHECK(unknown.reason == RejectReason::StaleSource);
    CHECK(!gate.has_target());
    CHECK(gate.last_valid_command_rx_us() == 0);

    // Sequence 10 is only fresh through its first recorded generation time.
    command.source_state_seq = 10;
    CHECK(gate.Accept({command, 151'500}, 151'500).reason ==
          RejectReason::StaleSource);
    CHECK(!gate.has_target());
    CHECK(gate.last_valid_command_rx_us() == 0);

    gate.RecordState(11, 151'000);
    command.source_state_seq = 11;
    CHECK(gate.Accept({command, 151'500}, 151'500).accepted());
    CHECK(gate.current_source_generation_us() == 151'000);
    CHECK(gate.last_valid_command_rx_us() == 151'500);

    // The command deadline is stricter than the source deadline here, so it
    // wins and is itself strict at the boundary.
    CHECK(gate.ExpireReason(151'500 + kCommandTimeoutUs) == StopReason::None);
    CHECK(gate.ExpireReason(151'501 + kCommandTimeoutUs) ==
          StopReason::CommandTimeout);

    // Freshness accepts exactly source_state_us of age and rejects one
    // microsecond more.
    gate.RecordState(12, 150'000);
    JointCommand boundary_frame = command;
    boundary_frame.source_state_seq = 12;
    boundary_frame.command_seq = 1;
    CHECK(gate.Accept({boundary_frame, 300'000}, 300'000).accepted());
    CHECK(gate.current_source_generation_us() == 150'000);

    JointCommand one_microsecond_late = boundary_frame;
    one_microsecond_late.command_seq = 2;
    const GateResult late =
        gate.Accept({one_microsecond_late, 300'001}, 300'001);
    CHECK(late.decision == GateDecision::Ignored);
    CHECK(late.reason == RejectReason::StaleSource);
    CHECK(gate.last_valid_command_rx_us() == 300'000);
  }

  // ---- eviction of the source index entry keeps the accepted deadlines ----
  {
    CommandGate gate(config);
    gate.RecordState(100, 1'000);
    gate.Authorize(runtime, session, producer, 1);

    JointCommand command = CommandFor(config);
    command.source_state_seq = 100;
    CHECK(gate.Accept({command, 60'000}, 60'000).accepted());
    CHECK(gate.current_source_generation_us() == 1'000);

    // Push the recorded sequence out of the bounded window.
    for (std::uint64_t offset = 1; offset <= config.state_window_capacity + 1;
         ++offset) {
      gate.RecordState(100 + offset, 60'000 + offset);
    }

    // The accepted target still expires at its original generation time.
    CHECK(gate.current_source_generation_us() == 1'000);
    CHECK(gate.last_valid_command_rx_us() == 60'000);
    CHECK(gate.ExpireReason(1'000 + kSourceTimeoutUs) == StopReason::None);
    CHECK(gate.ExpireReason(1'001 + kSourceTimeoutUs) ==
          StopReason::SourceStateTimeout);
    CHECK(gate.ExpireReason(60'001 + kCommandTimeoutUs) ==
          StopReason::CommandTimeout);

    // A new frame for the evicted sequence is rejected as stale source.
    JointCommand evicted = command;
    evicted.command_seq = 1;
    const GateResult after_eviction = gate.Accept({evicted, 200'000}, 200'000);
    CHECK(after_eviction.decision == GateDecision::Ignored);
    CHECK(after_eviction.reason == RejectReason::StaleSource);
    CHECK(gate.current_source_generation_us() == 1'000);
    CHECK(gate.last_valid_command_rx_us() == 60'000);
  }

  // ---- expiry boundaries ----
  {
    CommandGate gate(config);
    gate.RecordState(10, 55'000);
    gate.Authorize(runtime, session, producer, 1);
    JointCommand command = CommandFor(config);
    command.source_state_seq = 10;
    CHECK(gate.Accept({command, 60'000}, 60'000).accepted());
    CHECK(gate.ExpireReason(60'000 + kCommandTimeoutUs) == StopReason::None);
    CHECK(gate.ExpireReason(60'001 + kCommandTimeoutUs) ==
          StopReason::CommandTimeout);

    // A target adopted from an older source expires on its source instead.
    CommandGate source_gate(config);
    source_gate.RecordState(4, 1'000);
    source_gate.Authorize(runtime, session, producer, 1);
    JointCommand sourced = CommandFor(config);
    sourced.source_state_seq = 4;
    CHECK(source_gate.Accept({sourced, 60'000}, 60'000).accepted());
    CHECK(source_gate.ExpireReason(1'000 + kSourceTimeoutUs) ==
          StopReason::None);
    CHECK(source_gate.ExpireReason(1'001 + kSourceTimeoutUs) ==
          StopReason::SourceStateTimeout);
    CHECK(source_gate.ExpireReason(60'001 + kCommandTimeoutUs) ==
          StopReason::CommandTimeout);

    // Nothing authorized: no targets, no deadlines, no ownership.
    CommandGate unowned(config);
    const GateResult result = unowned.Accept({command, 60'000}, 60'000);
    CHECK(result.decision == GateDecision::Ignored);
    CHECK(result.reason == RejectReason::WrongInstance);
    CHECK(!unowned.authorized());
    CHECK(!unowned.has_target());
    CHECK(unowned.last_valid_command_rx_us() == 0);
    CHECK(unowned.ExpireReason(100'000'000) == StopReason::None);
  }

  // ---- revoke, new epoch and ownership reasons ----
  {
    CommandGate gate(config);
    gate.RecordState(10, 1'000);
    gate.Authorize(runtime, session, producer, 1);

    JointCommand first = CommandFor(config);
    first.source_state_seq = 10;
    first.command_seq = 7;
    CHECK(gate.Accept({first, 60'000}, 60'000).accepted());
    CHECK(gate.authorized());
    CHECK(gate.has_target());
    CHECK(gate.ExpireReason(1'001 + kSourceTimeoutUs) ==
          StopReason::SourceStateTimeout);

    gate.Revoke();
    CHECK(!gate.authorized());
    CHECK(!gate.has_target());
    CHECK(gate.last_valid_command_rx_us() == 0);
    CHECK(gate.current_source_generation_us() == 0);
    CHECK(gate.ExpireReason(1'001 + kSourceTimeoutUs) == StopReason::None);
    CHECK(gate.ExpireReason(100'000'000) == StopReason::None);

    JointCommand after_revoke = first;
    after_revoke.command_seq = 8;
    const GateResult revoked = gate.Accept({after_revoke, 61'000}, 61'000);
    CHECK(revoked.decision == GateDecision::Ignored);
    CHECK(revoked.reason == RejectReason::WrongInstance);
    CHECK(!gate.has_target());
    CHECK(gate.last_valid_command_rx_us() == 0);

    // A new epoch starts from a clean sequence state: its first frame is
    // accepted although its command_seq is lower than the sequence accepted
    // before the revoke.
    gate.Authorize(runtime, session, producer, 2);
    CHECK(gate.authorized());
    CHECK(!gate.has_target());

    JointCommand old_epoch = first;
    const GateResult epoch_result = gate.Accept({old_epoch, 62'000}, 62'000);
    CHECK(epoch_result.decision == GateDecision::Ignored);
    CHECK(epoch_result.reason == RejectReason::EpochMismatch);
    CHECK(!gate.has_target());

    JointCommand new_epoch = first;
    new_epoch.epoch = 2;
    new_epoch.command_seq = 3;
    CHECK(gate.Accept({new_epoch, 63'000}, 63'000).accepted());
    CHECK(gate.has_target());
    CHECK(gate.current_target().epoch == 2);
    CHECK(gate.last_valid_command_rx_us() == 63'000);
    CHECK(gate.Accept({new_epoch, 64'000}, 64'000).reason ==
          RejectReason::StaleRequest);

    // Another producer takes over: the old producer is ignored, the new one is
    // accepted even for an already used sequence number.
    const Id other_producer = OtherProducerId();
    gate.Authorize(runtime, session, other_producer, 3);
    JointCommand old_producer = new_epoch;
    old_producer.command_seq = 4;
    old_producer.epoch = 3;
    const GateResult producer_result =
        gate.Accept({old_producer, 65'000}, 65'000);
    CHECK(producer_result.decision == GateDecision::Ignored);
    CHECK(producer_result.reason == RejectReason::WrongInstance);
    CHECK(gate.last_valid_command_rx_us() == 0);

    JointCommand new_producer = old_producer;
    new_producer.producer_id = other_producer;
    new_producer.epoch = 3;
    CHECK(gate.Accept({new_producer, 66'000}, 66'000).accepted());
    CHECK(gate.last_valid_command_rx_us() == 66'000);

    JointCommand foreign_runtime = new_producer;
    foreign_runtime.command_seq = 5;
    foreign_runtime.runtime_id = ForeignRuntimeId();
    CHECK(gate.Accept({foreign_runtime, 67'000}, 67'000).reason ==
          RejectReason::WrongInstance);

    JointCommand foreign_session = new_producer;
    foreign_session.command_seq = 5;
    foreign_session.session_id = ForeignSessionId();
    CHECK(gate.Accept({foreign_session, 67'000}, 67'000).reason ==
          RejectReason::WrongSession);

    JointCommand old_version = new_producer;
    old_version.command_seq = 5;
    old_version.protocol_version = kProtocolVersion + 1;
    const GateResult version_result =
        gate.Accept({old_version, 67'000}, 67'000);
    CHECK(version_result.decision == GateDecision::Ignored);
    CHECK(version_result.reason == RejectReason::Malformed);
    CHECK(gate.last_valid_command_rx_us() == 66'000);

    JointCommand next = new_producer;
    next.command_seq = 5;
    CHECK(gate.Accept({next, 68'000}, 68'000).accepted());
  }

  // ---- foreign and old-context garbage never faults the owner ----
  {
    CommandGate gate(config);
    gate.RecordState(10, 55'000);
    gate.Authorize(runtime, session, producer, 1);

    JointCommand garbage = CommandFor(config);
    garbage.source_state_seq = 10;
    garbage.runtime_id = ForeignRuntimeId();
    garbage.joints.q[0] = kNaN;
    garbage.joints.kp[1] = -1.0;
    garbage.joints.kd[1] = -1.0;
    const GateResult foreign = gate.Accept({garbage, 200'000}, 200'000);
    CHECK(foreign.decision == GateDecision::Ignored);
    CHECK(foreign.reason == RejectReason::WrongInstance);
    CHECK(!gate.has_target());
    CHECK(gate.last_valid_command_rx_us() == 0);
    CHECK(gate.current_source_generation_us() == 0);
    CHECK(gate.ExpireReason(200'000) == StopReason::None);

    JointCommand wrong_epoch = garbage;
    wrong_epoch.runtime_id = runtime;
    wrong_epoch.epoch = 0;
    const GateResult epoch_result =
        gate.Accept({wrong_epoch, 201'000}, 201'000);
    CHECK(epoch_result.decision == GateDecision::Ignored);
    CHECK(epoch_result.reason == RejectReason::EpochMismatch);
    CHECK(!gate.has_target());
    CHECK(gate.last_valid_command_rx_us() == 0);

    JointCommand wrong_producer = garbage;
    wrong_producer.runtime_id = runtime;
    wrong_producer.epoch = 1;
    wrong_producer.producer_id = OtherProducerId();
    CHECK(gate.Accept({wrong_producer, 202'000}, 202'000).reason ==
          RejectReason::WrongInstance);
    CHECK(!gate.has_target());

    // The owner is still fully usable: the foreign garbage neither faulted it
    // nor consumed the sequence number.
    JointCommand good = CommandFor(config);
    good.source_state_seq = 10;
    CHECK(gate.Accept({good, 60'000}, 60'000).accepted());
    CHECK(gate.has_target());
    CHECK(gate.last_valid_command_rx_us() == 60'000);
    CHECK(gate.current_source_generation_us() == 55'000);
    CHECK(gate.ExpireReason(60'001 + kCommandTimeoutUs) ==
          StopReason::CommandTimeout);
  }

  // ---- owner frames that must be rejected as invalid ----
  {
    JointCommand nan_position = CommandFor(config);
    nan_position.joints.q[0] = kNaN;
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer,
                                  nan_position,
                                  RejectReason::InvalidCommand) == 0);

    JointCommand inf_velocity = CommandFor(config);
    inf_velocity.joints.dq[1] = kInf;
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer,
                                  inf_velocity,
                                  RejectReason::InvalidCommand) == 0);

    JointCommand nan_gain = CommandFor(config);
    nan_gain.joints.kd[0] = kNaN;
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer, nan_gain,
                                  RejectReason::InvalidCommand) == 0);

    JointCommand negative_kp = CommandFor(config);
    negative_kp.joints.kp[0] = -1.0;
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer,
                                  negative_kp,
                                  RejectReason::InvalidCommand) == 0);

    JointCommand negative_kd = CommandFor(config);
    negative_kd.joints.kd[1] = -0.5;
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer,
                                  negative_kd,
                                  RejectReason::InvalidCommand) == 0);

    JointCommand other_layout = CommandFor(config);
    CHECK(other_layout.layout_id.Assign("other_layout"));
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer,
                                  other_layout, RejectReason::Malformed) == 0);

    JointCommand short_count = CommandFor(config);
    short_count.joints.count = 1;
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer,
                                  short_count, RejectReason::Malformed) == 0);

    JointCommand zero_count = CommandFor(config);
    zero_count.joints.count = 0;
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer,
                                  zero_count, RejectReason::Malformed) == 0);

    JointCommand huge_count = CommandFor(config);
    huge_count.joints.count = 65;
    CHECK(CheckRejectedOwnerFrame(config, runtime, session, producer,
                                  huge_count, RejectReason::Malformed) == 0);
  }

  // ---- an empty command is classified by ownership before shape ----
  {
    CommandGate gate(config);
    gate.RecordState(10, 55'000);
    gate.Authorize(runtime, session, producer, 1);
    JointCommand valid = CommandFor(config);
    valid.source_state_seq = 10;
    valid.command_seq = 3;
    CHECK(gate.Accept({valid, 60'000}, 60'000).accepted());

    // A foreign empty frame cannot fault the owner: ownership is checked
    // before the payload shape. The accepted target and deadline stay intact.
    JointCommand foreign_empty = valid;
    foreign_empty.producer_id = OtherProducerId();
    foreign_empty.joints.count = 0;
    foreign_empty.command_seq = 9;
    const GateResult foreign = gate.Accept({foreign_empty, 200'000}, 200'000);
    CHECK(foreign.decision == GateDecision::Ignored);
    CHECK(foreign.reason == RejectReason::WrongInstance);
    CHECK(gate.current_target().command_seq == 3);
    CHECK(gate.last_valid_command_rx_us() == 60'000);

    // The current owner's empty frame is an invalid owner command: the runtime
    // latches CommandInvalid immediately rather than waiting for a timeout.
    JointCommand owner_empty = valid;
    owner_empty.joints.count = 0;
    owner_empty.command_seq = 9;
    const GateResult owner = gate.Accept({owner_empty, 200'000}, 200'000);
    CHECK(owner.decision == GateDecision::InvalidOwnerCommand);
    CHECK(owner.reason == RejectReason::Malformed);
    CHECK(gate.current_target().command_seq == 3);
    CHECK(gate.last_valid_command_rx_us() == 60'000);
  }

  // The accepted command is bounded per joint: position targets stay inside
  // the joint limits, target velocity inside target_velocity_limits, gains
  // inside command_limits.kp/kd and the feed-forward term inside
  // command_limits.tau_ff. Equality is accepted; a larger finite magnitude is
  // an invalid owner command, never a clamped or truncated request.
  {
    CommandGate gate(config);
    gate.RecordState(10, 55'000);
    gate.Authorize(runtime, session, producer, 1);

    JointCommand boundary = CommandFor(config);
    boundary.source_state_seq = 10;
    boundary.command_seq = 1;
    boundary.joints.q[0] = config.position_max[0];
    boundary.joints.q[1] = config.position_min[1];
    boundary.joints.dq[0] = config.target_velocity_limits[0];
    boundary.joints.dq[1] = -config.target_velocity_limits[1];
    boundary.joints.kp[0] = config.max_kp[0];
    boundary.joints.kd[1] = config.max_kd[1];
    boundary.joints.tau_ff[1] = config.max_tau_ff[1];
    CHECK(gate.Accept({boundary, 60'000}, 60'000).accepted());

    const auto rejected = [&](const JointCommand &command) {
      const GateResult result = gate.Accept({command, 60'000}, 60'000);
      return !result.accepted() &&
             result.reason == RejectReason::InvalidCommand;
    };

    JointCommand outside = boundary;
    outside.command_seq = 2;
    outside.joints.q[0] = config.position_max[0] + 0.001;
    CHECK(rejected(outside));

    outside = boundary;
    outside.command_seq = 2;
    outside.joints.q[1] = config.position_min[1] - 0.001;
    CHECK(rejected(outside));

    outside = boundary;
    outside.command_seq = 2;
    outside.joints.dq[0] = config.target_velocity_limits[0] + 1.0;
    CHECK(rejected(outside));

    outside = boundary;
    outside.command_seq = 2;
    outside.joints.dq[1] = -config.target_velocity_limits[1] - 1.0;
    CHECK(rejected(outside));

    outside = boundary;
    outside.command_seq = 2;
    outside.joints.kp[0] = config.max_kp[0] + 1.0;
    CHECK(rejected(outside));

    outside = boundary;
    outside.command_seq = 2;
    outside.joints.kd[1] = config.max_kd[1] + 1.0;
    CHECK(rejected(outside));

    outside = boundary;
    outside.command_seq = 2;
    outside.joints.tau_ff[1] = config.max_tau_ff[1] + 1.0;
    CHECK(rejected(outside));
    CHECK(gate.current_target().command_seq == 1);
    CHECK(gate.current_target().source_state_seq == 10);
  }

  // ---- identity, sequence and freshness stages run before payload validation
  // ----
  {
    CommandGate gate(config);
    gate.RecordState(10, 55'000);
    gate.Authorize(runtime, session, producer, 1);

    JointCommand accepted = CommandFor(config);
    accepted.command_seq = 4;
    accepted.source_state_seq = 10;
    CHECK(gate.Accept({accepted, 60'000}, 60'000).accepted());

    // A bad payload with an unknown source state is rejected by the freshness
    // stage, never classified as an owner payload fault.
    JointCommand bad_unknown_source = CommandFor(config);
    bad_unknown_source.command_seq = 5;
    bad_unknown_source.source_state_seq = 999;
    bad_unknown_source.joints.q[0] = kNaN;
    const GateResult unknown_source =
        gate.Accept({bad_unknown_source, 61'000}, 61'000);
    CHECK(unknown_source.decision == GateDecision::Ignored);
    CHECK(unknown_source.reason == RejectReason::StaleSource);

    // A bad payload carrying an already accepted sequence is rejected by the
    // sequence stage.
    JointCommand bad_duplicate = CommandFor(config);
    bad_duplicate.command_seq = 4;
    bad_duplicate.source_state_seq = 10;
    bad_duplicate.joints.kp[0] = -1.0;
    const GateResult duplicate = gate.Accept({bad_duplicate, 62'000}, 62'000);
    CHECK(duplicate.decision == GateDecision::Ignored);
    CHECK(duplicate.reason == RejectReason::StaleRequest);

    // Neither rejection touched the accepted target or any deadline.
    CHECK(gate.current_target().command_seq == 4);
    CHECK(gate.last_valid_command_rx_us() == 60'000);
    CHECK(gate.current_source_generation_us() == 55'000);
  }

  // ---- the source index is clamped to the hard 8192-entry cap ----
  {
    RuntimeConfig wide = config;
    wide.state_window_capacity = 9'000;
    CommandGate gate(wide);
    constexpr TimeUs kNow = 1'000'000;
    for (std::uint64_t seq = 1; seq <= 8'242; ++seq) {
      gate.RecordState(seq, kNow - 1'000);
    }
    gate.Authorize(runtime, session, producer, 1);

    JointCommand newest = CommandFor(wide);
    newest.command_seq = 1;
    newest.source_state_seq = 8'242;
    CHECK(gate.Accept({newest, kNow}, kNow).accepted());

    // With the hard cap the retained window is 51..8242, so 50 is gone even
    // though the configured capacity of 9000 would have kept it.
    JointCommand evicted = CommandFor(wide);
    evicted.command_seq = 2;
    evicted.source_state_seq = 50;
    const GateResult dropped = gate.Accept({evicted, kNow}, kNow);
    CHECK(dropped.decision == GateDecision::Ignored);
    CHECK(dropped.reason == RejectReason::StaleSource);
    CHECK(gate.current_target().command_seq == 1);
  }

  // ---- in-session slew: first frame, position boundary, no refresh ----
  {
    const RuntimeConfig slew = SlewConfig(config, 1.0, 1.0, 1'000.0);
    const FeedbackSnapshot feedback = FeedbackFor(slew, 0.0, 0.0);
    constexpr TimeUs kBase = 10'000'000;
    CommandGate gate(slew);
    Sequence source_seq = 10;
    gate.Authorize(runtime, session, producer, 1);

    // The first frame of the authorization is judged by entry continuity, not
    // by the in-session bound, even though it is far from the measured state.
    JointCommand first = CommandFor(slew);
    first.command_seq = 1;
    first.joints.q[0] = 2.0;
    StampSource(gate, first, kBase, &source_seq);
    CHECK(gate.Accept({first, kBase}, kBase, &feedback).accepted());

    // 0.25 rad in 249999 us is one microsecond short of a 1 rad/s budget.
    gate.BeginCommandBatch();
    JointCommand too_soon = first;
    too_soon.command_seq = 2;
    too_soon.joints.q[0] = 1.75;
    StampSource(gate, too_soon, kBase + 249'999, &source_seq);
    const GateResult early =
        gate.Accept({too_soon, kBase + 249'999}, kBase + 249'999, &feedback);
    CHECK(early.decision == GateDecision::InvalidOwnerCommand);
    CHECK(early.reason == RejectReason::InvalidCommand);
    CHECK(gate.current_target().command_seq == 1);
    CHECK(gate.last_valid_command_rx_us() == kBase);

    // Exactly at the boundary the same sequence is still usable, because the
    // rejected frame advanced neither the sequence nor the slew reference.
    gate.BeginCommandBatch();
    JointCommand boundary = too_soon;
    StampSource(gate, boundary, kBase + 250'000, &source_seq);
    CHECK(gate.Accept({boundary, kBase + 250'000}, kBase + 250'000, &feedback)
              .accepted());
    CHECK(gate.current_target().joints.q[0] == 1.75);

    // A refused target cannot refresh the command deadline or move the target.
    JointCommand over = boundary;
    over.command_seq = 3;
    over.joints.q[0] = 1.50;
    StampSource(gate, over, kBase + 250'000, &source_seq);
    const GateResult refused =
        gate.Accept({over, kBase + 900'000}, kBase + 250'000, &feedback);
    CHECK(refused.reason == RejectReason::InvalidCommand);
    CHECK(gate.current_target().command_seq == 2);
    CHECK(gate.current_target().joints.q[0] == 1.75);
    CHECK(gate.last_valid_command_rx_us() == kBase + 250'000);
    CHECK(gate.ExpireReason(kBase + 250'000 + kCommandTimeoutUs) ==
          StopReason::None);
    CHECK(gate.ExpireReason(kBase + 250'001 + kCommandTimeoutUs) ==
          StopReason::CommandTimeout);

    // The reference is still 1.75 at the later acceptance time, so an equal
    // target is accepted with zero elapsed runtime time.
    JointCommand repeat = over;
    repeat.joints.q[0] = 1.75;
    StampSource(gate, repeat, kBase + 250'000, &source_seq);
    CHECK(gate.Accept({repeat, kBase + 250'001}, kBase + 250'000, &feedback)
              .accepted());
    CHECK(gate.current_target().command_seq == 3);
  }

  // ---- velocity rate, multiple commands in one tick, time boundary ----
  {
    const RuntimeConfig slew = SlewConfig(config, 1'000.0, 1.0, 1'000.0);
    const FeedbackSnapshot feedback = FeedbackFor(slew, 0.0, 0.0);
    constexpr TimeUs kBase = 20'000'000;
    CommandGate gate(slew);
    Sequence source_seq = 20;
    gate.Authorize(runtime, session, producer, 1);

    JointCommand first = CommandFor(slew);
    first.command_seq = 1;
    StampSource(gate, first, kBase, &source_seq);
    CHECK(gate.Accept({first, kBase}, kBase, &feedback).accepted());

    // 0.1 s of budget is 0.1 rad/s of target-velocity change.
    const TimeUs tick = kBase + 100'000;
    gate.BeginCommandBatch();
    JointCommand accepted = first;
    accepted.command_seq = 2;
    accepted.joints.dq[0] = 0.05;
    StampSource(gate, accepted, tick, &source_seq);
    CHECK(gate.Accept({accepted, tick}, tick, &feedback).accepted());

    // A second non-identical command in the same tick is compared with the
    // same committed baseline and budget, so it is accepted and the last
    // in-budget update wins.
    JointCommand batched = accepted;
    batched.command_seq = 3;
    batched.joints.dq[0] = 0.10;
    StampSource(gate, batched, tick, &source_seq);
    CHECK(gate.Accept({batched, tick}, tick, &feedback).accepted());
    CHECK(gate.current_target().command_seq == 3);
    CHECK(gate.current_target().joints.dq[0] == 0.10);

    // The batch cannot chain beyond that one budget: 0.1001 rad/s is outside
    // the 0.1 rad/s interval measured from the committed baseline.
    JointCommand beyond = batched;
    beyond.command_seq = 4;
    beyond.joints.dq[0] = 0.1001;
    StampSource(gate, beyond, tick, &source_seq);
    const GateResult chained = gate.Accept({beyond, tick}, tick, &feedback);
    CHECK(chained.decision == GateDecision::InvalidOwnerCommand);
    CHECK(chained.reason == RejectReason::InvalidCommand);
    CHECK(gate.current_target().command_seq == 3);

    // Repeating the last accepted target in the same tick is harmless.
    JointCommand repeat = batched;
    repeat.command_seq = 4;
    StampSource(gate, repeat, tick, &source_seq);
    CHECK(gate.Accept({repeat, tick}, tick, &feedback).accepted());
    CHECK(gate.current_target().command_seq == 4);

    // The next tick measures from the last accepted target: 0.05 rad/s more
    // needs exactly 50000 us, and one microsecond less is refused.
    gate.BeginCommandBatch();
    JointCommand premature = repeat;
    premature.command_seq = 5;
    premature.joints.dq[0] = 0.15;
    StampSource(gate, premature, tick + 49'999, &source_seq);
    CHECK(gate.Accept({premature, tick + 49'999}, tick + 49'999, &feedback)
              .reason == RejectReason::InvalidCommand);
    CHECK(gate.current_target().command_seq == 4);

    gate.BeginCommandBatch();
    JointCommand exact = premature;
    StampSource(gate, exact, tick + 50'000, &source_seq);
    CHECK(gate.Accept({exact, tick + 50'000}, tick + 50'000, &feedback)
              .accepted());
    CHECK(gate.current_target().joints.dq[0] == 0.15);
  }

  // ---- torque rate catches gain-only and combined target/gain changes ----
  {
    const RuntimeConfig slew = SlewConfig(config, 1'000.0, 1'000.0, 2.0);
    const FeedbackSnapshot feedback = FeedbackFor(slew, 0.0, 0.0);
    constexpr TimeUs kBase = 30'000'000;
    CommandGate gate(slew);
    Sequence source_seq = 30;
    gate.Authorize(runtime, session, producer, 1);

    JointCommand first = CommandFor(slew);
    first.command_seq = 1;
    first.joints.q[0] = 0.1;
    StampSource(gate, first, kBase, &source_seq);
    CHECK(gate.Accept({first, kBase}, kBase, &feedback).accepted());

    // 0.5 s of budget is 1.0 Nm of command-torque change. A gain-only change
    // with the same position target produces exactly that and is accepted.
    const TimeUs tick = kBase + 500'000;
    gate.BeginCommandBatch();
    JointCommand gain = first;
    gain.command_seq = 2;
    gain.joints.kp[0] = 10.0;
    StampSource(gate, gain, tick, &source_seq);
    CHECK(gate.Accept({gain, tick}, tick, &feedback).accepted());
    CHECK(gate.current_target().joints.q[0] == 0.1);

    // A further gain-only change at the same tick exceeds the immutable batch
    // budget: the position and velocity targets are unchanged, so only the
    // torque expression can catch it.
    JointCommand gain_only = gain;
    gain_only.command_seq = 3;
    gain_only.joints.kp[0] = 11.0;
    StampSource(gate, gain_only, tick, &source_seq);
    CHECK(gate.Accept({gain_only, tick}, tick, &feedback).reason ==
          RejectReason::InvalidCommand);
    CHECK(gate.current_target().command_seq == 2);

    // A position target change combined with the gain change is also refused
    // because the combined step exceeds the batch budget even though the
    // position rate alone would allow it.
    JointCommand combined = gain;
    combined.command_seq = 3;
    combined.joints.q[0] = 0.15;
    StampSource(gate, combined, tick, &source_seq);
    CHECK(gate.Accept({combined, tick}, tick, &feedback).reason ==
          RejectReason::InvalidCommand);
    CHECK(gate.current_target().command_seq == 2);

    // The feed-forward term is part of the same expression: 1.0 Nm more over
    // the next 0.5 s is exactly at the boundary.
    gate.BeginCommandBatch();
    JointCommand torque = gain;
    torque.command_seq = 4;
    torque.joints.tau_ff[0] = 1.0;
    StampSource(gate, torque, tick + 500'000, &source_seq);
    CHECK(gate.Accept({torque, tick + 500'000}, tick + 500'000, &feedback)
              .accepted());
    CHECK(gate.current_target().joints.tau_ff[0] == 1.0);
  }

  // ---- reauthorization starts a new slew reference ----
  {
    const RuntimeConfig slew = SlewConfig(config, 1.0, 1'000.0, 1'000.0);
    const FeedbackSnapshot feedback = FeedbackFor(slew, 0.5, 0.0);
    constexpr TimeUs kBase = 40'000'000;
    CommandGate gate(slew);
    Sequence source_seq = 40;
    gate.Authorize(runtime, session, producer, 1);

    JointCommand first = CommandFor(slew);
    first.command_seq = 1;
    StampSource(gate, first, kBase, &source_seq);
    CHECK(gate.Accept({first, kBase}, kBase, &feedback).accepted());
    gate.BeginCommandBatch();
    JointCommand bounded = first;
    bounded.command_seq = 2;
    bounded.joints.q[0] = 0.25;
    StampSource(gate, bounded, kBase + 250'000, &source_seq);
    CHECK(gate.Accept({bounded, kBase + 250'000}, kBase + 250'000, &feedback)
              .accepted());

    // A new epoch has no accepted target of its own: its first frame is the
    // entry frame, so the old target and elapsed time cannot bound it.
    gate.Authorize(runtime, session, producer, 2);
    JointCommand reauthorized = CommandFor(slew);
    reauthorized.epoch = 2;
    reauthorized.command_seq = 1;
    reauthorized.joints.q[0] = 2.0;
    StampSource(gate, reauthorized, kBase + 260'000, &source_seq);
    CHECK(
        gate.Accept({reauthorized, kBase + 260'000}, kBase + 260'000, &feedback)
            .accepted());
    CHECK(gate.current_target().epoch == 2);
    CHECK(gate.current_target().joints.q[0] == 2.0);

    JointCommand after = reauthorized;
    after.command_seq = 2;
    after.joints.q[0] = 1.5;
    StampSource(gate, after, kBase + 260'000, &source_seq);
    CHECK(gate.Accept({after, kBase + 260'000}, kBase + 260'000, &feedback)
              .reason == RejectReason::InvalidCommand);
    CHECK(gate.current_target().joints.q[0] == 2.0);
  }

  // ---- an enabled bound refuses when it cannot be evaluated ----
  {
    const RuntimeConfig slew = SlewConfig(config, 1.0, 1.0, 1'000.0);
    const FeedbackSnapshot feedback = FeedbackFor(slew, 0.0, 0.0);
    CommandGate gate(slew);
    Sequence source_seq = 50;
    gate.Authorize(runtime, session, producer, 1);

    JointCommand first = CommandFor(slew);
    first.command_seq = 1;
    StampSource(gate, first, 50'000'000, &source_seq);
    CHECK(gate.Accept({first, 50'000'000}, 50'000'000, &feedback).accepted());

    gate.BeginCommandBatch();
    JointCommand next = first;
    next.command_seq = 2;
    next.joints.q[0] = 0.1;
    StampSource(gate, next, 50'100'000, &source_seq);
    // No measured state: the bound is not skipped, the frame is refused.
    CHECK(gate.Accept({next, 50'100'000}, 50'100'000).reason ==
          RejectReason::InvalidCommand);
    CHECK(gate.current_target().command_seq == 1);
    CHECK(gate.Accept({next, 50'100'000}, 50'100'000, &feedback).accepted());
  }

  // ---- explicit batch boundary with an unchanged clock stamp ----
  {
    const RuntimeConfig slew = SlewConfig(config, 1.0, 1.0, 10.0);
    const FeedbackSnapshot feedback = FeedbackFor(slew, 0.0, 0.0);
    constexpr TimeUs kBase = 60'000'000;
    const TimeUs tick = kBase + 1'000'000;
    CommandGate gate(slew);
    Sequence source_seq = 70;
    gate.Authorize(runtime, session, producer, 1);

    // kp is non-zero, so a position target change also changes the command
    // torque at this feedback.
    JointCommand first = CommandFor(slew);
    first.command_seq = 1;
    first.joints.kp[0] = 1.0;
    StampSource(gate, first, kBase, &source_seq);
    CHECK(gate.Accept({first, kBase}, kBase, &feedback).accepted());

    // One batch: two different in-budget updates are both accepted, and the
    // last one wins at exactly the 1 rad budget of 1 s.
    gate.BeginCommandBatch();
    JointCommand partial = first;
    partial.command_seq = 2;
    partial.joints.q[0] = 0.5;
    StampSource(gate, partial, tick, &source_seq);
    CHECK(gate.Accept({partial, tick}, tick, &feedback).accepted());
    JointCommand boundary = first;
    boundary.command_seq = 3;
    boundary.joints.q[0] = 1.0;
    StampSource(gate, boundary, tick, &source_seq);
    CHECK(gate.Accept({boundary, tick}, tick, &feedback).accepted());
    CHECK(gate.current_target().command_seq == 3);
    CHECK(gate.current_target().joints.q[0] == 1.0);

    // A distinct tick carrying the same clock stamp starts a new batch with
    // zero elapsed time. This change is inside the previous batch's budget
    // (0.5 rad from its baseline) but not inside the new one from the accepted
    // target, so it must not reuse the stale base or feedback torque.
    gate.BeginCommandBatch();
    JointCommand same_stamp = first;
    same_stamp.command_seq = 4;
    same_stamp.joints.q[0] = 0.5;
    StampSource(gate, same_stamp, tick, &source_seq);
    const GateResult stale_base =
        gate.Accept({same_stamp, tick}, tick, &feedback);
    CHECK(stale_base.decision == GateDecision::InvalidOwnerCommand);
    CHECK(stale_base.reason == RejectReason::InvalidCommand);
    CHECK(gate.current_target().command_seq == 3);
    CHECK(gate.current_target().joints.q[0] == 1.0);
    CHECK(gate.current_target().joints.kp[0] == 1.0);

    // Within the new batch an identical target is still acceptable.
    JointCommand identical = boundary;
    identical.command_seq = 4;
    StampSource(gate, identical, tick, &source_seq);
    CHECK(gate.Accept({identical, tick}, tick, &feedback).accepted());
    CHECK(gate.current_target().command_seq == 4);

    // A further distinct tick at the same stamp must recompute the baseline
    // torque with that tick's feedback. The command is unchanged, so it is
    // accepted; reusing the previous batch's torque would falsely reject it.
    gate.BeginCommandBatch();
    const FeedbackSnapshot moved = FeedbackFor(slew, 0.1, 0.0);
    JointCommand unchanged = boundary;
    unchanged.command_seq = 5;
    StampSource(gate, unchanged, tick, &source_seq);
    CHECK(gate.Accept({unchanged, tick}, tick, &moved).accepted());
    CHECK(gate.current_target().command_seq == 5);
  }

  // ---- without the optional section the gate applies no slew bound ----
  {
    CommandGate gate(config);
    Sequence source_seq = 60;
    gate.Authorize(runtime, session, producer, 1);
    JointCommand first = CommandFor(config);
    first.command_seq = 1;
    first.joints.q[0] = 2.0;
    StampSource(gate, first, 60'000'000, &source_seq);
    CHECK(gate.Accept({first, 60'000'000}, 60'000'000).accepted());
    JointCommand opposite = first;
    opposite.command_seq = 2;
    opposite.joints.q[0] = -2.0;
    StampSource(gate, opposite, 60'000'000, &source_seq);
    CHECK(gate.Accept({opposite, 60'000'000}, 60'000'000).accepted());
  }

  return 0;
}
