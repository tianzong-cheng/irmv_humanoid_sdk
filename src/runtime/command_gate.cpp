#include "irmv/runtime/command_gate.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "irmv/runtime/safety.hpp"

namespace irmv::runtime {
namespace {

// Bounds one candidate against the immutable baseline of the current tick.
// Every packet of a tick uses the same baseline and interval, so several
// in-budget updates may be accepted (the last one wins) while their effects
// cannot accumulate into a larger step. The interval is runtime time: the
// caller's tick stamp, not the packet receive stamp, so a delayed or replayed
// packet cannot claim budget. The baseline torque was computed at the same
// measured state as the candidate, which makes a gain-only or combined
// target/gain change part of the torque step instead of bypassing it.
bool WithinSlewLimits(const configuration::RuntimeConfig &config,
                      const protocol::JointCommand &candidate,
                      const protocol::FeedbackSnapshot &feedback,
                      protocol::TimeUs elapsed_us,
                      const configuration::JointArray &baseline_position,
                      const configuration::JointArray &baseline_velocity,
                      const configuration::JointArray &baseline_torque) {
  const std::size_t joint_count = config.joint_count();
  if (joint_count == 0 || joint_count > protocol::kMaxJoints ||
      feedback.count != joint_count) {
    return false;
  }
  const configuration::CommandSlewLimitsConfig &limits =
      config.command_slew_limits;
  const double seconds = static_cast<double>(elapsed_us) / 1'000'000.0;
  for (std::size_t index = 0; index < joint_count; ++index) {
    const double position_step =
        std::fabs(candidate.joints.q[index] - baseline_position[index]);
    if (!(position_step <= limits.position_rate[index] * seconds)) {
      return false;
    }
    const double velocity_step =
        std::fabs(candidate.joints.dq[index] - baseline_velocity[index]);
    if (!(velocity_step <= limits.velocity_rate[index] * seconds)) {
      return false;
    }
    const double torque_step =
        RawTrackingTorque(candidate.joints, feedback, index) -
        baseline_torque[index];
    if (!(std::fabs(torque_step) <= limits.torque_rate[index] * seconds)) {
      return false;
    }
  }
  return true;
}

}  // namespace

CommandGate::CommandGate(const configuration::RuntimeConfig &config)
    : config_(config),
      capacity_(
          std::min(config.state_window_capacity, kMaxStateWindowCapacity)) {}

void CommandGate::RecordState(protocol::Sequence snapshot_seq,
                              protocol::TimeUs generation_us) {
  if (capacity_ == 0) {
    return;
  }
  if (has_state_ && snapshot_seq <= newest_seq_) {
    return;
  }

  const std::size_t tail = (head_ + size_) % capacity_;
  entries_[tail] = StateEntry{snapshot_seq, generation_us};
  if (size_ < capacity_) {
    ++size_;
  } else {
    head_ = (head_ + 1) % capacity_;
  }
  newest_seq_ = snapshot_seq;
  has_state_ = true;
}

bool CommandGate::FindGeneration(protocol::Sequence snapshot_seq,
                                 protocol::TimeUs *generation_us) const {
  if (size_ == 0) {
    return false;
  }
  // Entries are stored in insertion order, so sequence numbers increase from
  // head_ to the end of the array and continue at index 0 once the ring wraps.
  // Each of those two spans is individually sorted, so both are searched as
  // independent segments.
  const std::size_t first_length = std::min(size_, capacity_ - head_);
  const std::size_t lengths[2] = {first_length, size_ - first_length};
  const std::size_t offsets[2] = {head_, 0};
  for (std::size_t segment = 0; segment < 2; ++segment) {
    if (lengths[segment] == 0) {
      continue;
    }
    const StateEntry *begin = entries_.data() + offsets[segment];
    const StateEntry *end = begin + lengths[segment];
    const StateEntry probe{snapshot_seq, 0};
    const StateEntry *found = std::lower_bound(
        begin, end, probe, [](const StateEntry &left, const StateEntry &right) {
          return left.seq < right.seq;
        });
    if (found != end && found->seq == snapshot_seq) {
      *generation_us = found->generation_us;
      return true;
    }
  }
  return false;
}

void CommandGate::Authorize(protocol::Id runtime_id, protocol::Id session_id,
                            protocol::Id producer_id,
                            protocol::Sequence epoch) {
  authorized_ = true;
  owner_runtime_ = runtime_id;
  owner_session_ = session_id;
  owner_producer_ = producer_id;
  owner_epoch_ = epoch;
  target_ = protocol::JointCommand{};
  has_target_ = false;
  last_command_seq_ = 0;
  last_valid_rx_us_ = 0;
  source_generation_us_ = 0;
  last_accept_us_ = 0;
  slew_batch_valid_ = false;
  slew_batch_base_us_ = 0;
}

void CommandGate::BeginCommandBatch() { slew_batch_valid_ = false; }

bool CommandGate::GenerationOf(protocol::Sequence snapshot_seq,
                               protocol::TimeUs *generation_us) const {
  if (generation_us == nullptr) {
    return false;
  }
  return FindGeneration(snapshot_seq, generation_us);
}

GateResult CommandGate::Accept(
    const Received<protocol::JointCommand> &packet, protocol::TimeUs now_us,
    const protocol::FeedbackSnapshot *slew_feedback) {
  const protocol::JointCommand &command = packet.value;
  if (command.protocol_version != protocol::kProtocolVersion) {
    return {GateDecision::Ignored, protocol::RejectReason::Malformed};
  }
  // Ownership first: a foreign or old-context packet is dropped without
  // inspecting its payload, so it can neither fault the owner nor refresh a
  // deadline.
  if (!authorized_) {
    return {GateDecision::Ignored, protocol::RejectReason::WrongInstance};
  }
  if (command.runtime_id != owner_runtime_) {
    return {GateDecision::Ignored, protocol::RejectReason::WrongInstance};
  }
  if (command.session_id != owner_session_) {
    return {GateDecision::Ignored, protocol::RejectReason::WrongSession};
  }
  if (command.epoch != owner_epoch_) {
    return {GateDecision::Ignored, protocol::RejectReason::EpochMismatch};
  }
  if (command.producer_id != owner_producer_) {
    return {GateDecision::Ignored, protocol::RejectReason::WrongInstance};
  }

  if (has_target_ && command.command_seq <= last_command_seq_) {
    return {GateDecision::Ignored, protocol::RejectReason::StaleRequest};
  }

  protocol::TimeUs generation_us = 0;
  if (!FindGeneration(command.source_state_seq, &generation_us) ||
      now_us - generation_us > config_.timeouts.source_state_us) {
    return {GateDecision::Ignored, protocol::RejectReason::StaleSource};
  }

  const protocol::ValidationResult validation =
      ValidateTrackingCommand(config_, command);
  if (!validation.ok) {
    return {GateDecision::InvalidOwnerCommand, validation.reason};
  }

  // In-session slew is opt-in and starts with the first accepted target: the
  // entry frame was judged by the caller's continuity guard instead. The caller
  // marks each runtime tick with BeginCommandBatch(), after which every packet
  // of that tick is compared with the same snapshot of the committed target and
  // the interval since it was accepted, so a batch can move the target by at
  // most one budget even though several in-budget updates may be accepted. A
  // missing measured state or a runtime clock that went backwards refuses the
  // packet, because a bound that cannot be evaluated must not be skipped.
  if (config_.command_slew_limits.enabled && has_target_) {
    if (slew_feedback == nullptr || now_us < last_accept_us_) {
      return {GateDecision::InvalidOwnerCommand,
              protocol::RejectReason::InvalidCommand};
    }
    if (!slew_batch_valid_) {
      const std::size_t joint_count = config_.joint_count();
      if (joint_count == 0 || joint_count > protocol::kMaxJoints ||
          slew_feedback->count != joint_count) {
        return {GateDecision::InvalidOwnerCommand,
                protocol::RejectReason::InvalidCommand};
      }
      slew_batch_valid_ = true;
      slew_batch_base_us_ = last_accept_us_;
      for (std::size_t index = 0; index < joint_count; ++index) {
        slew_base_position_[index] = target_.joints.q[index];
        slew_base_velocity_[index] = target_.joints.dq[index];
        slew_base_torque_[index] =
            RawTrackingTorque(target_.joints, *slew_feedback, index);
      }
    }
    if (now_us < slew_batch_base_us_ ||
        !WithinSlewLimits(config_, command, *slew_feedback,
                          now_us - slew_batch_base_us_, slew_base_position_,
                          slew_base_velocity_, slew_base_torque_)) {
      return {GateDecision::InvalidOwnerCommand,
              protocol::RejectReason::InvalidCommand};
    }
  }

  target_ = command;
  has_target_ = true;
  last_command_seq_ = command.command_seq;
  last_valid_rx_us_ = packet.rx_us;
  source_generation_us_ = generation_us;
  last_accept_us_ = now_us;
  return {GateDecision::Accepted, protocol::RejectReason::None};
}

protocol::StopReason CommandGate::ExpireReason(protocol::TimeUs now_us) const {
  if (!authorized_ || !has_target_) {
    return protocol::StopReason::None;
  }
  if (now_us - last_valid_rx_us_ > config_.timeouts.command_us) {
    return protocol::StopReason::CommandTimeout;
  }
  if (now_us - source_generation_us_ > config_.timeouts.source_state_us) {
    return protocol::StopReason::SourceStateTimeout;
  }
  return protocol::StopReason::None;
}

void CommandGate::Revoke() {
  authorized_ = false;
  owner_runtime_ = protocol::kNoId;
  owner_session_ = protocol::kNoId;
  owner_producer_ = protocol::kNoId;
  owner_epoch_ = 0;
  target_ = protocol::JointCommand{};
  has_target_ = false;
  last_command_seq_ = 0;
  last_valid_rx_us_ = 0;
  source_generation_us_ = 0;
  last_accept_us_ = 0;
  slew_batch_valid_ = false;
  slew_batch_base_us_ = 0;
}

}  // namespace irmv::runtime
