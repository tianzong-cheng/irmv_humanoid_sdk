#include <algorithm>
#include <cstddef>

#include "irmv/runtime/execution_fsm.hpp"

namespace irmv::runtime {

// Boot: no motion authorization, zero torque, startup self-check. The boot
// start is stamped on the first tick; the healthy window starts at the first
// tick whose measured state is fully usable and restarts on every unhealthy
// tick. A safety fault latched before this step already left the state.

void ExecutionFsm::EnterBoot(TickScope &scope) {
  boot_started_ = true;
  boot_start_us_ = scope.now_us;
  self_check_start_us_ = scope.now_us;
  motor_wait_expired_ = false;
  boot_window_started_ = false;
  boot_window_start_us_ = 0;
  // A boot starts with no observation history: the grace window of this boot
  // waits for a first frame of every required input, whatever an earlier boot
  // saw.
  observed_ = FeedbackObservation{};
  output_action_ = scope.backend->ReceiveOnly()
                       ? protocol::OutputAction::NoDriveOutput
                       : protocol::OutputAction::ZeroTorque;
}

void ExecutionFsm::LeaveBoot(TickScope &scope) {
  static_cast<void>(scope);
  boot_window_started_ = false;
  boot_window_start_us_ = 0;
}

// Real waits only for first frames. Stale feedback, observed loss and IMU
// faults keep their existing deadlines. Once every motor has reported, give
// the normal self-check its full window, even for a late final motor.
void ExecutionFsm::UpdateMotorWait(protocol::TimeUs now_us,
                                   const hardware::Backend &backend) {
  constexpr protocol::TimeUs kMotorWaitUs = 30'000'000;
  const auto count = std::min(config_.joint_count(), observed_.joints.size());
  const auto end = observed_.joints.begin() + count;
  const bool missing = std::find(observed_.joints.begin(), end, false) != end;
  motor_wait_expired_ = missing && now_us - boot_start_us_ >= kMotorWaitUs;
  if (observed_.waiting_for_motors && !missing) {
    self_check_start_us_ = now_us;
  }
  observed_.waiting_for_motors = missing && !motor_wait_expired_;
  observed_.awaiting_partner.fill(false);
  const auto *pairs = backend.ParallelFeedbackLatest();
  if (!pairs) return;
  const auto bindings = std::min({config_.parallel_bindings.size(),
                                  static_cast<std::size_t>(pairs->count),
                                  pairs->bindings.size()});
  for (std::size_t i = 0; i < bindings; ++i) {
    const auto &slots = config_.parallel_bindings[i].active_slots;
    const auto a = slots[0];
    const auto b = slots[1];
    if (a >= count || b >= count) continue;
    if (pairs->bindings[i].awaiting_partner) {
      observed_.awaiting_partner[a] = !observed_.joints[b];
      observed_.awaiting_partner[b] = !observed_.joints[a];
    } else if (pairs->bindings[i].pair_valid) {
      // The two slots now share the slower motor's frequency estimate.
      const auto start = std::max(observed_.frequency_start_us[a],
                                  observed_.frequency_start_us[b]);
      observed_.frequency_start_us[a] = start;
      observed_.frequency_start_us[b] = start;
    }
  }
}

bool ExecutionFsm::BootReady(TickScope &scope) const {
  if (scope.report->fault) {
    return false;
  }
  const protocol::FeedbackSnapshot &feedback = *scope.feedback;
  const std::size_t joint_count = config_.joint_count();
  if (joint_count == 0 || joint_count > protocol::kMaxJoints ||
      feedback.count != joint_count) {
    return false;
  }
  for (std::size_t index = 0; index < joint_count; ++index) {
    const protocol::JointFeedback &joint = feedback.joints[index];
    if (!joint.valid || !joint.connected) {
      return false;
    }
    if (joint.rx_stamp_us > scope.now_us ||
        scope.now_us - joint.rx_stamp_us > config_.timeouts.feedback_us) {
      return false;
    }
    if (!(joint.freq_hz >= config_.boot.minimum_frequency_hz)) {
      return false;
    }
  }
  if (config_.imu_required) {
    const protocol::ImuFeedback &imu = feedback.imu;
    if (!imu.valid) {
      return false;
    }
    if (imu.rx_stamp_us > scope.now_us ||
        scope.now_us - imu.rx_stamp_us > config_.timeouts.imu_us) {
      return false;
    }
  }
  return true;
}

hardware::TorqueOutput ExecutionFsm::StepBoot(TickScope &scope) {
  if (!boot_started_) {
    boot_started_ = true;
    boot_start_us_ = scope.now_us;
    self_check_start_us_ = scope.now_us;
  }
  output_action_ = protocol::OutputAction::ZeroTorque;
  if (observed_.waiting_for_motors) {
    return ZeroTorqueOutput();
  }
  if (scope.now_us - self_check_start_us_ > config_.boot.deadline_us) {
    const protocol::FaultReport report = MakeFaultReport(
        protocol::FaultReason::BootFailed, protocol::FaultCondition::BootFailed,
        scope.now_us, 0, "boot deadline exceeded");
    ObserveFault(scope, report.details[0]);
    LatchFault(scope, protocol::FaultReason::BootFailed, EventCode::BootFailed,
               report);
    return ZeroTorqueOutput();
  }
  if (BootReady(scope)) {
    if (!boot_window_started_) {
      boot_window_started_ = true;
      boot_window_start_us_ = scope.now_us;
    }
    if (scope.now_us - boot_window_start_us_ >=
        config_.boot.healthy_window_us) {
      if (scope.backend->ReceiveOnly()) {
        scope.out->arm_requested = true;
        boot_window_started_ = false;
        self_check_start_us_ = scope.now_us;
        return ZeroTorqueOutput();
      }
      SetState(protocol::ExecutionState::ZeroTorque, scope,
               EventCode::BootCompleted);
    }
  } else {
    boot_window_started_ = false;
  }
  return ZeroTorqueOutput();
}

protocol::RejectReason ExecutionFsm::BootAllows(
    protocol::Operation operation) const {
  switch (operation) {
    case protocol::Operation::AcquireSession:
      // Session bootstrap is handled before the state gate and is legal in
      // every state, including Boot.
      return protocol::RejectReason::None;
    case protocol::Operation::Damping:
    case protocol::Operation::ZeroTorque:
    case protocol::Operation::Tracking:
    case protocol::Operation::Reset:
    case protocol::Operation::EnterExternal:
      return protocol::RejectReason::InvalidTransition;
  }
  return protocol::RejectReason::InvalidTransition;
}

}  // namespace irmv::runtime
