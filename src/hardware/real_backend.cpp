#include "irmv/hardware/real_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>

namespace irmv::hardware {
namespace {

protocol::TimeUs SteadyNowUs() {
  return static_cast<protocol::TimeUs>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

using configuration::ParallelBindingConfig;
using configuration::ParallelControlSpace;
using kinematics::AxisPair;
using kinematics::Jacobian;
using protocol::JointFeedback;

bool IsAbsent(const JointFeedback &joint) noexcept {
  return !joint.valid && !joint.connected && joint.rx_stamp_us == 0 &&
         joint.error_code == 0 && joint.q == 0.0 && joint.dq == 0.0 &&
         joint.tau_est == 0.0 && joint.freq_hz == 0.0;
}

bool IsFinitePair(const AxisPair &value) noexcept {
  return std::isfinite(value[0]) && std::isfinite(value[1]);
}

// A receive stamp is usable when it was observed and is no older than the
// deployment's feedback timeout. A zero stamp means the driver has not observed
// this joint yet - it is never a measurement of t=0.
//
// The runtime calls Read with the instant the read *started*, and a frame may
// legitimately arrive while the coherent snapshot is being copied. A stamp
// slightly newer than that instant is therefore not a future sample at read
// time; it is judged against the evaluation clock by the safety layer and
// against the later write instant here.
bool IsFreshForRead(protocol::TimeUs stamp_us, protocol::TimeUs now_us,
                    protocol::TimeUs timeout_us) noexcept {
  if (stamp_us == 0) {
    return false;
  }
  if (stamp_us > now_us) {
    return true;
  }
  return now_us - stamp_us <= timeout_us;
}

bool IsFreshForWrite(protocol::TimeUs oldest_stamp_us,
                     protocol::TimeUs newest_stamp_us, protocol::TimeUs now_us,
                     protocol::TimeUs timeout_us) noexcept {
  return oldest_stamp_us != 0 && oldest_stamp_us <= now_us &&
         newest_stamp_us <= now_us && now_us - oldest_stamp_us <= timeout_us;
}

protocol::TimeUs MinStamp(protocol::TimeUs a, protocol::TimeUs b) noexcept {
  return a < b ? a : b;
}

protocol::TimeUs MaxStamp(protocol::TimeUs a, protocol::TimeUs b) noexcept {
  return a > b ? a : b;
}

double ConservativeFrequency(double a, double b) noexcept {
  const bool a_finite = std::isfinite(a) && a >= 0.0;
  const bool b_finite = std::isfinite(b) && b >= 0.0;
  if (a_finite && b_finite) {
    return a < b ? a : b;
  }
  return 0.0;
}

// Copy the calibrated motor observation before a logical-mode read rewrites or
// invalidates the slot it arrived in. The fields keep their own validity, so a
// partner fault cannot erase what the first motor actually measured.
void CaptureMotorAxis(const JointFeedback &joint, protocol::TimeUs now_us,
                      protocol::TimeUs feedback_timeout_us,
                      ParallelAxisFeedback *axis) noexcept {
  *axis = ParallelAxisFeedback{};
  if (!joint.valid || !joint.connected ||
      !IsFreshForRead(joint.rx_stamp_us, now_us, feedback_timeout_us)) {
    return;
  }
  if (std::isfinite(joint.q)) {
    axis->position = joint.q;
    axis->position_valid = true;
  }
  if (std::isfinite(joint.dq)) {
    axis->velocity = joint.dq;
    axis->velocity_valid = true;
  }
  if (std::isfinite(joint.tau_est)) {
    axis->feedback_torque = joint.tau_est;
    axis->feedback_torque_valid = true;
  }
  if (axis->position_valid || axis->velocity_valid ||
      axis->feedback_torque_valid) {
    axis->source = ParallelFeedbackSource::RealMeasured;
  }
}

void CaptureRotor(const RotorFeedbackSample &sample,
                  ParallelRotorFeedback *rotor) noexcept {
  rotor->available = sample.available;
  rotor->position_rad = sample.position_rad;
  rotor->velocity_rad_s = sample.velocity_rad_s;
  rotor->current_a = sample.current_a;
  rotor->rx_stamp_us = sample.rx_stamp_us;
}

void SetFeedbackFault(FeedbackFault &fault, FaultSource source,
                      std::uint32_t index, protocol::TimeUs stamp,
                      protocol::FaultCondition condition,
                      std::string_view message, double value = 0.0,
                      double limit = 0.0) noexcept {
  fault.source = source;
  fault.detail = {};
  fault.detail.joint_index = index;
  fault.detail.sample_stamp_us = stamp;
  fault.detail.condition = condition;
  fault.detail.reason = protocol::FaultReason::FeedbackInvalid;
  fault.detail.observed_value = value;
  fault.detail.limit = limit;
  static_cast<void>(fault.detail.message.Assign(message));
}

bool JointWithinLimits(const JointFeedback &joint, std::size_t axis,
                       const ParallelBindingConfig &config,
                       FeedbackFault &fault) noexcept {
  using protocol::FaultCondition;
  using protocol::FaultReason;
  const auto set = [&](FaultCondition condition, std::string_view message,
                       double value, double limit = 0.0) {
    SetFeedbackFault(fault, FaultSource::Actuator,
                     static_cast<std::uint32_t>(config.active_slots[axis]),
                     joint.rx_stamp_us, condition, message, value, limit);
  };
  if (!std::isfinite(joint.q)) {
    set(FaultCondition::JointFeedbackNonFinite, "q", joint.q);
  } else if (!std::isfinite(joint.dq)) {
    set(FaultCondition::JointFeedbackNonFinite, "dq", joint.dq);
  } else if (!std::isfinite(joint.tau_est)) {
    set(FaultCondition::JointFeedbackNonFinite, "tau_est", joint.tau_est);
  } else if (joint.q < config.actuator_min[axis] ||
             joint.q > config.actuator_max[axis]) {
    set(FaultCondition::JointPositionExceeded,
        "actuator position limit exceeded", joint.q,
        joint.q < config.actuator_min[axis] ? config.actuator_min[axis]
                                            : config.actuator_max[axis]);
    fault.detail.reason = FaultReason::JointPositionExceeded;
  } else if (!(std::abs(joint.dq) <= config.actuator_velocity_limit[axis])) {
    set(FaultCondition::JointVelocityExceeded,
        "actuator velocity limit exceeded", joint.dq,
        config.actuator_velocity_limit[axis]);
    fault.detail.reason = FaultReason::JointVelocityExceeded;
  } else {
    return true;
  }
  return false;
}

// Both actuator samples must be present, observed, fresh, mutually
// synchronized, inside their physical bounds and close the same assembly
// branch. The Jacobian returned by the closure is the one this read owns; a
// later failure never falls back to an older one.
bool AssessPair(const ParallelBindingConfig &config, const JointFeedback &a,
                const JointFeedback &b, protocol::TimeUs now_us,
                protocol::TimeUs feedback_timeout_us, AxisPair *logical,
                Jacobian *jacobian, std::uint32_t binding_index,
                FeedbackFault &fault) noexcept {
  if (!a.valid || !a.connected || !b.valid || !b.connected) {
    // Disconnection, age and driver code survive projection and are observed
    // by runtime. Raw validity does not: pair invalidation sets both flags.
    const bool invalid_a = a.connected && !a.valid;
    const bool invalid_b = b.connected && !b.valid;
    if (invalid_a || invalid_b) {
      const std::size_t axis = invalid_a ? 0 : 1;
      SetFeedbackFault(fault, FaultSource::Actuator,
                       static_cast<std::uint32_t>(config.active_slots[axis]),
                       (invalid_a ? a : b).rx_stamp_us,
                       protocol::FaultCondition::JointFeedbackInvalid,
                       "invalid actuator feedback sample");
    }
    return false;
  }
  const bool fresh_a =
      IsFreshForRead(a.rx_stamp_us, now_us, feedback_timeout_us);
  if (!fresh_a || !IsFreshForRead(b.rx_stamp_us, now_us, feedback_timeout_us)) {
    const std::size_t axis = fresh_a ? 1 : 0;
    const auto stamp = (fresh_a ? b : a).rx_stamp_us;
    SetFeedbackFault(fault, FaultSource::Actuator,
                     static_cast<std::uint32_t>(config.active_slots[axis]),
                     stamp, protocol::FaultCondition::JointFeedbackStale,
                     stamp == 0 ? "actuator feedback timestamp missing"
                                : "stale actuator feedback sample",
                     stamp == 0 ? 0.0 : static_cast<double>(now_us - stamp),
                     static_cast<double>(feedback_timeout_us));
    return false;
  }
  const protocol::TimeUs skew = MaxStamp(a.rx_stamp_us, b.rx_stamp_us) -
                                MinStamp(a.rx_stamp_us, b.rx_stamp_us);
  if (skew > config.max_feedback_skew_us) {
    SetFeedbackFault(fault, FaultSource::Binding, binding_index,
                     MinStamp(a.rx_stamp_us, b.rx_stamp_us),
                     protocol::FaultCondition::Unspecified,
                     "motor feedback skew", static_cast<double>(skew),
                     static_cast<double>(config.max_feedback_skew_us));
    fault.binding_cause = BindingFaultCause::Skew;
    return false;
  }
  if (!JointWithinLimits(a, 0, config, fault) ||
      !JointWithinLimits(b, 1, config, fault)) {
    return false;
  }

  const AxisPair actuators{a.q, b.q};
  const auto solution =
      kinematics::SolveLogicalJoints(config.geometry, actuators, config.seed);
  if (!solution) {
    SetFeedbackFault(fault, FaultSource::Binding, binding_index,
                     MinStamp(a.rx_stamp_us, b.rx_stamp_us),
                     protocol::FaultCondition::Unspecified,
                     "parallel feedback closure failed");
    fault.binding_cause = BindingFaultCause::Closure;
    return false;
  }
  *logical = solution->logical_joints;
  *jacobian = solution->jacobian;
  return true;
}

// Reject the pair as a unit without fabricating an observation. Each slot
// keeps its own connection state, receive stamp, frequency and driver error, so
// a half-observed pair cannot accidentally look like the all-default absence
// the boot grace is allowed to wait on. `zero_values` is used for a
// logical-joint binding, whose motor measurements must never be mistaken for
// logical coordinates.
void InvalidatePair(JointFeedback *a, JointFeedback *b,
                    bool zero_values) noexcept {
  if (zero_values) {
    a->q = 0.0;
    a->dq = 0.0;
    a->tau_est = 0.0;
    b->q = 0.0;
    b->dq = 0.0;
    b->tau_est = 0.0;
  }
  a->valid = false;
  b->valid = false;
}

// J is d(actuators)/d(logical): J * dq_logical = dq_actuator and
// tau_logical = J^T * tau_actuator. The transforms have already succeeded on
// this read's Jacobian; this only writes the derived logical sample into the
// active slots, never repairing it from another sample.
void WriteLogicalFeedback(const AxisPair &logical, const AxisPair &dq_logical,
                          const AxisPair &tau_logical, const JointFeedback &a,
                          const JointFeedback &b, JointFeedback *out_a,
                          JointFeedback *out_b) noexcept {
  const double frequency = ConservativeFrequency(a.freq_hz, b.freq_hz);
  out_a->valid = true;
  out_a->connected = true;
  out_a->q = logical[0];
  out_a->dq = dq_logical[0];
  out_a->tau_est = tau_logical[0];
  out_a->freq_hz = frequency;
  out_a->error_code = a.error_code;
  out_b->valid = true;
  out_b->connected = true;
  out_b->q = logical[1];
  out_b->dq = dq_logical[1];
  out_b->tau_est = tau_logical[1];
  out_b->freq_hz = frequency;
  out_b->error_code = b.error_code;
}

// A requested logical torque becomes a motor torque by solving
// J^T * tau_motor = tau_logical, the same virtual-work relation whose inverse
// produced the logical torque estimate.
bool MapLogicalTorque(const Jacobian &jacobian, const AxisPair &tau_logical,
                      AxisPair *tau_motor) noexcept {
  const auto mapped =
      kinematics::ActuatorTorqueFromLogical(jacobian, tau_logical);
  if (!mapped) {
    return false;
  }
  *tau_motor = *mapped;
  return true;
}

// One physical actuator limit can bind either side of a pair. Scale both
// motor torques by the same factor so direction is preserved; logical and
// direct-motor writes use this same bound, so a direct Backend call cannot
// bypass it.
bool ScalePairToActuatorLimits(const ParallelBindingConfig &config,
                               AxisPair *tau_motor) noexcept {
  if (!IsFinitePair(*tau_motor) ||
      !std::isfinite(config.actuator_torque_limit[0]) ||
      !std::isfinite(config.actuator_torque_limit[1]) ||
      config.actuator_torque_limit[0] < 0.0 ||
      config.actuator_torque_limit[1] < 0.0) {
    return false;
  }
  double scale = 1.0;
  for (int actuator = 0; actuator < 2; ++actuator) {
    const double limit = config.actuator_torque_limit[actuator];
    const double magnitude = std::abs((*tau_motor)[actuator]);
    if (magnitude > limit) {
      scale = std::min(scale, limit / magnitude);
    }
  }
  if (!std::isfinite(scale) || scale < 0.0) {
    return false;
  }
  (*tau_motor)[0] *= scale;
  (*tau_motor)[1] *= scale;
  return true;
}
}  // namespace

RealBackend::RealBackend(const configuration::RuntimeConfig &config,
                         std::unique_ptr<DriverPort> port)
    : config_(config), port_(std::move(port)), bench_clock_(SteadyNowUs) {}

RealBackend::~RealBackend() { Close(); }

void RealBackend::SetStopRequested(std::function<bool()> stop_requested) {
  stop_requested_ = std::move(stop_requested);
}

void RealBackend::SetBenchClock(std::function<protocol::TimeUs()> clock) {
  bench_clock_ = std::move(clock);
}

bool RealBackend::StopRequested() const noexcept {
  if (!stop_requested_) {
    return false;
  }
  try {
    return stop_requested_();
  } catch (...) {
    // An unknown answer must not keep arming: treat it as a stop.
    return true;
  }
}

void RealBackend::ClearPairStates() noexcept {
  for (std::size_t index = 0; index < pair_count_; ++index) {
    pair_states_[index] = PairState{};
  }
}

void RealBackend::ResetPairStates() noexcept {
  for (PairState &state : pair_states_) {
    state = PairState{};
  }
}

void RealBackend::UpdateBenchEvidence() noexcept {
  for (std::size_t index = 0; index < bench_axis_count_; ++index) {
    BenchAxisEvidence &axis = bench_axes_[index];
    if (!axis.disable_accepted) {
      continue;
    }
    const JointHeartbeat &heartbeat = bench_heartbeats_[index];
    if (axis.submit_us == 0 || !heartbeat.observed ||
        heartbeat.rx_stamp_us <= axis.submit_us) {
      continue;
    }
    // The newest post-submit heartbeat decides. A drive may still have
    // reported its pre-disable mode in a frame that crossed the submission, so
    // a non-zero Mode is not permanent: a later fresh Mode=0 qualifies again.
    if (!axis.last_mode_observed ||
        heartbeat.rx_stamp_us > axis.last_mode_rx_us) {
      axis.last_mode_observed = true;
      axis.last_mode = heartbeat.mode;
      axis.last_mode_rx_us = heartbeat.rx_stamp_us;
    }
  }
}

BenchBeginResult RealBackend::BeginBench(protocol::TimeUs now_us) {
  // The latch is process permanence: a second attempt must not re-submit a
  // disable to a drive this process already latched.
  if (bench_latched_) {
    BenchBeginResult existing;
    existing.latched = true;
    existing.attempted = static_cast<std::uint32_t>(bench_axis_count_);
    for (std::size_t index = 0; index < bench_axis_count_; ++index) {
      if (bench_axes_[index].disable_accepted) {
        ++existing.accepted;
      } else {
        ++existing.refused;
      }
    }
    return existing;
  }

  if (phase_ != Phase::Armed) return {};

  // Latch first, before the first physical write. Every configured physical
  // axis is attempted exactly once even when an earlier one refuses or throws.
  bench_latched_ = true;
  bench_axis_count_ = 0;
  bench_axes_ = {};
  bench_heartbeats_ = HeartbeatEvidence{};
  bench_pose_ = BenchPose{};

  BenchBeginResult result;
  result.latched = true;
  if (!config_.hardware || !port_) {
    return result;
  }
  bench_axis_count_ =
      std::min(config_.hardware->joints.size(), protocol::kMaxJoints);
  result.attempted = static_cast<std::uint32_t>(bench_axis_count_);
  for (std::size_t index = 0; index < bench_axis_count_; ++index) {
    const configuration::HardwareJointConfig &joint =
        config_.hardware->joints[index];
    BenchAxisEvidence &axis = bench_axes_[index];
    bool accepted = false;
    bool threw = false;
    try {
      const WriteResult sent = port_->SendMotorCommand(
          joint.bus, joint.motor_id, kDisableMotorCommand);
      accepted = sent.accepted;
    } catch (...) {
      threw = true;
    }
    // The evidence window opens after this axis's own send returned. A single
    // tick-start stamp would let an earlier axis's heartbeat vouch for a later
    // axis that had not been submitted yet. With no usable clock, readiness
    // cannot be established for this axis even if submission succeeded.
    protocol::TimeUs submit_us = 0;
    if (bench_clock_) {
      try {
        submit_us = bench_clock_();
      } catch (...) {
        submit_us = 0;
      }
    }
    axis.submit_us = submit_us >= now_us ? submit_us : 0;
    axis.disable_accepted = accepted;
    if (accepted) {
      ++result.accepted;
    } else if (threw) {
      ++result.threw;
    } else {
      ++result.refused;
    }
  }
  return result;
}

BenchStatus RealBackend::BenchEvidence(protocol::TimeUs now_us) const {
  BenchStatus status;
  status.latched = bench_latched_;
  status.axis_count = static_cast<std::uint32_t>(bench_axis_count_);
  if (!bench_latched_) {
    return status;
  }
  for (std::size_t index = 0; index < bench_axis_count_; ++index) {
    const BenchAxisEvidence &axis = bench_axes_[index];
    status.axes[index] = axis;
    if (!axis.disable_accepted) {
      continue;
    }
    ++status.accepted_count;
    const bool fresh =
        axis.last_mode_observed && axis.last_mode_rx_us <= now_us &&
        now_us - axis.last_mode_rx_us <= config_.timeouts.feedback_us;
    if (axis.last_mode == 0 && fresh) {
      ++status.ready_count;
    }
  }
  status.ready = bench_axis_count_ != 0 &&
                 status.accepted_count == status.axis_count &&
                 status.ready_count == status.axis_count;
  return status;
}

BenchPose RealBackend::BenchPoseLatest() const { return bench_pose_; }

std::string RealBackend::CleanupAfterEnableAttempts(std::size_t attempted) {
  enum class Outcome { Accepted, Refused, Threw, Unknown };
  struct Result {
    Outcome outcome{Outcome::Unknown};
    std::uint32_t code{0};
    std::array<char, 128> error{};
  };

  const auto &joints = config_.hardware->joints;
  const std::size_t count = std::min(attempted, joints.size());

  // Zero first, then disable. Each submission is independent: one refusal or
  // exception must not prevent the remaining axes from being cleaned up. No
  // allocation happens inside these blocks.
  Result zero;
  TorqueOutput zero_output;
  zero_output.count = config_.joint_count();
  try {
    const WriteResult sent = port_->SendTorque(zero_output);
    zero.outcome = sent.accepted ? Outcome::Accepted : Outcome::Refused;
    zero.code = sent.error_code;
  } catch (const std::exception &error) {
    zero.outcome = Outcome::Threw;
    std::snprintf(zero.error.data(), zero.error.size(), "%s", error.what());
  } catch (...) {
    zero.outcome = Outcome::Threw;
    std::snprintf(zero.error.data(), zero.error.size(), "%s",
                  "unknown exception");
  }

  std::array<Result, protocol::kMaxJoints> disables{};
  for (std::size_t index = 0; index < count; ++index) {
    Result &result = disables[index];
    try {
      const WriteResult sent = port_->SendMotorCommand(
          joints[index].bus, joints[index].motor_id, kDisableMotorCommand);
      result.outcome = sent.accepted ? Outcome::Accepted : Outcome::Refused;
      result.code = sent.error_code;
    } catch (const std::exception &error) {
      result.outcome = Outcome::Threw;
      std::snprintf(result.error.data(), result.error.size(), "%s",
                    error.what());
    } catch (...) {
      result.outcome = Outcome::Threw;
      std::snprintf(result.error.data(), result.error.size(), "%s",
                    "unknown exception");
    }
  }

  // Formatting happens only after every submission, so a message allocation
  // failure cannot skip an axis.
  auto describe = [](const std::string &name, const Result &result) {
    switch (result.outcome) {
      case Outcome::Accepted:
        return name + " accepted";
      case Outcome::Refused:
        return name + " refused (code " + std::to_string(result.code) + ")";
      case Outcome::Threw:
        return name + " threw: " + std::string(result.error.data());
      case Outcome::Unknown:
        break;
    }
    return name + " unknown";
  };

  std::string summary = "cleanup under lease: ";
  bool first = true;
  auto append = [&summary, &first](std::string text) {
    if (!first) {
      summary += "; ";
    }
    summary += std::move(text);
    first = false;
  };
  append(describe("zero", zero));
  for (std::size_t index = 0; index < count; ++index) {
    append(describe(joints[index].bus + ":" +
                        std::to_string(joints[index].motor_id) + " disable",
                    disables[index]));
  }
  append("physical state unconfirmed");
  return summary;
}

void RealBackend::Initialize() {
  if (bench_latched_) {
    throw std::runtime_error(
        "the bench latch is permanent; re-enabling the device is refused");
  }
  Close();
  if (!config_.hardware) {
    throw std::runtime_error(
        "the real backend requires a robot hardware table");
  }
  if (!port_) {
    throw std::runtime_error(
        "the real backend was built without a driver port");
  }

  if (config_.hardware->joints.size() != config_.joint_count() ||
      config_.joint_count() > protocol::kMaxJoints) {
    throw std::runtime_error("invalid hardware joint count");
  }

  // The routing table is fixed before any device is opened. Slots address the
  // physical actuator order; an out-of-range, duplicated or overlapping slot
  // cannot be repaired by silently dropping the pair later.
  const auto &bindings = config_.parallel_bindings;
  if (bindings.size() > pair_states_.size() ||
      bindings.size() > kMaxParallelBindings) {
    throw std::runtime_error(
        "the configuration declares too many parallel bindings");
  }
  std::array<bool, protocol::kMaxJoints> used_slots{};
  for (const ParallelBindingConfig &binding : bindings) {
    for (const std::size_t slot : binding.active_slots) {
      if (slot >= config_.joint_count() || slot >= used_slots.size()) {
        throw std::runtime_error(
            "a parallel binding names a slot outside the active joints");
      }
      if (used_slots[slot]) {
        throw std::runtime_error(
            "a physical actuator slot belongs to more than one parallel "
            "binding");
      }
      used_slots[slot] = true;
    }
  }

  // A stop requested before any device work must not open the port at all.
  if (StopRequested()) {
    throw std::runtime_error(
        "the real backend arming was cancelled before opening the device");
  }

  // Lease first: no device is opened and no frame is sent while another process
  // owns the hardware.
  DeviceLease lease = DeviceLease::Acquire(*config_.hardware);
  try {
    port_->Open(*config_.hardware);
  } catch (...) {
    port_->Close();
    throw;
  }

  pair_count_ = bindings.size();
  binding_count_ = bindings.size();
  lease_ = std::move(lease);
  phase_ = Phase::ReceiveOnly;
}

void RealBackend::Arm() {
  if (!ReceiveOnly() || bench_latched_) {
    throw std::runtime_error("real backend is not available for arming");
  }
  phase_ = Phase::Arming;
  // Arming is ordered: zero, then explicit per-motor enable, then zero again.
  // Opening a device enables nothing. A stop observed between submissions, a
  // refused enable or a refused zero frame rolls the start back; after the
  // first enable attempt that includes a best-effort zero and a per-motor
  // disable of every attempted motor, under the lease.
  TorqueOutput zero;
  zero.count = config_.joint_count();
  std::size_t attempted = 0;
  const auto append_cleanup = [&](std::string *message) {
    if (attempted == 0) {
      return;
    }
    *message += "; ";
    try {
      *message += CleanupAfterEnableAttempts(attempted);
    } catch (...) {
      // Every submission already happened before formatting; only the report
      // of it is lost.
      *message += "cleanup summary unavailable";
    }
  };
  try {
    if (StopRequested()) {
      throw std::runtime_error(
          "the real backend arming was cancelled before the initial zero "
          "frame");
    }
    // The first command is an explicit all-zero frame, never a cached non-zero
    // target, and it precedes every enable.
    const WriteResult initial = port_->SendTorque(zero);
    if (!initial.accepted) {
      throw std::runtime_error(
          "the backend could not send the initial zero frame");
    }
    for (const configuration::HardwareJointConfig &joint :
         config_.hardware->joints) {
      if (StopRequested()) {
        throw std::runtime_error(
            "the real backend arming was cancelled before enabling every "
            "motor");
      }
      // Counted before the submission: a throwing enable is an attempted,
      // uncertain motor and still must be disabled during cleanup.
      ++attempted;
      const WriteResult enabled = port_->EnableMotor(joint.bus, joint.motor_id);
      if (!enabled.accepted) {
        throw std::runtime_error("the backend could not enable motor " +
                                 std::to_string(joint.motor_id) + " on " +
                                 joint.bus);
      }
    }
    if (StopRequested()) {
      throw std::runtime_error(
          "the real backend arming was cancelled before the zero frame after "
          "enabling");
    }
    // Zero again after every enable: a drive that latched a non-zero command
    // during the enable sequence is not left holding it.
    const WriteResult written = port_->SendTorque(zero);
    if (!written.accepted) {
      throw std::runtime_error(
          "the backend could not send the zero frame after enabling");
    }
  } catch (const std::exception &error) {
    std::string message = error.what();
    append_cleanup(&message);
    Close();
    throw std::runtime_error(message);
  } catch (...) {
    std::string message =
        "the backend failed while arming with an unknown exception";
    append_cleanup(&message);
    Close();
    throw std::runtime_error(message);
  }

  phase_ = Phase::Armed;
}

const ParallelFeedbackSnapshot *RealBackend::ParallelFeedbackLatest()
    const noexcept {
  if (config_.parallel_bindings.empty()) {
    return nullptr;
  }
  return &parallel_feedback_;
}

std::uint32_t RealBackend::FeedbackFrequencyBinding(
    std::uint32_t slot) const noexcept {
  for (std::size_t index = 0; index < pair_count_; ++index) {
    const auto &slots = config_.parallel_bindings[index].active_slots;
    if (pair_states_[index].usable && (slot == slots[0] || slot == slots[1])) {
      return static_cast<std::uint32_t>(index);
    }
  }
  return protocol::kNoJointIndex;
}

protocol::FeedbackSnapshot RealBackend::Read(protocol::TimeUs now_us) {
  protocol::FeedbackSnapshot snapshot;
  snapshot.count = static_cast<std::uint32_t>(config_.joint_count());
  ClearPairStates();
  feedback_fault_count_ = 0;
  bench_pose_.available = false;
  binding_count_ = config_.parallel_bindings.size();
  parallel_feedback_ = ParallelFeedbackSnapshot{};
  parallel_feedback_.count = static_cast<std::uint32_t>(binding_count_);
  if (phase_ == Phase::Closed || !port_) {
    return snapshot;
  }
  snapshot = port_->ReadLatest();
  RotorFeedbackEvidence rotors{};
  if (binding_count_ != 0) {
    rotors = port_->ReadRotorEvidence();
  }
  if (bench_latched_) {
    bench_heartbeats_ = port_->ReadHeartbeatEvidence();
    UpdateBenchEvidence();
  }
  if (pair_count_ != 0) {
    bench_pose_.available = true;
    const std::uint32_t count =
        std::min<std::uint32_t>(snapshot.count, protocol::kMaxJoints);
    bench_pose_.joint_count = count;
    for (std::uint32_t index = 0; index < count; ++index) {
      bench_pose_.measured_q[index] = snapshot.joints[index].q;
      bench_pose_.joint_valid[index] = snapshot.joints[index].valid;
    }
  }
  if (!config_.hardware) {
    return snapshot;
  }
  const auto &bindings = config_.parallel_bindings;
  for (std::size_t index = 0; index < pair_count_; ++index) {
    const ParallelBindingConfig &binding = bindings[index];
    const std::size_t first = binding.active_slots[0];
    const std::size_t second = binding.active_slots[1];
    ParallelBindingFeedback &group = parallel_feedback_.bindings[index];
    const bool first_in =
        first < snapshot.count && first < protocol::kMaxJoints;
    const bool second_in =
        second < snapshot.count && second < protocol::kMaxJoints;
    if (!first_in && !second_in) {
      continue;
    }
    // Each delivered motor is captured on its own stamp and run timeout, before
    // a logical-mode rewrite or an invalidation can touch the slot it arrived
    // in. A partner that is absent, omitted or stale cannot erase it.
    if (first_in) {
      CaptureMotorAxis(snapshot.joints[first], now_us,
                       config_.timeouts.feedback_us, &group.actuators[0]);
      group.motor_rx_stamp_us[0] = snapshot.joints[first].rx_stamp_us;
      CaptureRotor(rotors[first], &group.rotor[0]);
    }
    if (second_in) {
      CaptureMotorAxis(snapshot.joints[second], now_us,
                       config_.timeouts.feedback_us, &group.actuators[1]);
      group.motor_rx_stamp_us[1] = snapshot.joints[second].rx_stamp_us;
      CaptureRotor(rotors[second], &group.rotor[1]);
    }
    group.motor_stamps_valid = first_in && second_in &&
                               group.motor_rx_stamp_us[0] != 0 &&
                               group.motor_rx_stamp_us[1] != 0;
    if (group.motor_stamps_valid) {
      group.motor_skew_us =
          group.motor_rx_stamp_us[0] > group.motor_rx_stamp_us[1]
              ? group.motor_rx_stamp_us[0] - group.motor_rx_stamp_us[1]
              : group.motor_rx_stamp_us[1] - group.motor_rx_stamp_us[0];
    }
    // The solve needs both slots. A short snapshot keeps the observations it
    // delivered but cannot produce a logical pair or a nonzero write.
    if (!first_in || !second_in || first == second) {
      continue;
    }
    JointFeedback &a = snapshot.joints[first];
    JointFeedback &b = snapshot.joints[second];
    // A pair that has never delivered a frame keeps the documented all-default
    // absence the boot grace waits for; no geometry fabricates an observation.
    if (IsAbsent(a) && IsAbsent(b)) {
      continue;
    }
    PairState &state = pair_states_[index];
    AxisPair logical{};
    FeedbackFault &fault = feedback_faults_[feedback_fault_count_];
    fault.detail.condition = protocol::FaultCondition::None;
    fault.binding_cause = BindingFaultCause::None;
    if (!AssessPair(binding, a, b, now_us, config_.timeouts.feedback_us,
                    &logical, &state.jacobian,
                    static_cast<std::uint32_t>(index), fault)) {
      // Incomplete, old or unsynchronized frames invalidate both slots.
      // Only defer this when every connected motor is otherwise usable.
      using protocol::FaultCondition;
      const bool timing_gap =
          !a.connected || !b.connected ||
          fault.detail.condition == FaultCondition::JointFeedbackStale ||
          fault.binding_cause == BindingFaultCause::Skew;
      const auto usable = [&](const JointFeedback &sample, std::size_t axis) {
        return !sample.connected ||
               (sample.valid && JointWithinLimits(sample, axis, binding, fault));
      };
      group.awaiting_partner = timing_gap && usable(a, 0) && usable(b, 1);
      if (fault.detail.condition != protocol::FaultCondition::None &&
          !(ReceiveOnly() && group.awaiting_partner)) {
        ++feedback_fault_count_;
      }
      InvalidatePair(
          &a, &b, binding.control_space == ParallelControlSpace::LogicalJoint);
      if (bench_pose_.available) {
        bench_pose_.joint_valid[first] = false;
        bench_pose_.joint_valid[second] = false;
      }
      continue;
    }
    const auto dq_logical =
        kinematics::LogicalVelocityFromActuator(state.jacobian, {a.dq, b.dq});
    const auto tau_logical = kinematics::LogicalTorqueFromActuator(
        state.jacobian, {a.tau_est, b.tau_est});
    // The read-only observation is independent of the active control space:
    // the position closure succeeded and each derived field keeps its own
    // validity, so both modes report the same measurements, fields and source.
    state.rx_stamp_us = MinStamp(a.rx_stamp_us, b.rx_stamp_us);
    state.newest_rx_stamp_us = MaxStamp(a.rx_stamp_us, b.rx_stamp_us);
    group.pair_valid = true;
    for (std::size_t side = 0; side < 2; ++side) {
      ParallelAxisFeedback &axis = group.logical_joints[side];
      axis.position = logical[side];
      axis.position_valid = true;
      axis.source = ParallelFeedbackSource::SharedSolverDerived;
      if (dq_logical) {
        axis.velocity = (*dq_logical)[side];
        axis.velocity_valid = true;
      }
      if (tau_logical) {
        axis.feedback_torque = (*tau_logical)[side];
        axis.feedback_torque_valid = true;
      }
    }
    if (binding.control_space == ParallelControlSpace::LogicalJoint &&
        (!dq_logical || !tau_logical)) {
      // Logical output is the control coordinate: the observation above stays
      // read-only, but the active feedback has no usable pair and a nonzero
      // logical command is refused (the old behavior).
      SetFeedbackFault(fault, FaultSource::Binding,
                       static_cast<std::uint32_t>(index), state.rx_stamp_us,
                       protocol::FaultCondition::Unspecified,
                       !dq_logical ? "parallel velocity projection failed"
                                   : "parallel torque projection failed");
      fault.binding_cause = !dq_logical ? BindingFaultCause::VelocityProjection
                                        : BindingFaultCause::TorqueProjection;
      ++feedback_fault_count_;
      InvalidatePair(&a, &b, true);
      if (bench_pose_.available) {
        bench_pose_.joint_valid[first] = false;
        bench_pose_.joint_valid[second] = false;
      }
      continue;
    }
    state.usable = true;
    if (binding.control_space == ParallelControlSpace::LogicalJoint) {
      // The active slots are the logical joints; replace both with task space.
      WriteLogicalFeedback(logical, *dq_logical, *tau_logical, a, b, &a, &b);
    } else {
      // Direct motor control keeps the calibrated motor reading in the active
      // slots; only the pair's slower frequency is shared. An
      // observation-only projection failure above did not invalidate it.
      const double frequency = ConservativeFrequency(a.freq_hz, b.freq_hz);
      a.freq_hz = frequency;
      b.freq_hz = frequency;
    }
    if (bench_pose_.available) {
      // The Bench view always renders the logical layout, whichever coordinate
      // the policy controls.
      bench_pose_.joint_valid[first] = true;
      bench_pose_.joint_valid[second] = true;
      bench_pose_.measured_q[first] = logical[0];
      bench_pose_.measured_q[second] = logical[1];
    }
  }
  return snapshot;
}

void RealBackend::LimitTrackingTorque(protocol::TimeUs now_us,
                                      TorqueOutput &mapped) const {
  // Start at the arming zero. A delayed tick never earns a larger step.
  auto elapsed_us = config_.control_period_us;
  if (last_accepted_.count != 0) {
    elapsed_us = now_us > last_accepted_us_
                     ? std::min(elapsed_us, now_us - last_accepted_us_)
                     : 0;
  }
  const double dt = static_cast<double>(elapsed_us) * 1e-6;
  std::array<double, protocol::kMaxJoints> fraction{};
  for (std::size_t i = 0; i < mapped.count; ++i) {
    const auto &motor = config_.hardware->joints[i];
    // The port divides by the effective reduction ratio after this step.
    const double step =
        motor.torque_slew_rate_nm_s * dt * motor.reduction_ratio;
    const double delta = std::abs(mapped.torque[i] - last_accepted_.torque[i]);
    fraction[i] = motor.torque_slew_rate_nm_s > 0.0 && delta > step
                      ? step / delta
                      : 1.0;
  }
  // Interpolate both actuators along the same segment in motor space.
  for (const auto &pair : config_.parallel_bindings) {
    const auto [a, b] = pair.active_slots;
    fraction[a] = fraction[b] = std::min(fraction[a], fraction[b]);
  }
  for (std::size_t i = 0; i < mapped.count; ++i) {
    if (fraction[i] < 1.0) {
      const double previous = last_accepted_.torque[i];
      mapped.torque[i] = previous + fraction[i] * (mapped.torque[i] - previous);
    }
  }
}

WriteResult RealBackend::Write(protocol::TimeUs now_us,
                               const TorqueOutput &output) {
  WriteResult result;
  if (bench_latched_) {
    // No torque frame may leave this process after the latch, including a zero
    // or damping fallback. The runtime does not call this path in bench.
    result.error_code = kBenchLatchedError;
    return result;
  }
  if (phase_ != Phase::Armed || !port_) {
    result.error_code = kBackendUnavailableError;
    return result;
  }
  if (output.count != config_.joint_count()) {
    result.error_code = kInvalidOutputError;
    return result;
  }
  for (std::size_t index = 0; index < config_.joint_count(); ++index) {
    if (!std::isfinite(output.torque[index])) {
      result.error_code = kInvalidOutputError;
      return result;
    }
  }

  TorqueOutput mapped = output;
  if (config_.hardware) {
    const auto &bindings = config_.parallel_bindings;
    for (std::size_t index = 0; index < pair_count_; ++index) {
      const ParallelBindingConfig &pair = bindings[index];
      const std::size_t first = pair.active_slots[0];
      const std::size_t second = pair.active_slots[1];
      if (first >= output.count || second >= output.count ||
          first >= protocol::kMaxJoints || second >= protocol::kMaxJoints ||
          first == second) {
        result.error_code = kInvalidOutputError;
        return result;
      }
      const bool nonzero =
          output.torque[first] != 0.0 || output.torque[second] != 0.0;
      // Exact zero never depends on geometry or a live sample: it is the
      // documented safe command while a pair is still unavailable.
      if (!nonzero) {
        mapped.torque[first] = 0.0;
        mapped.torque[second] = 0.0;
        continue;
      }
      const PairState &state = pair_states_[index];
      if (!state.usable ||
          !IsFreshForWrite(state.rx_stamp_us, state.newest_rx_stamp_us, now_us,
                           config_.timeouts.feedback_us)) {
        result.error_code = kParallelFeedbackUnavailableError;
        return result;
      }
      AxisPair tau_motor{};
      if (pair.control_space == ParallelControlSpace::LogicalJoint) {
        const AxisPair tau_logical{output.torque[first], output.torque[second]};
        if (!MapLogicalTorque(state.jacobian, tau_logical, &tau_motor)) {
          result.error_code = kParallelMappingError;
          return result;
        }
      } else {
        // A direct motor command stays in its own coordinate; only the common
        // physical cap applies.
        tau_motor = {output.torque[first], output.torque[second]};
      }
      if (!ScalePairToActuatorLimits(pair, &tau_motor)) {
        result.error_code = kParallelMappingError;
        return result;
      }
      mapped.torque[first] = tau_motor[0];
      mapped.torque[second] = tau_motor[1];
    }
  }
  if (output.tracking) {
    LimitTrackingTorque(now_us, mapped);
    // A tracking target of zero can still leave residual motor torque.
    // Require fresh feedback for it just as for a nonzero target.
    for (std::size_t i = 0; i < pair_count_; ++i) {
      const auto [a, b] = config_.parallel_bindings[i].active_slots;
      const auto &state = pair_states_[i];
      if ((mapped.torque[a] != 0.0 || mapped.torque[b] != 0.0) &&
          (!state.usable ||
           !IsFreshForWrite(state.rx_stamp_us, state.newest_rx_stamp_us,
                            now_us, config_.timeouts.feedback_us))) {
        result.error_code = kParallelFeedbackUnavailableError;
        return result;
      }
    }
  }
  result = port_->SendTorque(mapped);
  if (result.accepted) {
    last_accepted_ = mapped;
    last_accepted_us_ = now_us;
  }
  return result;
}

void RealBackend::Close() {
  last_accepted_ = {};
  last_accepted_us_ = 0;
  feedback_fault_count_ = 0;
  if (port_ && (phase_ != Phase::Closed || lease_.held())) {
    port_->Close();
  }
  lease_.Release();
  phase_ = Phase::Closed;
  pair_count_ = 0;
  binding_count_ = 0;
  parallel_feedback_ = ParallelFeedbackSnapshot{};
  ResetPairStates();
}

}  // namespace irmv::hardware
