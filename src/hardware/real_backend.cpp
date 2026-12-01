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

using configuration::ParallelAnkleConfig;
using protocol::JointFeedback;

bool IsAbsent(const JointFeedback &joint) noexcept {
  return !joint.valid && !joint.connected && joint.rx_stamp_us == 0 &&
         joint.error_code == 0 && joint.q == 0.0 && joint.dq == 0.0 &&
         joint.tau_est == 0.0 && joint.freq_hz == 0.0;
}

bool IsFinitePair(const AnklePair &value) noexcept {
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

bool JointWithinLimits(const JointFeedback &joint, int axis,
                       const ParallelAnkleConfig &config) noexcept {
  if (!std::isfinite(joint.q) || !std::isfinite(joint.dq) ||
      !std::isfinite(joint.tau_est)) {
    return false;
  }
  if (joint.q < config.actuator_min[axis] ||
      joint.q > config.actuator_max[axis]) {
    return false;
  }
  return std::abs(joint.dq) <= config.actuator_velocity_limit[axis];
}

// Both actuator samples must be present, observed, fresh, mutually
// synchronized, inside their physical bounds and close the same assembly
// branch. The Jacobian returned by the closure is the one this read owns; a
// later failure never falls back to an older one.
bool AssessPair(const ParallelAnkleConfig &config, const JointFeedback &a,
                const JointFeedback &b, protocol::TimeUs now_us,
                protocol::TimeUs feedback_timeout_us, AnklePair *pr,
                AnkleJacobian *jacobian) noexcept {
  if (!a.valid || !a.connected || !b.valid || !b.connected) {
    return false;
  }
  if (a.error_code != 0 || b.error_code != 0) {
    return false;
  }
  if (!IsFreshForRead(a.rx_stamp_us, now_us, feedback_timeout_us) ||
      !IsFreshForRead(b.rx_stamp_us, now_us, feedback_timeout_us)) {
    return false;
  }
  const protocol::TimeUs skew = a.rx_stamp_us > b.rx_stamp_us
                                    ? a.rx_stamp_us - b.rx_stamp_us
                                    : b.rx_stamp_us - a.rx_stamp_us;
  if (skew > config.max_feedback_skew_us) {
    return false;
  }
  if (!JointWithinLimits(a, 0, config) || !JointWithinLimits(b, 1, config)) {
    return false;
  }

  const AnklePair ab{a.q, b.q};
  const auto solution = SolveAnkleForward(config.geometry, ab, config.seed);
  if (!solution) {
    return false;
  }
  *pr = solution->pr;
  *jacobian = solution->jacobian;
  return true;
}

// Reject the pair as a unit without fabricating an observation. Each slot
// keeps its own connection state, receive stamp, frequency and driver error, so
// a half-observed pair cannot accidentally look like the all-default absence
// the boot grace is allowed to wait on. `zero_values` is used for a PR pair,
// whose actuator-space measurements must never be mistaken for pitch/roll.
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

// J is d(AB)/d(PR): J * dq_pr = dq_ab and tau_pr = J^T * tau_ab. The solver has
// already rejected a singular closure, so this is only the current read's
// transform; it is never repaired from another sample.
bool WritePrFeedback(const AnklePair &pr, const AnkleJacobian &jacobian,
                     const JointFeedback &a, const JointFeedback &b,
                     JointFeedback *out_a, JointFeedback *out_b) noexcept {
  const double det =
      jacobian[0][0] * jacobian[1][1] - jacobian[0][1] * jacobian[1][0];
  if (!std::isfinite(det) || det == 0.0) {
    return false;
  }
  const AnklePair dq_ab{a.dq, b.dq};
  const AnklePair tau_ab{a.tau_est, b.tau_est};
  AnklePair dq_pr{};
  AnklePair tau_pr{};
  dq_pr[0] = (jacobian[1][1] * dq_ab[0] - jacobian[0][1] * dq_ab[1]) / det;
  dq_pr[1] = (jacobian[0][0] * dq_ab[1] - jacobian[1][0] * dq_ab[0]) / det;
  for (int column = 0; column < 2; ++column) {
    tau_pr[column] =
        jacobian[0][column] * tau_ab[0] + jacobian[1][column] * tau_ab[1];
  }
  if (!IsFinitePair(dq_pr) || !IsFinitePair(tau_pr)) {
    return false;
  }
  const double frequency = ConservativeFrequency(a.freq_hz, b.freq_hz);
  out_a->valid = true;
  out_a->connected = true;
  out_a->q = pr[0];
  out_a->dq = dq_pr[0];
  out_a->tau_est = tau_pr[0];
  out_a->freq_hz = frequency;
  out_a->error_code = 0;
  out_b->valid = true;
  out_b->connected = true;
  out_b->q = pr[1];
  out_b->dq = dq_pr[1];
  out_b->tau_est = tau_pr[1];
  out_b->freq_hz = frequency;
  out_b->error_code = 0;
  return true;
}

// A requested PR torque becomes an actuator torque by solving
// J^T * tau_ab = tau_pr, the same virtual-work relation whose inverse produced
// the PR torque estimate.
bool MapPrTorque(const AnkleJacobian &jacobian, const AnklePair &tau_pr,
                 AnklePair *tau_ab) noexcept {
  if (!IsFinitePair(tau_pr)) {
    return false;
  }
  const double det =
      jacobian[0][0] * jacobian[1][1] - jacobian[0][1] * jacobian[1][0];
  if (!std::isfinite(det) || det == 0.0) {
    return false;
  }
  AnklePair mapped{};
  mapped[0] = (jacobian[1][1] * tau_pr[0] - jacobian[1][0] * tau_pr[1]) / det;
  mapped[1] = (jacobian[0][0] * tau_pr[1] - jacobian[0][1] * tau_pr[0]) / det;
  if (!IsFinitePair(mapped)) {
    return false;
  }
  *tau_ab = mapped;
  return true;
}

// One physical actuator limit can bind either side of a pair. Scale both
// actuator torques by the same factor so direction is preserved; PR and AB
// writes use this same bound, so a direct Backend call cannot bypass it.
bool ScalePairToActuatorLimits(const ParallelAnkleConfig &config,
                               AnklePair *tau_ab) noexcept {
  if (!IsFinitePair(*tau_ab) ||
      !std::isfinite(config.actuator_torque_limit[0]) ||
      !std::isfinite(config.actuator_torque_limit[1]) ||
      config.actuator_torque_limit[0] < 0.0 ||
      config.actuator_torque_limit[1] < 0.0) {
    return false;
  }
  double scale = 1.0;
  for (int actuator = 0; actuator < 2; ++actuator) {
    const double limit = config.actuator_torque_limit[actuator];
    const double magnitude = std::abs((*tau_ab)[actuator]);
    if (magnitude > limit) {
      scale = std::min(scale, limit / magnitude);
    }
  }
  if (!std::isfinite(scale) || scale < 0.0) {
    return false;
  }
  (*tau_ab)[0] *= scale;
  (*tau_ab)[1] *= scale;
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

  // The routing table is fixed before any device is opened. Slots address the
  // physical actuator order; an out-of-range, duplicated or overlapping slot
  // cannot be repaired by silently dropping the pair later.
  const auto &pairs = config_.hardware->parallel_ankles;
  if (pairs.size() > pair_states_.size()) {
    throw std::runtime_error(
        "the hardware table configures too many parallel ankle pairs");
  }
  std::array<bool, protocol::kMaxJoints> used_slots{};
  for (const ParallelAnkleConfig &pair : pairs) {
    for (const std::size_t slot : pair.slots) {
      if (slot >= config_.joint_count() || slot >= used_slots.size()) {
        throw std::runtime_error(
            "a parallel ankle pair names a slot outside the active joints");
      }
      if (used_slots[slot]) {
        throw std::runtime_error(
            "a physical actuator slot belongs to more than one parallel ankle "
            "pair");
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
    port_->Close();
    throw std::runtime_error(message);
  } catch (...) {
    std::string message =
        "the backend failed while arming with an unknown exception";
    append_cleanup(&message);
    port_->Close();
    throw std::runtime_error(message);
  }

  pair_count_ = pairs.size();
  lease_ = std::move(lease);
  initialized_ = true;
}

protocol::FeedbackSnapshot RealBackend::Read(protocol::TimeUs now_us) {
  protocol::FeedbackSnapshot snapshot;
  snapshot.count = static_cast<std::uint32_t>(config_.joint_count());
  ClearPairStates();
  if (!initialized_ || !port_) {
    return snapshot;
  }
  snapshot = port_->ReadLatest();
  if (bench_latched_) {
    bench_heartbeats_ = port_->ReadHeartbeatEvidence();
    UpdateBenchEvidence();
    bench_pose_ = BenchPose{};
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
  const auto &pairs = config_.hardware->parallel_ankles;
  for (std::size_t index = 0; index < pair_count_; ++index) {
    const ParallelAnkleConfig &pair = pairs[index];
    const std::size_t first = pair.slots[0];
    const std::size_t second = pair.slots[1];
    if (first >= snapshot.count || second >= snapshot.count ||
        first >= protocol::kMaxJoints || second >= protocol::kMaxJoints ||
        first == second) {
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
    AnklePair pr{};
    if (!AssessPair(pair, a, b, now_us, config_.timeouts.feedback_us, &pr,
                    &state.jacobian)) {
      InvalidatePair(&a, &b, pair.pitch_roll);
      if (bench_latched_) {
        bench_pose_.joint_valid[first] = false;
        bench_pose_.joint_valid[second] = false;
      }
      continue;
    }
    state.usable = true;
    state.rx_stamp_us = MinStamp(a.rx_stamp_us, b.rx_stamp_us);
    state.newest_rx_stamp_us = MaxStamp(a.rx_stamp_us, b.rx_stamp_us);
    if (pair.pitch_roll) {
      // PR mode replaces both slots with task space.
      if (!WritePrFeedback(pr, state.jacobian, a, b, &a, &b)) {
        state.usable = false;
        InvalidatePair(&a, &b, true);
      }
    } else {
      // Keep both receive stamps so the runtime checks both age and causality
      // of the pair. Frequency is limited by its slower source.
      const double frequency = ConservativeFrequency(a.freq_hz, b.freq_hz);
      a.freq_hz = frequency;
      b.freq_hz = frequency;
    }
    if (bench_latched_) {
      // An AB-configured pair already solved its PR closure above; the bench
      // view uses those same scalars, never a second solve. A pitch/roll pair
      // has already replaced its slots with PR feedback.
      const bool usable = state.usable;
      bench_pose_.joint_valid[first] = usable;
      bench_pose_.joint_valid[second] = usable;
      if (usable) {
        if (pair.pitch_roll) {
          bench_pose_.measured_q[first] = a.q;
          bench_pose_.measured_q[second] = b.q;
        } else {
          bench_pose_.measured_q[first] = pr[0];
          bench_pose_.measured_q[second] = pr[1];
        }
      }
    }
  }
  return snapshot;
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
  if (!initialized_ || !port_) {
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

  if (pair_count_ == 0) {
    return port_->SendTorque(output);
  }
  TorqueOutput mapped = output;
  if (config_.hardware) {
    const auto &pairs = config_.hardware->parallel_ankles;
    for (std::size_t index = 0; index < pair_count_; ++index) {
      const ParallelAnkleConfig &pair = pairs[index];
      const std::size_t first = pair.slots[0];
      const std::size_t second = pair.slots[1];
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
        result.error_code = kAnkleFeedbackUnavailableError;
        return result;
      }
      AnklePair tau_ab{};
      if (pair.pitch_roll) {
        const AnklePair tau_pr{output.torque[first], output.torque[second]};
        if (!MapPrTorque(state.jacobian, tau_pr, &tau_ab)) {
          result.error_code = kAnkleMappingError;
          return result;
        }
      } else {
        // AB stays in its own coordinate; only the common physical cap applies.
        tau_ab = {output.torque[first], output.torque[second]};
      }
      if (!ScalePairToActuatorLimits(pair, &tau_ab)) {
        result.error_code = kAnkleMappingError;
        return result;
      }
      mapped.torque[first] = tau_ab[0];
      mapped.torque[second] = tau_ab[1];
    }
  }
  return port_->SendTorque(mapped);
}

void RealBackend::Close() {
  if (port_ && (initialized_ || lease_.held())) {
    port_->Close();
  }
  lease_.Release();
  initialized_ = false;
  pair_count_ = 0;
  ResetPairStates();
}

}  // namespace irmv::hardware
