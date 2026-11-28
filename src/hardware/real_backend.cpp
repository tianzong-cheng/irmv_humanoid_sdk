#include "irmv/hardware/real_backend.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace irmv::hardware {
namespace {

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
    : config_(config), port_(std::move(port)) {}

RealBackend::~RealBackend() { Close(); }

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

void RealBackend::Initialize() {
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

  // Lease first: no device is opened and no frame is sent while another process
  // owns the hardware.
  DeviceLease lease = DeviceLease::Acquire(*config_.hardware);
  try {
    port_->Open(*config_.hardware);
  } catch (...) {
    port_->Close();
    throw;
  }
  // Enable is explicit and per motor; opening a device never enables anything.
  // A refused enable rolls the whole start back.
  for (const configuration::HardwareJointConfig &joint :
       config_.hardware->joints) {
    const WriteResult enabled = port_->EnableMotor(joint.bus, joint.motor_id);
    if (!enabled.accepted) {
      port_->Close();
      throw std::runtime_error("the backend could not enable motor " +
                               std::to_string(joint.motor_id) + " on " +
                               joint.bus);
    }
  }
  // The first command is an explicit all-zero frame, never a cached non-zero
  // target.
  TorqueOutput zero;
  zero.count = config_.joint_count();
  const WriteResult written = port_->SendTorque(zero);
  if (!written.accepted) {
    port_->Close();
    throw std::runtime_error(
        "the backend could not send the initial zero frame");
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
  }
  return snapshot;
}

WriteResult RealBackend::Write(protocol::TimeUs now_us,
                               const TorqueOutput &output) {
  WriteResult result;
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
