#include "irmv/hardware/sim_backend.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "irmv/kinematics/parallel_joint.hpp"

namespace irmv::simulation {
namespace {

bool AllFinite(const Joints& joints) noexcept {
  for (std::size_t i = 0; i < joints.count; ++i) {
    if (!std::isfinite(joints.values[i])) return false;
  }
  return true;
}

}  // namespace

SimulationExchange::SimulationExchange(std::uint32_t count) : count_(count) {
  if (!count || count > kMaxJoints)
    throw std::invalid_argument("simulation joints");
}
bool SimulationExchange::InstallFeedback(const FeedbackFrame& f) noexcept {
  NativeFeedbackFrame native;
  native.identity = f.identity;
  native.feedback = f.feedback;
  native.logical_present = true;
  return InstallNativeFeedback(native);
}
bool SimulationExchange::InstallNativeFeedback(
    const NativeFeedbackFrame& f) noexcept {
  if (f.identity.run_id == protocol::Id{}) return false;
  const auto& body = f.feedback;
  const auto& actuators = f.actuators;
  if (pending_ || body.q.count != count_ || body.dq.count != count_ ||
      body.tau.count != count_ || f.identity.logical_us == 0)
    return false;
  if (actuators.present &&
      (actuators.q.count != count_ || actuators.dq.count != count_ ||
       actuators.tau.count != count_))
    return false;
  if (observed_) {
    const auto& previous = native_.identity;
    if (f.identity.run_id != previous.run_id ||
        f.identity.control_step < previous.control_step)
      return false;
    if (f.identity.control_step == previous.control_step) {
      const auto& a = f.feedback;
      const auto& b = native_.feedback;
      const auto& aa = actuators;
      const auto& bb = native_.actuators;
      // Frozen-time stop phases may reuse the exact snapshot, never relabel a
      // changed measurement as the same physical sample.
      if (f.identity.phase <= previous.phase ||
          f.identity.logical_us != previous.logical_us ||
          a.physics_step != b.physics_step ||
          a.engine_time_s != b.engine_time_s || a.q.values != b.q.values ||
          a.dq.values != b.dq.values || a.tau.values != b.tau.values ||
          a.imu_quaternion != b.imu_quaternion ||
          a.imu_angular_velocity != b.imu_angular_velocity ||
          a.imu_specific_force != b.imu_specific_force ||
          a.base_position != b.base_position ||
          a.base_velocity != b.base_velocity || a.valid != b.valid ||
          a.imu_valid != b.imu_valid ||
          f.logical_present != native_.logical_present ||
          aa.present != bb.present || aa.valid != bb.valid ||
          aa.q.values != bb.q.values || aa.dq.values != bb.dq.values ||
          aa.tau.values != bb.tau.values)
        return false;
    } else if (f.identity.logical_us <= previous.logical_us)
      return false;
  }
  if (!AllFinite(body.q) || !AllFinite(body.dq) || !AllFinite(body.tau))
    return false;
  if (actuators.present &&
      (!AllFinite(actuators.q) || !AllFinite(actuators.dq) ||
       !AllFinite(actuators.tau)))
    return false;
  double norm = 0;
  for (double v : body.imu_quaternion) {
    if (!std::isfinite(v)) return false;
    norm += v * v;
  }
  if (body.imu_valid && std::abs(norm - 1) > 1e-6) return false;
  for (double v : body.imu_angular_velocity)
    if (!std::isfinite(v)) return false;
  for (double v : body.imu_specific_force)
    if (!std::isfinite(v)) return false;
  if (observed_ && f.identity.logical_us > native_.identity.logical_us)
    feedback_hz_ = 1e6 / static_cast<double>(f.identity.logical_us -
                                             native_.identity.logical_us);
  native_ = f;
  observed_ = true;
  written_ = false;
  return true;
}
bool SimulationExchange::TryTakeTorque(TorqueFrame* out) noexcept {
  if (!out || !pending_) return false;
  *out = torque_;
  pending_ = false;
  return true;
}
}  // namespace irmv::simulation

namespace irmv::hardware {
namespace {

using configuration::ParallelBindingConfig;
using configuration::ParallelControlSpace;
using configuration::RuntimeConfig;
using configuration::SimulationBindingLayout;
using kinematics::AxisPair;
using kinematics::Jacobian;

bool SlotsValid(const std::array<std::size_t, 2>& slots,
                std::size_t count) noexcept {
  return slots[0] != slots[1] && slots[0] < count && slots[1] < count;
}

void ReadAxisPair(const simulation::Joints& source,
                  const std::array<std::size_t, 2>& slots,
                  AxisPair* result) noexcept {
  (*result)[0] = source.values[slots[0]];
  (*result)[1] = source.values[slots[1]];
}

// J is d(actuators)/d(logical): J maps logical velocity to actuator velocity,
// J^T maps actuator torque to logical torque. The transforms refuse a
// singular/nonfinite current geometry instead of falling back to an older
// sample.
bool CurrentJacobian(const ParallelBindingConfig& binding,
                     const SimulationBindingLayout& layout,
                     const simulation::NativeFeedbackFrame& native,
                     bool in_logical_space, Jacobian* jacobian) noexcept {
  if (in_logical_space) {
    if (!layout.logical_feedback_slots || !native.logical_present ||
        !native.feedback.valid ||
        !SlotsValid(*layout.logical_feedback_slots, native.feedback.q.count))
      return false;
    AxisPair logical{};
    ReadAxisPair(native.feedback.q, *layout.logical_feedback_slots, &logical);
    const auto solution = kinematics::SolveActuators(binding.geometry, logical);
    if (!solution) return false;
    *jacobian = solution->jacobian;
    return true;
  }
  if (!layout.actuator_feedback_slots || !native.actuators.present ||
      !native.actuators.valid ||
      !SlotsValid(*layout.actuator_feedback_slots, native.actuators.q.count))
    return false;
  AxisPair actuators{};
  ReadAxisPair(native.actuators.q, *layout.actuator_feedback_slots, &actuators);
  const auto solution =
      kinematics::SolveLogicalJoints(binding.geometry, actuators, binding.seed);
  if (!solution) return false;
  *jacobian = solution->jacobian;
  return true;
}

bool ScalePairToLimits(const AxisPair& limits, AxisPair* torque) noexcept {
  double scale = 1.0;
  for (std::size_t side = 0; side < 2; ++side) {
    const double limit = limits[side];
    if (!std::isfinite(limit) || limit < 0.0 || !std::isfinite((*torque)[side]))
      return false;
    if (std::abs((*torque)[side]) > limit) {
      scale = std::min(scale, limit / std::abs((*torque)[side]));
    }
  }
  if (!std::isfinite(scale) || scale < 0.0) return false;
  (*torque)[0] *= scale;
  (*torque)[1] *= scale;
  return true;
}

}  // namespace

SimBackend::SimBackend(const configuration::RuntimeConfig& c,
                       simulation::SimulationExchange& x)
    : config_(c), exchange_(x) {
  const std::size_t logical_count = c.logical_joint_names.empty()
                                        ? c.joint_count()
                                        : c.logical_joint_names.size();
  if (c.joint_count() != logical_count || x.count_ != logical_count)
    throw std::invalid_argument("simulation joint shape");
  if (c.parallel_bindings.empty()) {
    if (c.simulation && !c.simulation->parallel_channels.empty())
      throw std::invalid_argument("simulation channels without bindings");
  } else {
    if (!c.simulation ||
        c.simulation->parallel_channels.size() != c.parallel_bindings.size())
      throw std::invalid_argument("simulation channel layout");
  }
}
void SimBackend::Initialize() { open_ = true; }
void SimBackend::Close() { open_ = false; }

protocol::FeedbackSnapshot SimBackend::Read(protocol::TimeUs) {
  protocol::FeedbackSnapshot r{};
  r.count = static_cast<std::uint32_t>(config_.joint_count());
  parallel_ = {};
  bench_pose_ = {};
  if (!open_ || !exchange_.observed_) return r;
  const auto& native = exchange_.native_;
  const auto& f = native.feedback;
  r.stamp_us = native.identity.logical_us;
  r.snapshot_seq = native.identity.control_step + 1;
  r.imu.valid = f.imu_valid;
  r.imu.rx_stamp_us = r.stamp_us;
  r.imu.angular_velocity = f.imu_angular_velocity;
  r.imu.linear_acceleration = f.imu_specific_force;
  if (f.imu_valid) {
    const auto& q = f.imu_quaternion;
    double w = q[0], x = q[1], y = q[2], z = q[3];
    r.imu.orientation_rpy = {
        std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        std::asin(std::clamp(2 * (w * y - z * x), -1.0, 1.0)),
        std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))};
  }
  const auto& bindings = config_.parallel_bindings;
  if (bindings.empty()) {
    for (std::size_t i = 0; i < r.count; ++i) {
      auto& j = r.joints[i];
      j.valid = f.valid;
      j.connected = f.valid;
      j.q = f.q.values[i];
      j.dq = f.dq.values[i];
      j.tau_est = f.tau.values[i];
      j.rx_stamp_us = r.stamp_us;
      j.freq_hz = exchange_.feedback_hz_;
    }
    return r;
  }

  const auto& layouts = config_.simulation->parallel_channels;
  parallel_.count = static_cast<std::uint32_t>(bindings.size());
  // Bench always renders the logical side of the same read, independent of the
  // active control space and of the bench latch. Bound slots are overwritten
  // below; independent axes keep their native logical sample.
  bench_pose_.available = true;
  bench_pose_.joint_count = r.count;
  if (native.logical_present) {
    const std::uint32_t count = std::min(f.q.count, r.count);
    for (std::uint32_t joint = 0; joint < count; ++joint) {
      bench_pose_.measured_q[joint] = f.q.values[joint];
      bench_pose_.joint_valid[joint] = f.valid;
    }
  }
  std::array<bool, protocol::kMaxJoints> covered{};
  for (std::size_t index = 0; index < bindings.size(); ++index) {
    const ParallelBindingConfig& binding = bindings[index];
    const SimulationBindingLayout& layout = layouts[index];
    if (!SlotsValid(binding.active_slots, r.count)) continue;
    auto& group = parallel_.bindings[index];

    const bool logical_supplied =
        layout.logical_feedback_slots && native.logical_present;
    const bool actuator_supplied =
        layout.actuator_feedback_slots && native.actuators.present;
    const bool logical_native =
        logical_supplied && f.valid && f.q.count == r.count &&
        f.dq.count == r.count && f.tau.count == r.count &&
        SlotsValid(*layout.logical_feedback_slots, f.q.count);
    const bool actuator_native =
        actuator_supplied && native.actuators.valid &&
        native.actuators.q.count == r.count &&
        native.actuators.dq.count == r.count &&
        native.actuators.tau.count == r.count &&
        SlotsValid(*layout.actuator_feedback_slots, native.actuators.q.count);
    AxisPair logical_q{}, logical_dq{}, logical_tau{};
    AxisPair actuator_q{}, actuator_dq{}, actuator_tau{};
    bool logical_q_valid = false, logical_dq_valid = false,
         logical_tau_valid = false;
    bool actuator_q_valid = false, actuator_dq_valid = false,
         actuator_tau_valid = false;
    if (logical_native) {
      ReadAxisPair(f.q, *layout.logical_feedback_slots, &logical_q);
      ReadAxisPair(f.dq, *layout.logical_feedback_slots, &logical_dq);
      ReadAxisPair(f.tau, *layout.logical_feedback_slots, &logical_tau);
      logical_q_valid = logical_dq_valid = logical_tau_valid = true;
    }
    if (actuator_native) {
      ReadAxisPair(native.actuators.q, *layout.actuator_feedback_slots,
                   &actuator_q);
      ReadAxisPair(native.actuators.dq, *layout.actuator_feedback_slots,
                   &actuator_dq);
      ReadAxisPair(native.actuators.tau, *layout.actuator_feedback_slots,
                   &actuator_tau);
      actuator_q_valid = actuator_dq_valid = actuator_tau_valid = true;
    }
    // Derive only a side the adapter did not supply. A supplied-but-invalid
    // native sample stays invalid instead of being replaced by a solved value.
    if (!logical_supplied && actuator_native) {
      const auto solution = kinematics::SolveLogicalJoints(
          binding.geometry, actuator_q, binding.seed);
      if (solution) {
        logical_q = solution->logical_joints;
        logical_q_valid = true;
        if (const auto velocity = kinematics::LogicalVelocityFromActuator(
                solution->jacobian, actuator_dq)) {
          logical_dq = *velocity;
          logical_dq_valid = true;
        }
        if (const auto torque = kinematics::LogicalTorqueFromActuator(
                solution->jacobian, actuator_tau)) {
          logical_tau = *torque;
          logical_tau_valid = true;
        }
      }
    }
    if (!actuator_supplied && logical_native) {
      const auto solution =
          kinematics::SolveActuators(binding.geometry, logical_q);
      if (solution) {
        actuator_q = solution->actuators;
        actuator_q_valid = true;
        if (const auto velocity = kinematics::ActuatorVelocityFromLogical(
                solution->jacobian, logical_dq)) {
          actuator_dq = *velocity;
          actuator_dq_valid = true;
        }
        if (const auto torque = kinematics::ActuatorTorqueFromLogical(
                solution->jacobian, logical_tau)) {
          actuator_tau = *torque;
          actuator_tau_valid = true;
        }
      }
    }

    const auto fill = [](ParallelAxisFeedback& axis, const AxisPair& position,
                         bool position_valid, const AxisPair& velocity,
                         bool velocity_valid, const AxisPair& torque,
                         bool torque_valid, std::size_t side,
                         ParallelFeedbackSource source) {
      axis = {};
      if (position_valid) {
        axis.position = position[side];
        axis.position_valid = true;
        axis.source = source;
      }
      if (velocity_valid) {
        axis.velocity = velocity[side];
        axis.velocity_valid = true;
      }
      if (torque_valid) {
        axis.feedback_torque = torque[side];
        axis.feedback_torque_valid = true;
      }
    };
    for (std::size_t side = 0; side < 2; ++side) {
      fill(group.logical_joints[side], logical_q, logical_q_valid, logical_dq,
           logical_dq_valid, logical_tau, logical_tau_valid, side,
           logical_native ? ParallelFeedbackSource::SimulationEngineFeedback
                          : ParallelFeedbackSource::SimulationEngineSolved);
      fill(group.actuators[side], actuator_q, actuator_q_valid, actuator_dq,
           actuator_dq_valid, actuator_tau, actuator_tau_valid, side,
           actuator_native ? ParallelFeedbackSource::SimulationEngineFeedback
                           : ParallelFeedbackSource::SimulationEngineSolved);
    }
    group.pair_valid = logical_q_valid && actuator_q_valid;
    // Bench keeps the binding in logical coordinates whichever coordinate is
    // active. An unavailable logical side stays invalid; the motor sample is
    // never relabelled as a logical/URDF angle.
    for (std::size_t side = 0; side < 2; ++side) {
      const std::size_t slot = binding.active_slots[side];
      bench_pose_.joint_valid[slot] = logical_q_valid;
      bench_pose_.measured_q[slot] = logical_q_valid ? logical_q[side] : 0.0;
    }

    const bool use_logical =
        binding.control_space == ParallelControlSpace::LogicalJoint;
    const bool active_q_valid =
        use_logical ? logical_q_valid : actuator_q_valid;
    const bool active_dq_valid =
        use_logical ? logical_dq_valid : actuator_dq_valid;
    const bool active_tau_valid =
        use_logical ? logical_tau_valid : actuator_tau_valid;
    for (std::size_t side = 0; side < 2; ++side) {
      const std::size_t slot = binding.active_slots[side];
      auto& joint = r.joints[slot];
      joint.valid = active_q_valid && active_dq_valid && active_tau_valid;
      joint.connected = joint.valid;
      if (active_q_valid) {
        joint.q = (use_logical ? logical_q : actuator_q)[side];
      }
      if (active_dq_valid) {
        joint.dq = (use_logical ? logical_dq : actuator_dq)[side];
      }
      if (active_tau_valid) {
        joint.tau_est = (use_logical ? logical_tau : actuator_tau)[side];
      }
      joint.rx_stamp_us = r.stamp_us;
      joint.freq_hz = exchange_.feedback_hz_;
      covered[slot] = true;
    }
  }
  // An independent one-to-one axis keeps its native logical sample and index.
  for (std::size_t index = 0; index < r.count; ++index) {
    if (covered[index]) continue;
    auto& j = r.joints[index];
    if (native.logical_present) {
      j.valid = f.valid;
      j.connected = f.valid;
      j.q = f.q.values[index];
      j.dq = f.dq.values[index];
      j.tau_est = f.tau.values[index];
      j.rx_stamp_us = r.stamp_us;
      j.freq_hz = exchange_.feedback_hz_;
    }
  }
  return r;
}
BenchBeginResult SimBackend::BeginBench(protocol::TimeUs now_us) {
  static_cast<void>(now_us);
  if (!open_) return {};
  if (bench_latched_) {
    return BenchBeginResult{true, 0, 0, 0, 0};
  }
  // Latch before reporting the per-axis result: the simulated drive-disable
  // is an in-process state, not a host send path. It never fabricates a Real
  // heartbeat, mode or submission timestamp.
  bench_latched_ = true;
  const std::uint32_t count = static_cast<std::uint32_t>(config_.joint_count());
  return BenchBeginResult{true, count, count, 0, 0};
}

protocol::TimeUs SimBackend::FeedbackHostStampUs() const noexcept {
  return exchange_.FeedbackHostStampUs();
}

const ParallelFeedbackSnapshot* SimBackend::ParallelFeedbackLatest()
    const noexcept {
  return config_.parallel_bindings.empty() ? nullptr : &parallel_;
}

BenchPose SimBackend::BenchPoseLatest() const { return bench_pose_; }

BenchStatus SimBackend::BenchEvidence(protocol::TimeUs now_us) const {
  static_cast<void>(now_us);
  BenchStatus status;
  status.latched = bench_latched_;
  if (!bench_latched_) return status;
  // Simulation readiness is the internal latch alone. The per-axis evidence
  // stays empty so a Sim sample can never be read as decoded Real standby.
  status.ready = true;
  status.axis_count = static_cast<std::uint32_t>(config_.joint_count());
  status.accepted_count = status.axis_count;
  status.ready_count = status.axis_count;
  return status;
}

WriteResult SimBackend::Write(protocol::TimeUs now,
                              const TorqueOutput& output) {
  auto& x = exchange_;
  if (bench_latched_) return {false, kBenchLatchedError};
  if (!open_ || !x.observed_ || x.pending_ || x.written_ ||
      output.count != config_.joint_count() ||
      now != x.native_.identity.logical_us)
    return {false, 1};
  for (std::size_t i = 0; i < output.count; ++i)
    if (!std::isfinite(output.torque[i])) return {false, 2};

  simulation::TorqueFrame frame;
  frame.identity = x.native_.identity;
  auto& torque = frame.torque;
  torque.write_id = ++x.write_id_;
  torque.accepted = true;
  torque.tau.count = x.count_;

  const auto& bindings = config_.parallel_bindings;
  if (!bindings.empty()) {
    const auto& layouts = config_.simulation->parallel_channels;
    std::array<bool, protocol::kMaxJoints> covered{};
    for (std::size_t index = 0; index < bindings.size(); ++index) {
      const ParallelBindingConfig& binding = bindings[index];
      const SimulationBindingLayout& layout = layouts[index];
      if (!SlotsValid(binding.active_slots, output.count) ||
          !SlotsValid(layout.torque_slots, x.count_))
        return {false, 3};
      const AxisPair command{output.torque[binding.active_slots[0]],
                             output.torque[binding.active_slots[1]]};
      AxisPair native_torque{};
      if (command[0] == 0.0 && command[1] == 0.0) {
        // Exact zero never depends on geometry or a live sample.
        native_torque = {0.0, 0.0};
      } else if (layout.torque_space == binding.control_space) {
        native_torque = command;
      } else {
        Jacobian jacobian{};
        if (!CurrentJacobian(
                binding, layout, x.native_,
                layout.torque_space == ParallelControlSpace::LogicalJoint,
                &jacobian))
          return {false, 4};
        if (layout.torque_space == ParallelControlSpace::LogicalJoint) {
          const auto mapped =
              kinematics::LogicalTorqueFromActuator(jacobian, command);
          if (!mapped) return {false, 5};
          native_torque = *mapped;
        } else {
          const auto mapped =
              kinematics::ActuatorTorqueFromLogical(jacobian, command);
          if (!mapped) return {false, 5};
          native_torque = *mapped;
        }
      }
      // The engine intentionally does not clip torque. Cap at the destination
      // model limit: the physical motor limit for motor-space torque and the
      // logical-joint model limit after a Jacobian transform.
      const AxisPair& limits =
          layout.torque_space == ParallelControlSpace::DirectMotor
              ? binding.actuator_torque_limit
              : binding.logical_torque_limit;
      if (!ScalePairToLimits(limits, &native_torque)) return {false, 6};
      torque.tau.values[layout.torque_slots[0]] = native_torque[0];
      torque.tau.values[layout.torque_slots[1]] = native_torque[1];
      covered[binding.active_slots[0]] = true;
      covered[binding.active_slots[1]] = true;
    }
    for (std::size_t index = 0; index < output.count; ++index) {
      if (covered[index]) continue;
      // An independent one-to-one axis has the same native logical index.
      torque.tau.values[index] = output.torque[index];
    }
  } else {
    torque.tau.count = output.count;
    torque.tau.values = output.torque;
  }
  x.torque_ = frame;
  x.pending_ = x.written_ = true;
  return {true, 0};
}
}  // namespace irmv::hardware
