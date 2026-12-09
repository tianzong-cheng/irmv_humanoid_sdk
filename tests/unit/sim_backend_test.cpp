#include "irmv/hardware/sim_backend.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

#include "irmv/hardware/backend_factory.hpp"
#include "support/check.hpp"

namespace {

using irmv::configuration::ParallelBindingConfig;
using irmv::configuration::ParallelControlSpace;
using irmv::configuration::RuntimeConfig;
using irmv::configuration::SimulationBindingLayout;
using irmv::configuration::SimulationConfig;
using irmv::kinematics::AxisPair;
using irmv::kinematics::TwoRodAnkleGeometry;

// Neutral pose with a visible non-diagonal Jacobian, matching the shared
// solver fixture: a transposed or swapped mapping cannot look correct.
TwoRodAnkleGeometry Geometry() {
  TwoRodAnkleGeometry geometry;
  geometry.rods = {{{{0.03, -0.02, 0.15},
                     {0.01, 0, 0},
                     {0, 0, 0.01},
                     {0.04, -0.02, 0},
                     0.15,
                     1},
                    {{0.03, 0.02, 0.15},
                     {0.01, 0, 0},
                     {0, 0, 0.01},
                     {0.04, 0.02, 0},
                     0.15,
                     1}}};
  geometry.minimum = {-0.4, -0.3};
  geometry.maximum = {0.4, 0.3};
  return geometry;
}

SimulationBindingLayout Layout(bool logical_feedback, bool actuator_feedback,
                               bool torque_actuator) {
  SimulationBindingLayout layout;
  if (logical_feedback) layout.logical_feedback_slots = {0, 1};
  if (actuator_feedback) layout.actuator_feedback_slots = {0, 1};
  layout.torque_space = torque_actuator ? ParallelControlSpace::DirectMotor
                                        : ParallelControlSpace::LogicalJoint;
  layout.torque_slots = {0, 1};
  return layout;
}

RuntimeConfig Config(ParallelControlSpace control, bool logical_feedback,
                     bool actuator_feedback, bool torque_actuator) {
  RuntimeConfig config;
  config.backend = "sim";
  config.deployment = "simulation";
  config.control_period_us = 2000;
  const bool direct = control == ParallelControlSpace::DirectMotor;
  config.joint_names = direct ? std::vector<std::string>{"m0", "m1"}
                              : std::vector<std::string>{"j0", "j1"};
  config.logical_joint_names = {"j0", "j1"};
  ParallelBindingConfig binding;
  binding.name = "ankle";
  binding.actuator_names = {"m0", "m1"};
  binding.logical_joint_names = {"j0", "j1"};
  binding.active_slots = {0, 1};
  binding.control_space = control;
  binding.geometry = Geometry();
  binding.seed = {0.0, 0.0};
  binding.actuator_min = {-0.6, -0.6};
  binding.actuator_max = {0.6, 0.6};
  binding.actuator_velocity_limit = {10.0, 10.0};
  binding.actuator_torque_limit = {5.0, 5.0};
  binding.logical_torque_limit = {1e9, 1e9};
  config.parallel_bindings.push_back(binding);
  SimulationConfig simulation;
  simulation.parallel_channels.push_back(
      Layout(logical_feedback, actuator_feedback, torque_actuator));
  config.simulation = simulation;
  return config;
}

irmv::simulation::NativeFeedbackFrame Frame(bool logical_present,
                                            bool actuator_present) {
  using irmv::simulation::NativeFeedbackFrame;
  NativeFeedbackFrame frame;
  frame.identity.run_id[0] = 1;
  frame.identity.control_step = 0;
  frame.identity.logical_us = 1;
  const auto& body = frame.feedback;
  static_cast<void>(body);
  frame.feedback.q.count = frame.feedback.dq.count = frame.feedback.tau.count =
      2;
  frame.feedback.imu_valid = true;
  frame.feedback.imu_quaternion = {1, 0, 0, 0};
  frame.logical_present = logical_present;
  frame.feedback.valid = logical_present;
  frame.actuators.present = actuator_present;
  frame.actuators.valid = actuator_present;
  frame.actuators.q.count = frame.actuators.dq.count =
      frame.actuators.tau.count = 2;
  return frame;
}

}  // namespace

int main() {
  using namespace irmv;
  configuration::RuntimeConfig c;
  c.joint_names = {"a", "b"};
  simulation::SimulationExchange x(2);
  hardware::SimBackend b(c, x);
  b.Initialize();
  CHECK(b.Read(100).count == 2);
  CHECK(!b.Read(100).joints[0].valid);
  CHECK(b.Read(100).joints[0].rx_stamp_us == 0);
  simulation::FeedbackFrame f;
  f.identity.run_id[0] = 1;
  f.feedback.q.count = f.feedback.dq.count = f.feedback.tau.count = 2;
  f.feedback.valid = f.feedback.imu_valid = true;
  f.feedback.imu_quaternion = {std::sqrt(0.5), 0, 0, std::sqrt(0.5)};
  f.feedback.q.values[0] = 0.3;
  f.feedback.host_stamp_us = 1234;
  auto invalid_run = f;
  invalid_run.identity.run_id = {};
  CHECK(!x.InstallFeedback(invalid_run));
  CHECK(x.InstallFeedback(f));
  CHECK(x.FeedbackHostStampUs() == 1234);
  CHECK(b.FeedbackHostStampUs() == 1234);
  auto r = b.Read(999);
  CHECK(r.stamp_us == 1);
  CHECK(r.joints[0].q == 0.3);
  CHECK(std::abs(r.imu.orientation_rpy[2] - std::acos(-1) / 2) < 1e-10);
  CHECK(b.Read(9999).joints[0].rx_stamp_us == 1);
  hardware::TorqueOutput t;
  t.count = 2;
  t.torque[0] = 4;
  auto wrong = t;
  wrong.count = 1;
  CHECK(!b.Write(1, wrong).accepted);
  wrong = t;
  wrong.torque[0] = std::numeric_limits<double>::quiet_NaN();
  CHECK(!b.Write(1, wrong).accepted);
  CHECK(!x.TryTakeTorque(nullptr));
  CHECK(b.Write(1, t).accepted);
  CHECK(!b.Write(1, t).accepted);
  auto next = f;
  next.feedback.host_stamp_us = 0;
  next.identity.control_step = 1;
  next.identity.logical_us = 2001;
  CHECK(!x.InstallFeedback(next));
  simulation::TorqueFrame out;
  CHECK(x.TryTakeTorque(&out));
  CHECK(out.torque.accepted);
  CHECK(out.torque.tau.values[0] == 4);
  CHECK(!b.Write(1, t).accepted);
  CHECK(x.InstallFeedback(next));
  CHECK(x.FeedbackHostStampUs() == 0);
  CHECK(b.FeedbackHostStampUs() == 0);
  CHECK(b.Read(999999).joints[0].freq_hz == 500);
  CHECK(b.Read(9999999).joints[0].freq_hz == 500);
  CHECK(!b.Write(1, t).accepted);
  CHECK(b.Write(2001, t).accepted);
  CHECK(x.TryTakeTorque(&out));
  next.identity.control_step = 2;
  next.identity.logical_us = 4001;
  next.feedback.imu_quaternion = {2, 0, 0, 0};
  CHECK(!x.InstallFeedback(next));
  next.feedback.imu_quaternion = {1, 0, 0, 0};
  next.feedback.q.values[0] = std::numeric_limits<double>::infinity();
  CHECK(!x.InstallFeedback(next));
  next.feedback.q.values[0] = 0;
  next.feedback.imu_quaternion = {std::sqrt(.5), std::sqrt(.5), 0, 0};
  CHECK(x.InstallFeedback(next));
  CHECK(std::abs(b.Read(1).imu.orientation_rpy[0] - std::acos(-1) / 2) < 1e-10);
  next.identity.control_step = 3;
  next.identity.logical_us = 6001;
  next.feedback.imu_quaternion = {std::cos(.25), 0, std::sin(.25), 0};
  CHECK(x.InstallFeedback(next));
  CHECK(std::abs(b.Read(1).imu.orientation_rpy[1] - .5) < 1e-10);
  // Frozen-time stop output uses a new phase, never a fresh measurement stamp.
  auto stop_phase = next;
  stop_phase.identity.phase = 1;
  CHECK(x.InstallFeedback(stop_phase));
  CHECK(b.Read(999999).stamp_us == 6001);
  CHECK(b.Read(999999).joints[0].freq_hz == 500);
  CHECK(b.Write(6001, t).accepted);
  CHECK(!x.InstallFeedback(stop_phase));
  CHECK(x.TryTakeTorque(&out));
  CHECK(out.identity.phase == 1);
  stop_phase.identity.phase = 2;
  stop_phase.feedback.q.values[0] = 42;
  CHECK(!x.InstallFeedback(stop_phase));

  // The Sim backend owns a simulation-local latch. It never fabricates Real
  // per-axis mode evidence, but it does refuse every later normal write.
  CHECK(b.SupportsBenchDisable());
  CHECK(!b.BenchEvidence(6001).latched);
  const auto begin = b.BeginBench(6001);
  CHECK(begin.latched);
  CHECK(begin.attempted == 2);
  CHECK(begin.accepted == 2);
  CHECK(begin.refused == 0);
  const auto status = b.BenchEvidence(7000);
  CHECK(status.latched);
  CHECK(status.ready);
  CHECK(status.axis_count == 2);
  CHECK(status.accepted_count == 2);
  CHECK(status.ready_count == 2);
  CHECK(!status.axes[0].last_mode_observed);
  CHECK(status.axes[0].last_mode_rx_us == 0);
  CHECK(!b.Write(6001, t).accepted);
  CHECK(b.Write(6001, t).error_code == hardware::kBenchLatchedError);
  CHECK(!x.TryTakeTorque(&out));
  const auto again = b.BeginBench(7000);
  CHECK(again.latched);
  CHECK(again.attempted == 0);
  b.Close();
  CHECK(!b.Write(2001, t).accepted);
  // Native logical feedback works whichever policy coordinate is active.
  {
    const AxisPair logical = {0.05, -0.04};
    const auto solution = irmv::kinematics::SolveActuators(Geometry(), logical);
    CHECK(solution.has_value());
    for (const bool direct : {false, true}) {
      auto config = Config(direct ? ParallelControlSpace::DirectMotor
                                  : ParallelControlSpace::LogicalJoint,
                           true, false, false);
      irmv::simulation::SimulationExchange exchange(2);
      irmv::hardware::SimBackend backend(config, exchange);
      backend.Initialize();
      auto frame = Frame(true, false);
      frame.feedback.q.values[0] = logical[0];
      frame.feedback.q.values[1] = logical[1];
      frame.feedback.dq.values[0] = 0.2;
      frame.feedback.dq.values[1] = -0.3;
      frame.feedback.tau.values[0] = 0.4;
      frame.feedback.tau.values[1] = 0.5;
      CHECK(exchange.InstallNativeFeedback(frame));
      const auto read = backend.Read(1);
      CHECK(read.count == 2);
      if (direct) {
        CHECK(std::abs(read.joints[0].q - solution->actuators[0]) < 1e-12);
        CHECK(std::abs(read.joints[1].q - solution->actuators[1]) < 1e-12);
      } else {
        CHECK(read.joints[0].q == logical[0]);
        CHECK(read.joints[1].q == logical[1]);
      }
      const auto* observed = backend.ParallelFeedbackLatest();
      CHECK(observed != nullptr);
      CHECK(observed->count == 1);
      CHECK(observed->bindings[0].logical_joints[0].source ==
            irmv::hardware::ParallelFeedbackSource::SimulationEngineFeedback);
      CHECK(observed->bindings[0].actuators[0].position_valid);
      CHECK(observed->bindings[0].actuators[0].source ==
            irmv::hardware::ParallelFeedbackSource::SimulationEngineSolved);
      irmv::hardware::TorqueOutput output;
      output.count = 2;
      output.torque[0] = direct ? 2.0 : 2.5;
      output.torque[1] = direct ? 3.0 : -1.5;
      CHECK(backend.Write(1, output).accepted);
      irmv::simulation::TorqueFrame torque;
      CHECK(exchange.TryTakeTorque(&torque));
      if (direct) {
        const auto& j = solution->jacobian;
        CHECK(std::abs(torque.torque.tau.values[0] -
                       (j[0][0] * 2.0 + j[1][0] * 3.0)) < 1e-12);
        CHECK(std::abs(torque.torque.tau.values[1] -
                       (j[0][1] * 2.0 + j[1][1] * 3.0)) < 1e-12);
      } else {
        CHECK(torque.torque.tau.values[0] == 2.5);
        CHECK(torque.torque.tau.values[1] == -1.5);
      }
    }
  }

  // Native motor feedback with a logical controller derives the active logical
  // observation and transforms a logical command once to native motor torque.
  {
    const AxisPair motors = {0.20, -0.18};
    const auto solution =
        irmv::kinematics::SolveLogicalJoints(Geometry(), motors, {0.0, 0.0});
    CHECK(solution.has_value());
    auto config = Config(ParallelControlSpace::LogicalJoint, false, true, true);
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    auto frame = Frame(false, true);
    frame.actuators.q.values[0] = motors[0];
    frame.actuators.q.values[1] = motors[1];
    frame.actuators.dq.values[0] = 0.1;
    frame.actuators.dq.values[1] = -0.2;
    frame.actuators.tau.values[0] = 0.3;
    frame.actuators.tau.values[1] = 0.6;
    CHECK(exchange.InstallNativeFeedback(frame));
    const auto read = backend.Read(1);
    CHECK(read.joints[0].valid);
    CHECK(std::abs(read.joints[0].q - solution->logical_joints[0]) < 1e-10);
    CHECK(std::abs(read.joints[1].q - solution->logical_joints[1]) < 1e-10);
    const auto* observed = backend.ParallelFeedbackLatest();
    CHECK(observed->bindings[0].actuators[0].source ==
          irmv::hardware::ParallelFeedbackSource::SimulationEngineFeedback);
    CHECK(observed->bindings[0].logical_joints[0].source ==
          irmv::hardware::ParallelFeedbackSource::SimulationEngineSolved);
    irmv::hardware::TorqueOutput output;
    output.count = 2;
    output.torque[0] = 1.5;
    output.torque[1] = -2.0;
    CHECK(backend.Write(1, output).accepted);
    irmv::simulation::TorqueFrame torque;
    CHECK(exchange.TryTakeTorque(&torque));
    const auto expected = irmv::kinematics::ActuatorTorqueFromLogical(
        solution->jacobian, {1.5, -2.0});
    CHECK(expected.has_value());
    CHECK(std::abs(torque.torque.tau.values[0] - (*expected)[0]) < 1e-12);
    CHECK(std::abs(torque.torque.tau.values[1] - (*expected)[1]) < 1e-12);
  }

  // Both native sides are preserved exactly as supplied. A motor-space torque
  // is transformed from the CURRENT motor-side geometry, not from the distinct
  // logical observation, and only once.
  {
    const AxisPair logical = {0.05, -0.04};
    const AxisPair motors = {0.20, -0.18};
    const auto from_motors =
        irmv::kinematics::SolveLogicalJoints(Geometry(), motors, {0.0, 0.0});
    const auto from_logical =
        irmv::kinematics::SolveActuators(Geometry(), logical);
    CHECK(from_motors.has_value());
    CHECK(from_logical.has_value());
    const auto expected = irmv::kinematics::ActuatorTorqueFromLogical(
        from_motors->jacobian, {1.0, 2.0});
    const auto wrong = irmv::kinematics::ActuatorTorqueFromLogical(
        from_logical->jacobian, {1.0, 2.0});
    CHECK(expected.has_value());
    CHECK(wrong.has_value());
    CHECK(std::abs((*expected)[0] - (*wrong)[0]) > 1e-6 ||
          std::abs((*expected)[1] - (*wrong)[1]) > 1e-6);

    auto config = Config(ParallelControlSpace::LogicalJoint, true, true, true);
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    auto frame = Frame(true, true);
    frame.feedback.q.values[0] = logical[0];
    frame.feedback.q.values[1] = logical[1];
    frame.feedback.dq.values[0] = 0.2;
    frame.feedback.dq.values[1] = -0.3;
    frame.feedback.tau.values[0] = 0.4;
    frame.feedback.tau.values[1] = 0.5;
    frame.actuators.q.values[0] = motors[0];
    frame.actuators.q.values[1] = motors[1];
    frame.actuators.dq.values[0] = 0.7;
    frame.actuators.dq.values[1] = -0.8;
    frame.actuators.tau.values[0] = 0.9;
    frame.actuators.tau.values[1] = 1.0;
    CHECK(exchange.InstallNativeFeedback(frame));
    const auto read = backend.Read(1);
    CHECK(read.joints[0].q == logical[0]);
    CHECK(read.joints[1].q == logical[1]);
    const auto* observed = backend.ParallelFeedbackLatest();
    CHECK(observed->bindings[0].logical_joints[0].position == logical[0]);
    CHECK(observed->bindings[0].actuators[0].position == motors[0]);
    CHECK(observed->bindings[0].actuators[0].velocity == 0.7);
    CHECK(observed->bindings[0].logical_joints[0].velocity == 0.2);
    irmv::hardware::TorqueOutput output;
    output.count = 2;
    output.torque[0] = 1.0;
    output.torque[1] = 2.0;
    CHECK(backend.Write(1, output).accepted);
    irmv::simulation::TorqueFrame torque;
    CHECK(exchange.TryTakeTorque(&torque));
    CHECK(std::abs(torque.torque.tau.values[0] - (*expected)[0]) < 1e-12);
    CHECK(std::abs(torque.torque.tau.values[1] - (*expected)[1]) < 1e-12);
    // Reading again does not overwrite either supplied channel.
    const auto again = backend.Read(1);
    CHECK(again.joints[0].q == logical[0]);
    CHECK(backend.ParallelFeedbackLatest()->bindings[0].actuators[0].position ==
          motors[0]);
  }

  // Direct-motor Sim keeps the active joints in motor coordinates but its Bench
  // pose projects the same tick's logical snapshot, never the motor values.
  {
    const AxisPair logical = {0.05, -0.04};
    const AxisPair motors = {0.20, -0.18};
    auto config = Config(ParallelControlSpace::DirectMotor, true, true, false);
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    CHECK(!backend.BenchPoseLatest().available);
    auto frame = Frame(true, true);
    frame.feedback.q.values[0] = logical[0];
    frame.feedback.q.values[1] = logical[1];
    frame.feedback.dq.values[0] = 0.2;
    frame.feedback.dq.values[1] = -0.3;
    frame.feedback.tau.values[0] = 0.4;
    frame.feedback.tau.values[1] = 0.5;
    frame.actuators.q.values[0] = motors[0];
    frame.actuators.q.values[1] = motors[1];
    CHECK(exchange.InstallNativeFeedback(frame));
    const auto read = backend.Read(1);
    CHECK(read.joints[0].q == motors[0]);
    CHECK(read.joints[1].q == motors[1]);
    const auto pose = backend.BenchPoseLatest();
    CHECK(pose.available);
    CHECK(pose.joint_count == 2);
    CHECK(pose.joint_valid[0]);
    CHECK(pose.joint_valid[1]);
    CHECK(pose.measured_q[0] == logical[0]);
    CHECK(pose.measured_q[1] == logical[1]);
    // A later read without a usable logical snapshot never falls back to the
    // previous pose or relabels the motor sample.
    auto invalid = Frame(true, false);
    invalid.feedback.valid = false;
    invalid.identity.control_step = 1;
    invalid.identity.logical_us = 2001;
    CHECK(exchange.InstallNativeFeedback(invalid));
    static_cast<void>(backend.Read(2001));
    const auto lost = backend.BenchPoseLatest();
    CHECK(lost.available);
    CHECK(!lost.joint_valid[0]);
    CHECK(!lost.joint_valid[1]);
  }

  // A declared conversion loses its current destination sample: nonzero is
  // refused, never reusing the previous step; exact zero stays valid.
  {
    auto config = Config(ParallelControlSpace::DirectMotor, true, true, false);
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    auto frame = Frame(true, true);
    frame.feedback.q.values[0] = 0.05;
    frame.feedback.q.values[1] = -0.04;
    frame.actuators.q.values[0] = 0.2;
    frame.actuators.q.values[1] = -0.18;
    CHECK(exchange.InstallNativeFeedback(frame));
    irmv::hardware::TorqueOutput output;
    output.count = 2;
    output.torque[0] = 1.0;
    output.torque[1] = 0.5;
    CHECK(backend.Write(1, output).accepted);
    irmv::simulation::TorqueFrame torque;
    CHECK(exchange.TryTakeTorque(&torque));
    auto next = Frame(false, true);
    next.identity.control_step = 1;
    next.identity.logical_us = 2001;
    next.actuators.q.values[0] = 0.2;
    next.actuators.q.values[1] = -0.18;
    CHECK(exchange.InstallNativeFeedback(next));
    CHECK(!backend.Write(2001, output).accepted);
    CHECK(!exchange.TryTakeTorque(&torque));
    output.torque[0] = 0.0;
    output.torque[1] = 0.0;
    CHECK(backend.Write(2001, output).accepted);
    CHECK(exchange.TryTakeTorque(&torque));
    CHECK(torque.torque.tau.values[0] == 0.0);
    CHECK(torque.torque.tau.values[1] == 0.0);
  }
  {
    // Destination sample present but singular/outside the closure.
    auto config = Config(ParallelControlSpace::DirectMotor, true, false, false);
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    auto frame = Frame(true, false);
    frame.feedback.q.values[0] = 0.9;
    frame.feedback.q.values[1] = 0.0;
    CHECK(exchange.InstallNativeFeedback(frame));
    irmv::hardware::TorqueOutput output;
    output.count = 2;
    output.torque[0] = 1.0;
    output.torque[1] = 1.0;
    CHECK(!backend.Write(1, output).accepted);
  }

  // A supplied-but-invalid native side is not replaced by a derived value and
  // does not make the active logical axes healthy.
  {
    auto config = Config(ParallelControlSpace::LogicalJoint, true, true, false);
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    auto frame = Frame(true, true);
    frame.feedback.valid = false;
    frame.feedback.q.values[0] = 0.05;
    frame.feedback.q.values[1] = -0.04;
    frame.actuators.q.values[0] = 0.2;
    frame.actuators.q.values[1] = -0.18;
    CHECK(exchange.InstallNativeFeedback(frame));
    const auto read = backend.Read(1);
    CHECK(!read.joints[0].valid);
    CHECK(!read.joints[1].valid);
    const auto* observed = backend.ParallelFeedbackLatest();
    CHECK(!observed->bindings[0].logical_joints[0].position_valid);
    CHECK(observed->bindings[0].actuators[0].position_valid);
  }

  // A native logical channel is authoritative for logical control even when
  // the observation-only motor projection fails.
  {
    auto config =
        Config(ParallelControlSpace::LogicalJoint, true, false, false);
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    auto frame = Frame(true, false);
    frame.feedback.q.values[0] = 0.9;
    frame.feedback.q.values[1] = 0.0;
    frame.feedback.dq.values[0] = 0.2;
    frame.feedback.dq.values[1] = -0.1;
    frame.feedback.tau.values[0] = 0.3;
    frame.feedback.tau.values[1] = 0.4;
    CHECK(exchange.InstallNativeFeedback(frame));
    const auto read = backend.Read(1);
    CHECK(read.joints[0].valid);
    CHECK(read.joints[0].q == 0.9);
    CHECK(read.joints[1].q == 0.0);
    const auto* observed = backend.ParallelFeedbackLatest();
    CHECK(observed->bindings[0].logical_joints[0].position_valid);
    CHECK(!observed->bindings[0].actuators[0].position_valid);
    irmv::hardware::TorqueOutput output;
    output.count = 2;
    output.torque[0] = 1.0;
    output.torque[1] = -1.0;
    CHECK(backend.Write(1, output).accepted);
    irmv::simulation::TorqueFrame torque;
    CHECK(exchange.TryTakeTorque(&torque));
    CHECK(torque.torque.tau.values[0] == 1.0);
    CHECK(torque.torque.tau.values[1] == -1.0);
  }

  // Direct-motor destination keeps the binding's common physical cap.
  {
    auto config = Config(ParallelControlSpace::DirectMotor, false, true, true);
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    auto frame = Frame(false, true);
    frame.actuators.q.values[0] = 0.2;
    frame.actuators.q.values[1] = -0.18;
    CHECK(exchange.InstallNativeFeedback(frame));
    irmv::hardware::TorqueOutput output;
    output.count = 2;
    output.torque[0] = 100.0;
    output.torque[1] = -40.0;
    CHECK(backend.Write(1, output).accepted);
    irmv::simulation::TorqueFrame torque;
    CHECK(exchange.TryTakeTorque(&torque));
    CHECK(std::abs(torque.torque.tau.values[0] - 5.0) < 1e-12);
    CHECK(std::abs(torque.torque.tau.values[1] + 2.0) < 1e-12);
  }

  // A converted logical destination is scaled to the model's logical-joint
  // torque limits, not only to the active motor's limit.
  {
    auto config = Config(ParallelControlSpace::DirectMotor, true, false, false);
    config.parallel_bindings[0].logical_torque_limit = {0.5, 0.4};
    irmv::simulation::SimulationExchange exchange(2);
    irmv::hardware::SimBackend backend(config, exchange);
    backend.Initialize();
    auto frame = Frame(true, false);
    frame.feedback.q.values[0] = 0.05;
    frame.feedback.q.values[1] = -0.04;
    CHECK(exchange.InstallNativeFeedback(frame));
    const auto solution = irmv::kinematics::SolveActuators(
        config.parallel_bindings[0].geometry, {0.05, -0.04});
    CHECK(solution.has_value());
    const auto mapped = irmv::kinematics::LogicalTorqueFromActuator(
        solution->jacobian, {50.0, 50.0});
    CHECK(mapped.has_value());
    double scale = 1.0;
    for (std::size_t side = 0; side < 2; ++side) {
      const double limit =
          config.parallel_bindings[0].logical_torque_limit[side];
      if (std::abs((*mapped)[side]) > limit)
        scale = std::min(scale, limit / std::abs((*mapped)[side]));
    }
    irmv::hardware::TorqueOutput output;
    output.count = 2;
    output.torque[0] = 50.0;
    output.torque[1] = 50.0;
    CHECK(backend.Write(1, output).accepted);
    irmv::simulation::TorqueFrame torque;
    CHECK(exchange.TryTakeTorque(&torque));
    CHECK(std::abs(torque.torque.tau.values[0] - (*mapped)[0] * scale) < 1e-12);
    CHECK(std::abs(torque.torque.tau.values[1] - (*mapped)[1] * scale) < 1e-12);
    CHECK(std::abs(torque.torque.tau.values[0]) <=
          config.parallel_bindings[0].logical_torque_limit[0] + 1e-12);
    CHECK(std::abs(torque.torque.tau.values[1]) <=
          config.parallel_bindings[0].logical_torque_limit[1] + 1e-12);
  }

  c.backend = "sim";
  bool refused = false;
  try {
    hardware::MakeBackend(c);
  } catch (...) {
    refused = true;
  }
  CHECK(refused);
  CHECK(hardware::MakeBackend(c, x) != nullptr);
  return 0;
}
