// The runtime record sample keeps a Sim binding's logical Bench pose valid even
// when the active motor slot could not be projected, while a Real pose still
// depends on the same tick's fresh feedback.
//
// MakeRecordSample lives in the runtime executable's loop translation unit, so
// this test compiles that source directly. It constructs the sample the loop
// would hand the recorder; no DDS peer, device or process is involved.
#include "irmv/configuration/config.hpp"
#include "irmv/hardware/backend.hpp"
#include "irmv/runtime/execution_fsm.hpp"
#include "irmv/runtime/runtime_loop.hpp"
#include "irmv/telemetry/record.hpp"
#include "support/check.hpp"
#include "support/runtime_fixture.hpp"

namespace irmv::runtime {

// Internal composition seam defined in runtime_loop.cpp.
telemetry::RecordSample MakeRecordSample(
    const configuration::RuntimeConfig &config,
    const hardware::Backend &backend, const ExecutionFsm &fsm,
    const runtime::TickResult &result, bool feedback_valid,
    protocol::TimeUs host_stamp_us);

}  // namespace irmv::runtime

namespace {

using irmv::configuration::ParallelBindingConfig;
using irmv::configuration::ParallelControlSpace;
using irmv::configuration::RuntimeConfig;
using irmv::hardware::Backend;
using irmv::hardware::BenchPose;
using irmv::hardware::TorqueOutput;
using irmv::hardware::WriteResult;
using irmv::protocol::FeedbackSnapshot;
using irmv::protocol::TimeUs;
using irmv::runtime::ExecutionFsm;
using irmv::runtime::MakeRecordSample;
using irmv::runtime::TickResult;
using irmv::telemetry::RecordSample;

class PoseBackend final : public Backend {
 public:
  void Initialize() override {}
  FeedbackSnapshot Read(TimeUs) override { return {}; }
  WriteResult Write(TimeUs, const TorqueOutput &) override { return {}; }
  void Close() override {}
  BenchPose BenchPoseLatest() const override { return pose; }

  BenchPose pose{};
};

RuntimeConfig Config(const char *backend) {
  RuntimeConfig config;
  config.backend = backend;
  config.control_period_us = 2000;
  config.joint_names = {"m0", "m1"};
  config.logical_joint_names = {"j0", "j1"};
  config.timeouts.feedback_us = 100;
  config.timeouts.imu_us = 100;
  ParallelBindingConfig binding;
  binding.name = "ankle";
  binding.actuator_names = {"m0", "m1"};
  binding.logical_joint_names = {"j0", "j1"};
  binding.active_slots = {0, 1};
  binding.control_space = ParallelControlSpace::DirectMotor;
  config.parallel_bindings.push_back(binding);
  return config;
}

TickResult Result(bool motor_valid, TimeUs motor_rx_stamp_us) {
  TickResult result;
  result.state.stamp_us = 1000;
  result.state.feedback.stamp_us = 1000;
  result.state.feedback.count = 2;
  for (std::size_t index = 0; index < 2; ++index) {
    auto &joint = result.state.feedback.joints[index];
    joint.valid = motor_valid;
    joint.connected = true;
    joint.rx_stamp_us = motor_rx_stamp_us;
  }
  return result;
}

BenchPose LogicalPose() {
  BenchPose pose;
  pose.available = true;
  pose.joint_count = 2;
  pose.measured_q[0] = 0.05;
  pose.measured_q[1] = -0.04;
  pose.joint_valid[0] = true;
  pose.joint_valid[1] = true;
  return pose;
}

}  // namespace

int main() {
  // Sim: the active motor feedback is unusable, but the same read's native
  // logical pose is valid. The Bench columns keep their own validity.
  {
    const RuntimeConfig config = Config("sim");
    ExecutionFsm fsm(config, irmv::test::FixtureRuntimeId());
    PoseBackend backend;
    backend.pose = LogicalPose();
    const RecordSample sample =
        MakeRecordSample(config, backend, fsm, Result(false, 1000), false, 0);
    CHECK(sample.bench_pose_available);
    CHECK(sample.bench_pose_joint_count == 2);
    CHECK(!sample.joint_valid[0]);
    CHECK(!sample.joint_valid[1]);
    CHECK(sample.bench_pose_joint_valid[0]);
    CHECK(sample.bench_pose_joint_valid[1]);
    CHECK(sample.bench_pose_measured_q[0] == 0.05);
    CHECK(sample.bench_pose_measured_q[1] == -0.04);
    CHECK(sample.bench_pose_joints[0].View() == "j0");
    CHECK(sample.bench_pose_joints[1].View() == "j1");
  }
  // Real: the Bench pose still requires the same tick's fresh active feedback.
  {
    const RuntimeConfig config = Config("real");
    ExecutionFsm fsm(config, irmv::test::FixtureRuntimeId());
    PoseBackend backend;
    backend.pose = LogicalPose();
    const RecordSample fresh =
        MakeRecordSample(config, backend, fsm, Result(true, 950), true, 0);
    CHECK(fresh.joint_valid[0]);
    CHECK(fresh.bench_pose_joint_valid[0]);
    const RecordSample stale =
        MakeRecordSample(config, backend, fsm, Result(true, 800), true, 0);
    CHECK(!stale.joint_valid[0]);
    CHECK(!stale.bench_pose_joint_valid[0]);
  }
  return 0;
}
