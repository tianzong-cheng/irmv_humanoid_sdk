#pragma once
#include "irmv/configuration/config.hpp"
#include "irmv/hardware/backend.hpp"
#include "irmv/simulation/protocol.hpp"
namespace irmv::hardware {
class SimBackend;
}
namespace irmv::simulation {
struct FeedbackFrame {
  StepIdentity identity{};
  Feedback feedback{};
};
struct TorqueFrame {
  StepIdentity identity{};
  Torque torque{};
};
// One native coordinate set the adapter actually supplies for this step. A
// channel is present when the engine publishes it and valid when the engine
// flags that sample usable; values of an absent or invalid side are never
// substituted from another side or an earlier step.
struct NativeChannelSample {
  bool present{false};
  bool valid{false};
  Joints q{};
  Joints dq{};
  Joints tau{};
};
// Native channels installed with one engine step identity. `feedback` owns the
// body/IMU sample and the native logical channels; `actuators` carries an
// independently supplied native motor channel set for adapters that expose
// both sides. The shipped socket adapter installs only logical feedback.
struct NativeFeedbackFrame {
  StepIdentity identity{};
  Feedback feedback{};
  bool logical_present{true};
  NativeChannelSample actuators{};
};
// Entirely control-thread-owned, including all methods and Backend access.
// Loop driver installs decoded feedback and drains one torque before advancing.
// One outstanding torque slot; draining is host handoff, never physics
// completion.
class SimulationExchange {
 public:
  explicit SimulationExchange(std::uint32_t joint_count);
  // Advancing a control step requires increasing logical time. A strictly later
  // phase at the same step may reuse an identical feedback snapshot for a
  // frozen-time stop. Duplicate identities and pending output are refused.
  // InstallFeedback is the socket adapter entry point: its joint channels are
  // native logical feedback and no actuator channel is advertised.
  bool InstallFeedback(const FeedbackFrame &) noexcept;
  bool InstallNativeFeedback(const NativeFeedbackFrame &) noexcept;
  bool TryTakeTorque(TorqueFrame *) noexcept;
  // Host capture stamp of the installed feedback, 0 when none was observed.
  protocol::TimeUs FeedbackHostStampUs() const noexcept {
    return observed_ ? native_.feedback.host_stamp_us : 0;
  }

 private:
  friend class irmv::hardware::SimBackend;
  std::uint32_t count_;
  NativeFeedbackFrame native_{};
  TorqueFrame torque_{};
  bool observed_{false}, pending_{false}, written_{false};
  std::uint64_t write_id_{0};
  double feedback_hz_{0};
};
}  // namespace irmv::simulation
namespace irmv::hardware {
class SimBackend final : public Backend {
 public:
  SimBackend(const configuration::RuntimeConfig &,
             simulation::SimulationExchange &);
  void Initialize() override;
  protocol::FeedbackSnapshot Read(protocol::TimeUs) override;
  WriteResult Write(protocol::TimeUs, const TorqueOutput &) override;
  void Close() override;

  // The simulated drives have no physical disable channel or decoded mode
  // heartbeats. This latch is simulation-local: it completes inside the
  // process and must never be presented as Real equipment evidence.
  bool SupportsBenchDisable() const noexcept override { return true; }
  BenchBeginResult BeginBench(protocol::TimeUs now_us) override;
  BenchStatus BenchEvidence(protocol::TimeUs now_us) const override;
  protocol::TimeUs FeedbackHostStampUs() const noexcept override;
  const ParallelFeedbackSnapshot *ParallelFeedbackLatest()
      const noexcept override;
  BenchPose BenchPoseLatest() const override;

 private:
  const configuration::RuntimeConfig &config_;
  simulation::SimulationExchange &exchange_;
  ParallelFeedbackSnapshot parallel_{};
  BenchPose bench_pose_{};
  bool open_{false};
  bool bench_latched_{false};
};
}  // namespace irmv::hardware
