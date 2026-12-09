#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "irmv/configuration/config.hpp"
#include "irmv/hardware/backend.hpp"
#include "irmv/hardware/device_lease.hpp"
#include "irmv/hardware/driver_port.hpp"
#include "irmv/kinematics/parallel_joint.hpp"

namespace irmv::hardware {

// Write refusal codes. They are explicit so the runtime can tell a missing
// device from an output the backend refused to submit.
inline constexpr std::uint32_t kBackendUnavailableError = 1;
inline constexpr std::uint32_t kInvalidOutputError = 3;
// A configured parallel binding has no usable current feedback, so a non-zero
// request for it cannot be mapped. Exact zero never uses this code.
inline constexpr std::uint32_t kParallelFeedbackUnavailableError = 4;
// The current pair feedback cannot be converted (singular or failed closure)
// or its torque cannot be bounded by the motor limits.
inline constexpr std::uint32_t kParallelMappingError = 5;

// The device-owning backend. It acquires the exclusive lease before the port is
// opened, keeps both for its lifetime, and never falls back to a fake device or
// to an old command cache when a write is refused.
//
// The backend does not implement PD, damping or the safety state machine: the
// runtime computes the target once and this class only transports it. For a
// configured parallel binding it is also the only place where the physical
// motors and the logical joints meet: feedback and torque are converted on the
// current sample, never through a cached transform that outlived a failed read.
class RealBackend final : public Backend {
 public:
  RealBackend(const configuration::RuntimeConfig &config,
              std::unique_ptr<DriverPort> port);
  ~RealBackend() override;

  RealBackend(const RealBackend &) = delete;
  RealBackend &operator=(const RealBackend &) = delete;

  // Throws when the configuration carries no hardware table, when the lease is
  // held elsewhere, when the port cannot open or when arming is cancelled.
  // Arming opens the port, submits an all-zero frame, enables every motor
  // individually and submits zero again. A failure after the first enable
  // attempt submits zero and disables every attempted motor best effort under
  // the lease; the port is closed and the lease released before the exception
  // leaves. Those are host submissions, never proof of physical state.
  void Initialize() override;

  // Composition-level cancellation seam consulted only while Initialize arms
  // the device: before opening it, before the initial zero frame, before every
  // per-motor enable and before the zero frame after enabling. A signal cannot
  // interrupt a synchronous vendor submission, so a check happens only between
  // submissions. A null callback means no cancellation.
  void SetStopRequested(std::function<bool()> stop_requested);

  // Host monotonic clock used to stamp a per-axis disable submission after its
  // send returns. It must share the receive-stamp domain (steady_clock). The
  // default is the host steady clock; a test substitutes a deterministic one.
  void SetBenchClock(std::function<protocol::TimeUs()> clock);
  protocol::FeedbackSnapshot Read(protocol::TimeUs now_us) override;
  WriteResult Write(protocol::TimeUs now_us,
                    const TorqueOutput &output) override;
  void Close() override;

  bool SupportsBenchDisable() const noexcept override { return true; }
  BenchBeginResult BeginBench(protocol::TimeUs now_us) override;
  BenchStatus BenchEvidence(protocol::TimeUs now_us) const override;
  BenchPose BenchPoseLatest() const override;
  const ParallelFeedbackSnapshot *ParallelFeedbackLatest()
      const noexcept override;
  FeedbackFaultView FeedbackFaults() const noexcept override {
    return {feedback_faults_.data(), feedback_fault_count_};
  }
  std::uint32_t FeedbackFrequencyBinding(
      std::uint32_t slot) const noexcept override;

 private:
  // What the most recent Read established for one configured pair. Every
  // configured entry is cleared on Read and the whole array on Close; a failed
  // sample therefore leaves nothing for Write to reuse.
  struct PairState {
    bool usable{false};
    kinematics::Jacobian jacobian{};
    // Oldest and newest receive stamps of the usable pair. Age is judged from
    // the oldest; the newest bounds a stamp that is still from the future when
    // the command is submitted.
    protocol::TimeUs rx_stamp_us{0};
    protocol::TimeUs newest_rx_stamp_us{0};
  };

  // Clear only the configured pair slots on every read; reset the whole fixed
  // array when the backend is initialized or closed.
  void ClearPairStates() noexcept;
  void ResetPairStates() noexcept;

  // Applies the heartbeat evidence of the last port read to the latched bench
  // axes. A non-zero Mode after the submission permanently revokes that axis;
  // a fresh Mode=0 after the submission is the only standby evidence.
  void UpdateBenchEvidence() noexcept;

  // True when the composition layer asked to stop. A callback that throws is
  // treated as a stop request: arming must not continue on an unknown answer.
  bool StopRequested() const noexcept;

  // Best-effort rollback under the lease after at least one enable attempt.
  // Submits zero, then disables every attempted motor individually; one
  // refusal or exception never prevents the remaining motors from being
  // cleaned up. All submissions run before any message is formatted. Returns
  // one human-readable line naming every outcome; the caller appends it to the
  // exception and closes the port.
  std::string CleanupAfterEnableAttempts(std::size_t attempted);

  configuration::RuntimeConfig config_;
  std::unique_ptr<DriverPort> port_;
  DeviceLease lease_;
  std::function<bool()> stop_requested_;
  std::function<protocol::TimeUs()> bench_clock_;
  bool initialized_{false};
  std::array<PairState, protocol::kMaxJoints> pair_states_{};
  std::size_t pair_count_{0};
  std::size_t binding_count_{0};
  // Both sides of the latest read, in config binding order. Cleared on every
  // Read so a failed sample cannot leave an older observation behind.
  ParallelFeedbackSnapshot parallel_feedback_{};
  // The first failed predicate of each parallel binding, in check order.
  std::array<FeedbackFault, kMaxParallelBindings> feedback_faults_;
  std::size_t feedback_fault_count_{0};

  // Bench latch and its evidence. The latch is set before the first disable
  // submission and never cleared. Heartbeats are copied from the same port read
  // that produced Read's snapshot; readiness uses the newest post-submit Mode,
  // and the pose view keeps the logical values the pair read already solved.
  bool bench_latched_{false};
  std::size_t bench_axis_count_{0};
  std::array<BenchAxisEvidence, protocol::kMaxJoints> bench_axes_{};
  HeartbeatEvidence bench_heartbeats_{};
  BenchPose bench_pose_{};
};

}  // namespace irmv::hardware
