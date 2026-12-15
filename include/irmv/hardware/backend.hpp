#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "irmv/protocol/types.hpp"

namespace irmv::hardware {

struct TorqueOutput {
  std::uint32_t count{0};
  std::array<double, protocol::kMaxJoints> torque{};
  // Only tracking may ramp. Stop, damping and fallback writes are immediate.
  bool tracking{false};
};

struct WriteResult {
  // Acceptance means the host backend accepted the request. It does not prove
  // that physical hardware applied the requested torque.
  bool accepted{false};
  std::uint32_t error_code{0};
};

// A latched bench mode refuses every torque submission. The runtime does not
// call Write in that state; this is the backend's own defense in depth.
inline constexpr std::uint32_t kBenchLatchedError = 6;

// Bench evidence is deliberately outside the protocol snapshot: it is a
// host-side report of what the backend submitted and what decoded drive
// heartbeats later reported, never a measurement of torque or a safety claim.
//
// One configured physical axis. `disable_accepted` only means the host send
// path accepted the per-axis disable request. Readiness uses the newest
// heartbeat received strictly after the submission: it must be fresh and its
// Mode must be 0. A non-zero Mode revokes readiness only until a later fresh
// Mode=0 arrives; there is no permanent revocation, because a drive may still
// report its pre-disable mode after the host submission.
struct BenchAxisEvidence {
  bool disable_accepted{false};
  bool last_mode_observed{false};
  std::uint8_t last_mode{0};
  protocol::TimeUs submit_us{0};
  protocol::TimeUs last_mode_rx_us{0};
};

struct BenchStatus {
  // The latch is permanent within the process.
  bool latched{false};
  // True only when every configured physical axis accepted its disable and
  // still has fresh Mode=0 heartbeat evidence received after that submission.
  bool ready{false};
  std::uint32_t axis_count{0};
  std::uint32_t accepted_count{0};
  std::uint32_t ready_count{0};
  std::array<BenchAxisEvidence, protocol::kMaxJoints> axes{};
};

// What one latch attempt did. `attempted` counts every configured physical
// axis the backend tried exactly once; a refusal or exception on one axis never
// stops the remaining attempts.
struct BenchBeginResult {
  bool latched{false};
  std::uint32_t attempted{0};
  std::uint32_t accepted{0};
  std::uint32_t refused{0};
  std::uint32_t threw{0};
};

// Display measurements for a layout with parallel bindings: bound slots are in
// their logical-joint coordinates; independent joints stay in their own.
struct BenchPose {
  bool available{false};
  std::uint32_t joint_count{0};
  std::array<double, protocol::kMaxJoints> measured_q{};
  std::array<bool, protocol::kMaxJoints> joint_valid{};
};

// Where one observed coordinate came from. Unavailable is the absence of a
// measurement, never a fabricated zero.
enum class ParallelFeedbackSource : std::uint32_t {
  Unavailable = 0,
  RealMeasured = 1,
  SharedSolverDerived = 2,
  SimulationEngineFeedback = 3,
  SimulationEngineSolved = 4,
};

// One physical or logical coordinate of a parallel binding. Each field carries
// its own validity because a motor position can be usable while its velocity or
// torque estimate is not, and a logical side derived from an unusable pair has
// no fields at all.
struct ParallelAxisFeedback {
  bool position_valid{false};
  double position{0.0};
  bool velocity_valid{false};
  double velocity{0.0};
  bool feedback_torque_valid{false};
  double feedback_torque{0.0};
  ParallelFeedbackSource source{ParallelFeedbackSource::Unavailable};
};

// Optional Real-only raw rotor diagnostics, measured before the driver applies
// calibration. They are not symmetric axes and are absent when the port cannot
// expose them.
struct ParallelRotorFeedback {
  bool available{false};
  double position_rad{0.0};
  double velocity_rad_s{0.0};
  double current_a{0.0};
  protocol::TimeUs rx_stamp_us{0};
};

inline constexpr std::size_t kMaxParallelBindings = protocol::kMaxJoints / 2;

// Both sides of one binding, in binding order, from one backend read. The two
// arrays share the read's tick identity even when one side is invalid; the
// pair status is separate from per-axis validity.
struct ParallelBindingFeedback {
  std::array<ParallelAxisFeedback, 2> actuators{};
  std::array<ParallelAxisFeedback, 2> logical_joints{};
  // Waiting for two fresh, synchronized actuator samples.
  bool awaiting_partner{false};
  bool pair_valid{false};
  bool motor_stamps_valid{false};
  std::array<protocol::TimeUs, 2> motor_rx_stamp_us{};
  protocol::TimeUs motor_skew_us{0};
  std::array<ParallelRotorFeedback, 2> rotor{};
};

// Fixed-capacity observation of every configured binding, in config order.
struct ParallelFeedbackSnapshot {
  std::uint32_t count{0};
  std::array<ParallelBindingFeedback, kMaxParallelBindings> bindings{};
};

// Diagnostic origin, independent of the DDS fault report. The detail index
// refers to an active slot, a hardware slot, or a binding, respectively.
enum class FaultSource : std::uint8_t { ActiveAxis, Actuator, Binding };

// Distinct backend-only causes can share the same DDS condition.
enum class BindingFaultCause : std::uint8_t {
  None,
  Skew,
  Closure,
  VelocityProjection,
  TorqueProjection,
};

struct FeedbackFault {
  protocol::FaultDetail detail;
  FaultSource source{FaultSource::ActiveAxis};
  BindingFaultCause binding_cause{BindingFaultCause::None};
};

struct FeedbackFaultView {
  const FeedbackFault *data{nullptr};
  std::size_t size{0};
};

class Backend {
 public:
  virtual ~Backend() = default;

  virtual void Initialize() = 0;

  // An opened Real device remains passive until authorized activation.
  virtual bool ReceiveOnly() const noexcept { return false; }

  // Non-blocking coherent read of the current feedback. A backend that has not
  // produced a frame yet reports the configured joint count with every sample
  // at its all-default value - unobserved, unconnected, no receive stamp, no
  // driver error, and the zeros of an untouched sample. That shape is the
  // documented "nothing observed yet" the runtime's boot grace waits for: a
  // frame that claims absence while carrying any value is treated as an
  // observation and judged by it, and a fabricated valid zero measurement is
  // never a substitute.
  virtual protocol::FeedbackSnapshot Read(protocol::TimeUs now_us) = 0;
  virtual WriteResult Write(protocol::TimeUs now_us,
                            const TorqueOutput &output) = 0;
  virtual void Close() = 0;

  // Bench maintenance is a latched drive-disable mode, not a control mode. The
  // Real backend disables physical drives; the Sim backend carries its own
  // simulation-local latch and never claims physical evidence. Every other
  // backend refuses without a side effect.
  virtual bool SupportsBenchDisable() const noexcept { return false; }

  // Latches the bench mode and attempts one disable per configured physical
  // axis. It is called at most once per process and never throws: a refusal or
  // an exception on one axis is counted and the remaining axes are still
  // attempted. The latch is set before the first submission.
  virtual BenchBeginResult BeginBench(protocol::TimeUs now_us) {
    static_cast<void>(now_us);
    return BenchBeginResult{};
  }

  // Read-only bench evidence for the current tick. `now_us` is the caller's
  // tick clock, used to judge heartbeat freshness; it never refreshes a stamp.
  virtual BenchStatus BenchEvidence(protocol::TimeUs now_us) const {
    static_cast<void>(now_us);
    return BenchStatus{};
  }

  // Both sides of every configured binding from the latest read, in config
  // order. Returns nullptr when the configuration declares no bindings. The
  // pointer is owned by the backend and stays valid until the next Read or
  // Close; it is never a copy and never refreshed by Write.
  virtual const ParallelFeedbackSnapshot *ParallelFeedbackLatest()
      const noexcept {
    return nullptr;
  }

  // Protection evidence that would be lost when Read projects the raw sample.
  // The backend owns the view until the next Read or Close.
  virtual FeedbackFaultView FeedbackFaults() const noexcept { return {}; }

  // For backends that replace raw per-drive frequency by a coupled value,
  // identifies the binding that produced this sample, not either member.
  virtual std::uint32_t FeedbackFrequencyBinding(std::uint32_t) const noexcept {
    return protocol::kNoJointIndex;
  }

  // Optional pose coordinates from the latest read, independent of Bench.
  virtual BenchPose BenchPoseLatest() const { return BenchPose{}; }

  // True host capture time of the most recent feedback sample when the backend
  // transports it (Simulation); 0 means unavailable. It is never a logical
  // control stamp.
  virtual protocol::TimeUs FeedbackHostStampUs() const noexcept { return 0; }
};

}  // namespace irmv::hardware
