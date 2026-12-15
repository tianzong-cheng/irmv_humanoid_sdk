#pragma once

#include <array>
#include <cstddef>

#include "irmv/configuration/config.hpp"
#include "irmv/hardware/backend.hpp"
#include "irmv/protocol/types.hpp"
#include "irmv/protocol/validation.hpp"
#include "irmv/runtime/fault_tracker.hpp"

namespace irmv::runtime {

// The ordinary grace window covers only inputs with no observations yet.
// Real receive-only Boot separately tracks pairs waiting for communication.
struct FeedbackObservation {
  std::array<bool, protocol::kMaxJoints> joints{};
  bool imu{false};
  // A communication gap invalidated both slots of a parallel binding.
  std::array<bool, protocol::kMaxJoints> awaiting_partner{};

  // Marks every required input this snapshot carries a sample for. A sample is
  // an observation when it is not the documented all-default shape of an input
  // that has never delivered a frame.
  void Observe(const protocol::FeedbackSnapshot &feedback,
               std::size_t joint_count);
};

struct SafetyReport {
  bool healthy{false};
  bool fault{false};
  // A required input is still warming up or Real is awaiting stable links.
  bool awaiting_feedback{false};
  bool stale_feedback{false};
  bool frequency_low{false};
  bool feedback_invalid{false};
  bool driver_error{false};
  bool position_exceeded{false};
  bool velocity_exceeded{false};
  bool imu_invalid{false};
  bool damping_eligible{false};
  protocol::FaultReason reason{protocol::FaultReason::None};
  // The bounded, published view. Appended in priority order and dropped at
  // capacity, exactly as before.
  protocol::FaultReport details;
  // The complete internal diagnostic of the same check: every established
  // condition separately, never derived from the truncated details above.
  // CheckFeedback resets `count` and rewrites entries as they are appended; a
  // caller that reuses the report must read only the first `count` entries.
  FaultObservationBatch observations;
};

struct ControlOutput {
  bool valid{false};
  hardware::TorqueOutput output;
};

// Unclamped command-induced torque of one joint for a candidate command at the
// given measured state:
//
//   kp * (q_target - q) + kd * (dq_target - dq) + tau_ff
//
// Entry continuity and the optional in-session slew bound compare this value
// against the same expression for another command at the same feedback. It is
// a command expression, not an actuator torque: measured-state changes and the
// physical plant are not included, and the written torque is still clamped to
// torque_limits.
double RawTrackingTorque(const protocol::JointVector &joints,
                         const protocol::FeedbackSnapshot &feedback,
                         std::size_t index);

// Validates the protocol shape, joint layout, and command values. Every value
// must be finite. A command is rejected when a target velocity exceeds
// target_velocity_limits, kp/kd exceeds
// runtime.safety.command_limits.kp/kd, or the feed-forward torque exceeds
// runtime.safety.command_limits.tau_ff. A position target leaves the joint's
// position limits only when runtime.safety.enforce_target_position_limits is
// true, which is the default. A rejected command is not clamped or partially
// applied; the owning session treats it as invalid.
protocol::ValidationResult ValidateTrackingCommand(
    const configuration::RuntimeConfig &config,
    const protocol::JointCommand &command);

// Call Observe before checking a snapshot during the ordinary boot grace.
// Missing first frames wait only during grace. In Real receive-only Boot,
// motor communication gaps can recur and keep the report unhealthy until
// they clear. Driver errors are reported as warnings and do not latch a
// fault; invalid measurements and limit violations still fault. The required
// IMU keeps its normal grace and validity checks.
//
// `report` is caller-owned storage. Only the scalar verdict fields and the two
// container counts are reset; the preallocated detail storage is rewritten as
// entries are appended, so a caller that keeps one report across ticks does not
// reconstruct the 1024-entry observation batch on every tick. The unused tail
// is never read.
void CheckFeedback(const configuration::RuntimeConfig &config,
                   const protocol::FeedbackSnapshot &feedback,
                   protocol::TimeUs now_us, bool boot_grace,
                   const FeedbackObservation &observed, SafetyReport &report,
                   bool passive_boot = false);

// Computes the torque command for tracking. Any malformed, out of range or
// non-finite input rejects the whole command: no partial output is produced.
// The snapshot must report the configured joint count, otherwise the measured
// state is incomplete and no torque is produced. Freshness of the measured
// state is not evaluated here.
ControlOutput ComputeTracking(const configuration::RuntimeConfig &config,
                              const protocol::JointCommand &command,
                              const protocol::FeedbackSnapshot &feedback);

// Computes the safety damping torque for the measured joint velocities. Any
// invalid, disconnected or non-finite joint sample rejects the whole command.
// Freshness of the measured state is not evaluated here.
ControlOutput ComputeDamping(const configuration::RuntimeConfig &config,
                             const protocol::FeedbackSnapshot &feedback);

}  // namespace irmv::runtime
