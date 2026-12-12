#pragma once

#include <array>
#include <cstddef>

#include "irmv/configuration/config.hpp"
#include "irmv/hardware/backend.hpp"
#include "irmv/protocol/types.hpp"
#include "irmv/protocol/validation.hpp"
#include "irmv/runtime/fault_tracker.hpp"

namespace irmv::runtime {

// Which required inputs have ever delivered a sample, one flag per possible
// joint plus one for the IMU. The boot grace window only excuses an input that
// was never observed at all: a sample that goes missing after the input has
// already delivered a frame is judged like any other invalid feedback, so a
// backend that goes quiet after its first frame faults at once instead of
// waiting out the window.
//
// The caller updates the history from the snapshot of the tick *before* it
// calls CheckFeedback, so the tick that carries an input's first sample already
// counts as observed. A first frame that is erroneous is therefore judged
// rather than excused: an unobserved input is the documented all-default shape
// a backend reports when it has never delivered a frame, not a frame that
// merely claims absence.
struct FeedbackObservation {
  std::array<bool, protocol::kMaxJoints> joints{};
  bool imu{false};
  // Real only. A newly arrived motor (or newly formed pair) needs a
  // second frame to measure frequency. This never extends freshness.
  std::array<protocol::TimeUs, protocol::kMaxJoints> frequency_start_us{};
  std::array<bool, protocol::kMaxJoints> awaiting_partner{};
  bool waiting_for_motors{false};

  // Marks every required input this snapshot carries a sample for. A sample is
  // an observation when it is not the documented all-default shape of an input
  // that has never delivered a frame.
  void Observe(const protocol::FeedbackSnapshot &feedback,
               std::size_t joint_count, protocol::TimeUs now_us = 0);
};

struct SafetyReport {
  bool healthy{false};
  bool fault{false};
  // The snapshot carries no observation at all for at least one required
  // sample inside the boot grace window, so this report is neither a fault nor
  // healthy: startup has to wait, keep commanding zero torque, and fault when
  // the configured grace/startup limit expires.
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

// Evaluates one feedback snapshot against the configuration limits and
// timeouts. Inside the boot grace window stale samples and low control
// frequency are recorded but not treated as faults; already observed invalid
// samples, driver errors, position and velocity violations always fault.
//
// A sample that has never been observed - the all-default sample of a backend
// that has not delivered a frame yet - is neither a fault nor healthy inside
// the grace window: absence is no observation, so it cannot satisfy a startup
// check and the report sets awaiting_feedback with healthy false while the
// caller keeps commanding zero torque. The boot deadline/startup limit stays
// the backstop: once the grace window has closed an absent sample faults
// exactly like invalid feedback, so a machine that never receives a frame
// still faults.
//
// `observed` is the history of `FeedbackObservation::Observe` over the previous
// ticks including this one, and it narrows the excuse to inputs that were never
// observed: once a joint or the required IMU has delivered a sample, a later
// absent or invalid sample is an observation of a failure and faults
// immediately, inside the grace window as well.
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
                   bool real_boot = false);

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
