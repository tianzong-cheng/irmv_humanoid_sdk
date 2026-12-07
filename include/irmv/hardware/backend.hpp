#pragma once

#include <array>
#include <cstdint>

#include "irmv/protocol/types.hpp"

namespace irmv::hardware {

struct TorqueOutput {
  std::uint32_t count{0};
  std::array<double, protocol::kMaxJoints> torque{};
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

// Display measurements for a layout with paired ankles: pairs are in their
// task-space PR coordinates; independent joints stay in their own coordinates.
struct BenchPose {
  bool available{false};
  std::uint32_t joint_count{0};
  std::array<double, protocol::kMaxJoints> measured_q{};
  std::array<bool, protocol::kMaxJoints> joint_valid{};
};

class Backend {
 public:
  virtual ~Backend() = default;

  virtual void Initialize() = 0;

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

  // Optional pose coordinates from the latest read, independent of Bench.
  virtual BenchPose BenchPoseLatest() const { return BenchPose{}; }

  // True host capture time of the most recent feedback sample when the backend
  // transports it (Simulation); 0 means unavailable. It is never a logical
  // control stamp.
  virtual protocol::TimeUs FeedbackHostStampUs() const noexcept { return 0; }
};

}  // namespace irmv::hardware
