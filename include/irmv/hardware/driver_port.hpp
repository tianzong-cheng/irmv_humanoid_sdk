#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "irmv/configuration/config.hpp"
#include "irmv/hardware/backend.hpp"
#include "irmv/protocol/types.hpp"

namespace irmv::hardware {

// One decoded drive heartbeat of a configured physical actuator. `observed`
// distinguishes "no heartbeat seen yet" from a real Mode=0 frame, because Mode
// 0 is itself a valid standby value. The stamp is the host monotonic receive
// time of the frame, never a re-stamp of a cached sample.
struct JointHeartbeat {
  bool observed{false};
  std::uint8_t mode{0};
  protocol::TimeUs rx_stamp_us{0};
};

// Per-axis heartbeat evidence in the port's configured physical order. A port
// that cannot expose decoded heartbeats leaves every entry unobserved; it never
// fabricates a standby mode.
using HeartbeatEvidence = std::array<JointHeartbeat, protocol::kMaxJoints>;

// One raw rotor sample of a configured actuator, before the adapter applies
// direction, reduction ratio and encoder zero. It is a Real-only diagnostic of
// the physical motor, not a coordinate of the control layout, and the stamp is
// the same receive stamp as the calibrated sample of the same read.
struct RotorFeedbackSample {
  bool available{false};
  double position_rad{0.0};
  double velocity_rad_s{0.0};
  double current_a{0.0};
  protocol::TimeUs rx_stamp_us{0};
};

// Raw rotor diagnostics of the most recent ReadLatest, in the port's configured
// physical order. A port without raw access leaves every entry unavailable.
using RotorFeedbackEvidence =
    std::array<RotorFeedbackSample, protocol::kMaxJoints>;

// Per-motor disable command of the pinned driver protocol. It is a raw motor
// command byte, not a torque frame, and the host receives no acknowledgement
// that the drive changed state: an accepted submission is not physical proof.
// Maintenance calls the same opcode through SendMotorCommand.
inline constexpr std::uint8_t kDisableMotorCommand = 0x00;

// The SDK-side boundary to the vendor driver. Everything the upper layers see
// is the protocol's canonical joint order; the adapter owns the conversion from
// motor-side quantities and the sparse (bus, motor_id) addressing.
//
// The port stays in physical motor space. `HardwareConfig::joints` is in the
// active slot order, but for a parallel binding both slots carry the two bound
// motors - never the logical values the policy sees when `logical_joint` is
// selected. The Real backend owns the motor/logical closure; the port neither
// solves geometry nor knows which slot is a logical axis or an independent
// joint. Maintenance and enable addressing therefore also name a motor.
class DriverPort {
 public:
  virtual ~DriverPort() = default;

  // Opens every configured bus and starts reception. Throws on failure and
  // leaves nothing open.
  virtual void Open(const configuration::HardwareConfig &hardware) = 0;

  // Latest coherent snapshot in canonical joint order, in physical actuator
  // quantities. Never blocks on a device read and never advances a receive
  // stamp by itself.
  virtual protocol::FeedbackSnapshot ReadLatest() = 0;

  // Heartbeat evidence from the same coherent upstream snapshot the last
  // ReadLatest copied. The default reports every axis unobserved: a port that
  // cannot decode heartbeats never claims standby.
  virtual HeartbeatEvidence ReadHeartbeatEvidence() { return {}; }

  // Raw rotor diagnostics from that same coherent snapshot, before the
  // adapter's calibration. The default reports every axis unavailable; a port
  // that cannot expose raw samples never fabricates them. Calling this before
  // Open or after Close returns the untouched shape.
  virtual RotorFeedbackEvidence ReadRotorEvidence() { return {}; }

  // Sends one canonical torque request, in the same physical actuator order.
  // Acceptance covers every bus the request touches; a partial submission is
  // not accepted.
  virtual WriteResult SendTorque(const TorqueOutput &output) = 0;

  // Explicit motion entry points. Read-only use never calls them; there is no
  // broadcast enable.
  virtual WriteResult EnableMotor(const std::string &bus_name,
                                  std::uint32_t motor_id) {
    static_cast<void>(bus_name);
    static_cast<void>(motor_id);
    return WriteResult{false, 1};
  }

  // Maintenance-only single-motor command (disable, enable, zero reset). It is
  // the one extra write the bench tool needs; the production motion path never
  // calls it. A port that cannot address a motor reports rejection.
  virtual WriteResult SendMotorCommand(const std::string &bus_name,
                                       std::uint32_t motor_id,
                                       std::uint8_t command) {
    static_cast<void>(bus_name);
    static_cast<void>(motor_id);
    static_cast<void>(command);
    return WriteResult{false, 1};
  }

  virtual void Close() noexcept = 0;
};

// Only the real build links the upstream runtime I/O. A build without
// IRMV_ENABLE_REAL_BACKEND returns nullptr, and the factory refuses instead of
// silently falling back to a fake device.
std::unique_ptr<DriverPort> MakeIrmvDriverPort();

}  // namespace irmv::hardware
