#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "irmv/configuration/config.hpp"
#include "irmv/hardware/backend.hpp"
#include "irmv/protocol/types.hpp"

namespace irmv::hardware {

// Per-motor disable command of the pinned driver protocol. It is a raw motor
// command byte, not a torque frame, and the host receives no acknowledgement
// that the drive changed state: an accepted submission is not physical proof.
// Maintenance calls the same opcode through SendMotorCommand.
inline constexpr std::uint8_t kDisableMotorCommand = 0x00;

// The SDK-side boundary to the vendor driver. Everything the upper layers see
// is the protocol's canonical joint order; the adapter owns the conversion from
// motor-side quantities and the sparse (bus, motor_id) addressing.
//
// The port stays in physical actuator space. `HardwareConfig::joints` is in the
// active logical slot order, but for a parallel ankle both slots carry the two
// physical AB actuators - never the pitch/roll values the policy sees. The Real
// backend owns the AB/PR closure; the port neither solves geometry nor knows
// which slot is a logical pitch, roll or independent axis. Maintenance and
// enable addressing therefore also name a physical actuator.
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
