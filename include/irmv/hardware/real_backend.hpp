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
#include "irmv/hardware/parallel_ankle.hpp"

namespace irmv::hardware {

// Write refusal codes. They are explicit so the runtime can tell a missing
// device from an output the backend refused to submit.
inline constexpr std::uint32_t kBackendUnavailableError = 1;
inline constexpr std::uint32_t kInvalidOutputError = 3;
// A configured parallel ankle pair has no usable current feedback, so a
// non-zero request for it cannot be mapped. Exact zero never uses this code.
inline constexpr std::uint32_t kAnkleFeedbackUnavailableError = 4;
// The current pair feedback cannot be converted (singular or failed closure)
// or its torque cannot be bounded by the actuator limits.
inline constexpr std::uint32_t kAnkleMappingError = 5;

// The device-owning backend. It acquires the exclusive lease before the port is
// opened, keeps both for its lifetime, and never falls back to a fake device or
// to an old command cache when a write is refused.
//
// The backend does not implement PD, damping or the safety state machine: the
// runtime computes the target once and this class only transports it. For a
// configured parallel ankle it is also the only place where the physical AB
// actuators and the logical pitch/roll slots meet: feedback and torque are
// converted on the current sample, never through a cached transform that
// outlived a failed read.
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
  protocol::FeedbackSnapshot Read(protocol::TimeUs now_us) override;
  WriteResult Write(protocol::TimeUs now_us,
                    const TorqueOutput &output) override;
  void Close() override;

 private:
  // What the most recent Read established for one configured pair. Every
  // configured entry is cleared on Read and the whole array on Close; a failed
  // sample therefore leaves nothing for Write to reuse.
  struct PairState {
    bool usable{false};
    AnkleJacobian jacobian{};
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
  bool initialized_{false};
  std::array<PairState, protocol::kMaxJoints> pair_states_{};
  std::size_t pair_count_{0};
};

}  // namespace irmv::hardware
