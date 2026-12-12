#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "irmv/hardware/backend.hpp"
#include "irmv/protocol/types.hpp"
#include "irmv/runtime/command_gate.hpp"
#include "irmv/runtime/fault_tracker.hpp"

namespace irmv::runtime {

// Bounded input of exactly one control tick. Every collection is fixed
// capacity: the transport layer drops what does not fit and counts it, so the
// control core never allocates. Stop requests travel in their own lane so that
// ordinary request traffic cannot crowd out a stop.
inline constexpr std::size_t kRequestBatchCapacity = 32;
inline constexpr std::size_t kStopRequestBatchCapacity = 8;
inline constexpr std::size_t kCommandBatchCapacity = 64;
inline constexpr std::size_t kHeartbeatBatchCapacity = 8;

// Bounded output of exactly one control tick. Results and events beyond the
// capacity are dropped and counted; the counters are cumulative over the life
// of the state machine.
inline constexpr std::size_t kResultCapacity = 32;
inline constexpr std::size_t kEventCapacity = 64;

struct TickInput {
  std::array<Received<protocol::ExecutionRequest>, kRequestBatchCapacity>
      requests{};
  std::size_t request_count{0};
  std::array<Received<protocol::ExecutionRequest>, kStopRequestBatchCapacity>
      stop_requests{};
  std::size_t stop_request_count{0};
  std::array<Received<protocol::JointCommand>, kCommandBatchCapacity>
      commands{};
  std::size_t command_count{0};
  std::array<Received<protocol::SupervisorHeartbeat>, kHeartbeatBatchCapacity>
      heartbeats{};
  std::size_t heartbeat_count{0};

  // Set by the standalone runtime entry when it wants the machine to stop
  // because the process is leaving. It is the runtime's own stop, never a
  // supervisor request: it carries no supervisor identity, answers nobody, is
  // handled after the received lanes so the state it commits is the state the
  // process leaves in, and can never be forged by a packet. No received stop is
  // displaced by it and a latched fault is never cleared by it. The transport
  // never sets this field.
  bool local_stop_requested{false};
};

// Structural event of one tick: transitions, latches, timeouts, rejections and
// notable actions.
enum class EventCode : std::uint32_t {
  None = 0,
  BootCompleted = 1,
  BootFailed = 2,
  StateChanged = 3,
  SessionAcquired = 4,
  SessionExpired = 5,
  AuthorizationGranted = 6,
  AuthorizationRevoked = 7,
  StopApplied = 8,
  CommandTimeout = 9,
  SourceStateTimeout = 10,
  SupervisorTimeout = 11,
  FaultLatched = 12,
  FaultOutputDegraded = 13,
  RecoveryReady = 14,
  ResetApplied = 15,
  RequestRejected = 16,
  ProtocolExhausted = 17,
};

struct RuntimeEvent {
  protocol::TimeUs stamp_us{0};
  protocol::Sequence tick{0};
  EventCode code{EventCode::None};
  protocol::ExecutionState from{protocol::ExecutionState::Boot};
  protocol::ExecutionState to{protocol::ExecutionState::Boot};
  protocol::RejectReason reject_reason{protocol::RejectReason::None};
  protocol::FaultReason fault_reason{protocol::FaultReason::None};
  protocol::StopReason stop_reason{protocol::StopReason::None};
  protocol::Id producer_id{};
  protocol::Sequence epoch{0};
  protocol::Sequence request_id{0};
};

struct TickResult {
  protocol::RobotState state;
  std::uint32_t result_count{0};
  std::array<protocol::ExecutionResult, kResultCapacity> results{};
  std::uint32_t event_count{0};
  std::array<RuntimeEvent, kEventCapacity> events{};
  hardware::TorqueOutput output;
  bool output_valid{false};
  // Boot completed its passive checks. The runtime must arm between ticks
  // and pass a fresh healthy window before leaving Boot.
  bool arm_requested{false};
  // Receive-only and latched bench ticks deliberately attempt no write.
  bool write_attempted{true};
  // True when the tick commands no drive. The local simulation
  // phase transports this as an explicit no-drive frame, never as an accepted
  // zero-torque write and never as a replay of an earlier torque.
  bool no_drive{false};
  hardware::WriteResult write_result;
  // Bench latch and readiness of this tick. A ready flag is evidence of
  // reported standby, never permission to operate the mechanism.
  bool bench_latched{false};
  bool bench_ready{false};
  std::uint64_t dropped_result_count{0};
  std::uint64_t dropped_event_count{0};
  // Fault conditions that newly appeared in this tick's observations; an empty
  // batch when none did. `dropped` counts the occurrences this tick could not
  // report. The pointed-to storage is owned by the state machine and stays
  // valid only until the next Tick call: a caller that keeps the batch past
  // that point must copy it. It is a non-owning view so that the ~1024-entry
  // batch is never constructed or copied on the tick path.
  const FaultObservationBatch *new_faults{nullptr};
};

}  // namespace irmv::runtime
