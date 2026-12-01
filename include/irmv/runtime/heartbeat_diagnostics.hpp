#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "irmv/protocol/types.hpp"

namespace irmv::runtime {

// One transition of a drive's own Mode field, derived only from decoded
// heartbeats the backend reported. It is a diagnostic of what the drive said,
// never a claim that a host enable changed the physical state.
struct HeartbeatModeChange {
  std::size_t joint{0};
  // False for the first observed Mode of this joint in the process.
  bool had_previous{false};
  std::uint8_t previous{0};
  std::uint8_t current{0};
};

// Per-joint cache of the last observed Mode. The caller owns one instance for
// the life of the process.
struct HeartbeatModeState {
  std::array<bool, protocol::kMaxJoints> observed{};
  std::array<std::uint8_t, protocol::kMaxJoints> mode{};
};

// Appends one change per joint whose observed Mode differs from the cached
// value, and returns how many were written. The first observation of a joint is
// reported with had_previous=false. A missing or unobserved heartbeat is not a
// change and does not clear the cache. The cache is updated even when `out` is
// full, so a bounded caller never re-reports old transitions.
std::size_t CollectHeartbeatModeChanges(
    const protocol::FeedbackSnapshot &feedback, std::size_t joint_count,
    HeartbeatModeState *state, HeartbeatModeChange *out,
    std::size_t capacity) noexcept;

}  // namespace irmv::runtime
