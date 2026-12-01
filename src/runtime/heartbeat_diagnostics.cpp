#include "irmv/runtime/heartbeat_diagnostics.hpp"

#include <algorithm>

namespace irmv::runtime {

std::size_t CollectHeartbeatModeChanges(
    const protocol::FeedbackSnapshot &feedback, std::size_t joint_count,
    HeartbeatModeState *state, HeartbeatModeChange *out,
    std::size_t capacity) noexcept {
  if (state == nullptr) {
    return 0;
  }
  const std::size_t count = std::min<std::size_t>(
      {joint_count, feedback.count, protocol::kMaxJoints});
  std::size_t written = 0;
  for (std::size_t index = 0; index < count; ++index) {
    const protocol::JointFeedback &joint = feedback.joints[index];
    if (!joint.heartbeat_observed) {
      continue;
    }
    const bool first = !state->observed[index];
    const bool changed = first || state->mode[index] != joint.heartbeat_mode;
    if (changed && out != nullptr && written < capacity) {
      HeartbeatModeChange &change = out[written];
      change.joint = index;
      change.had_previous = !first;
      change.previous = first ? 0 : state->mode[index];
      change.current = joint.heartbeat_mode;
      ++written;
    }
    state->observed[index] = true;
    state->mode[index] = joint.heartbeat_mode;
  }
  return written;
}

}  // namespace irmv::runtime
