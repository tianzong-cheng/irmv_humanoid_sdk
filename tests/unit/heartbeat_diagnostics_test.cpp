#include "irmv/runtime/heartbeat_diagnostics.hpp"

#include <cstddef>
#include <cstdint>

#include "irmv/protocol/types.hpp"
#include "support/check.hpp"

namespace {

using irmv::protocol::FeedbackSnapshot;
using irmv::protocol::JointFeedback;
using irmv::protocol::kMaxJoints;
using irmv::runtime::CollectHeartbeatModeChanges;
using irmv::runtime::HeartbeatModeChange;
using irmv::runtime::HeartbeatModeState;

FeedbackSnapshot Snapshot(std::size_t count) {
  FeedbackSnapshot feedback;
  feedback.count = static_cast<std::uint32_t>(count);
  return feedback;
}

void Observe(FeedbackSnapshot &feedback, std::size_t index, std::uint8_t mode) {
  JointFeedback &joint = feedback.joints[index];
  joint.heartbeat_observed = true;
  joint.heartbeat_mode = mode;
}

}  // namespace

int main() {
  HeartbeatModeState state;
  HeartbeatModeChange changes[4];

  // The first observed Mode is reported as an observation, not a transition.
  FeedbackSnapshot feedback = Snapshot(2);
  Observe(feedback, 0, 3);
  std::size_t count =
      CollectHeartbeatModeChanges(feedback, 2, &state, changes, 4);
  CHECK(count == 1);
  CHECK(changes[0].joint == 0);
  CHECK(!changes[0].had_previous);
  CHECK(changes[0].current == 3);

  // An unchanged Mode is silent.
  count = CollectHeartbeatModeChanges(feedback, 2, &state, changes, 4);
  CHECK(count == 0);

  // A real transition names the previous and the new value.
  Observe(feedback, 0, 0);
  count = CollectHeartbeatModeChanges(feedback, 2, &state, changes, 4);
  CHECK(count == 1);
  CHECK(changes[0].had_previous);
  CHECK(changes[0].previous == 3);
  CHECK(changes[0].current == 0);

  // A missing heartbeat is not an observation and does not clear the cache: a
  // later frame with the same Mode is still silent.
  feedback.joints[0].heartbeat_observed = false;
  count = CollectHeartbeatModeChanges(feedback, 2, &state, changes, 4);
  CHECK(count == 0);
  feedback.joints[0].heartbeat_observed = true;
  count = CollectHeartbeatModeChanges(feedback, 2, &state, changes, 4);
  CHECK(count == 0);

  // Both joints can change in one snapshot, and the joint count the caller
  // knows bounds what is inspected.
  Observe(feedback, 0, 1);
  Observe(feedback, 1, 2);
  count = CollectHeartbeatModeChanges(feedback, 2, &state, changes, 4);
  CHECK(count == 2);
  CHECK(changes[0].joint == 0);
  CHECK(changes[1].joint == 1);
  CHECK(changes[1].current == 2);

  Observe(feedback, 0, 7);
  count = CollectHeartbeatModeChanges(feedback, 1, &state, changes, 4);
  CHECK(count == 1);
  CHECK(changes[0].joint == 0);

  // A bounded output drops the report but still advances the cache, so the
  // dropped change is never replayed later as if it were new.
  Observe(feedback, 1, 9);
  count = CollectHeartbeatModeChanges(feedback, 2, &state, changes, 0);
  CHECK(count == 0);
  count = CollectHeartbeatModeChanges(feedback, 2, &state, changes, 4);
  CHECK(count == 0);

  // The protocol maximum is clamped: a snapshot cannot drive a larger loop.
  FeedbackSnapshot wide = Snapshot(kMaxJoints + 3);
  count = CollectHeartbeatModeChanges(wide, kMaxJoints + 3, &state, changes, 4);
  CHECK(count == 0);
  return 0;
}
