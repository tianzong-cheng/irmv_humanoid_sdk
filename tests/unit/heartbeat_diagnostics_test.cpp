#include "irmv/runtime/heartbeat_diagnostics.hpp"

#include <cstddef>
#include <cstdint>

#include "irmv/protocol/types.hpp"
#include "support/check.hpp"

namespace {

using irmv::protocol::FeedbackSnapshot;
using irmv::protocol::JointFeedback;
using irmv::protocol::kMaxJoints;
using irmv::protocol::TimeUs;
using irmv::runtime::CollectHeartbeatModeChanges;
using irmv::runtime::HeartbeatModeChange;
using irmv::runtime::HeartbeatModeState;

constexpr TimeUs kTimeoutUs = 20;

FeedbackSnapshot Snapshot(std::size_t count) {
  FeedbackSnapshot feedback;
  feedback.count = static_cast<std::uint32_t>(count);
  return feedback;
}

void Observe(FeedbackSnapshot &feedback, std::size_t index, std::uint8_t mode,
             TimeUs rx_stamp_us) {
  JointFeedback &joint = feedback.joints[index];
  joint.heartbeat_observed = true;
  joint.heartbeat_mode = mode;
  joint.rx_stamp_us = rx_stamp_us;
}

std::size_t Collect(const FeedbackSnapshot &feedback, std::size_t joint_count,
                    TimeUs now_us, HeartbeatModeState *state,
                    HeartbeatModeChange *changes, std::size_t capacity) {
  return CollectHeartbeatModeChanges(feedback, joint_count, now_us, kTimeoutUs,
                                     state, changes, capacity);
}

}  // namespace

int main() {
  HeartbeatModeState state;
  HeartbeatModeChange changes[4];

  // The first observed Mode is reported as an observation, not a transition,
  // and the original receive stamp is preserved.
  FeedbackSnapshot feedback = Snapshot(2);
  Observe(feedback, 0, 3, 1000);
  std::size_t count = Collect(feedback, 2, 1010, &state, changes, 4);
  CHECK(count == 1);
  CHECK(changes[0].joint == 0);
  CHECK(!changes[0].had_previous);
  CHECK(changes[0].current == 3);
  CHECK(changes[0].rx_stamp_us == 1000);
  CHECK(changes[0].fresh);

  // The same sampled Mode is silent, even when the loop repeats the snapshot.
  count = Collect(feedback, 2, 1015, &state, changes, 4);
  CHECK(count == 0);

  // A real transition names the previous and the new value and preserves the
  // new frame's receive stamp.
  Observe(feedback, 0, 0, 1020);
  count = Collect(feedback, 2, 1030, &state, changes, 4);
  CHECK(count == 1);
  CHECK(changes[0].had_previous);
  CHECK(changes[0].previous == 3);
  CHECK(changes[0].current == 0);
  CHECK(changes[0].rx_stamp_us == 1020);
  CHECK(changes[0].fresh);

  // A sampled frame older than the feedback timeout is reported, but marked
  // stale instead of being silently treated as a current observation.
  Observe(feedback, 0, 4, 1100);
  count = Collect(feedback, 2, 1200, &state, changes, 4);
  CHECK(count == 1);
  CHECK(changes[0].current == 4);
  CHECK(changes[0].rx_stamp_us == 1100);
  CHECK(!changes[0].fresh);

  // A causal stamp is required; a stamp from the evaluation clock's future is
  // not fresh.
  Observe(feedback, 0, 5, 2200);
  count = Collect(feedback, 2, 2200 - 1, &state, changes, 4);
  CHECK(count == 1);
  CHECK(changes[0].current == 5);
  CHECK(!changes[0].fresh);

  // A missing heartbeat is not an observation and does not clear the cache: a
  // later frame with the same Mode is still silent.
  feedback.joints[0].heartbeat_observed = false;
  count = Collect(feedback, 2, 2210, &state, changes, 4);
  CHECK(count == 0);
  Observe(feedback, 0, 5, 2201);
  count = Collect(feedback, 2, 2211, &state, changes, 4);
  CHECK(count == 0);

  // Both joints can change in one snapshot, and the joint count the caller
  // knows bounds what is inspected.
  Observe(feedback, 0, 1, 2220);
  Observe(feedback, 1, 2, 2220);
  count = Collect(feedback, 2, 2230, &state, changes, 4);
  CHECK(count == 2);
  CHECK(changes[0].joint == 0);
  CHECK(changes[1].joint == 1);
  CHECK(changes[1].current == 2);

  Observe(feedback, 0, 7, 2240);
  count = Collect(feedback, 1, 2250, &state, changes, 4);
  CHECK(count == 1);
  CHECK(changes[0].joint == 0);

  // A bounded output drops the report but still advances the cache, so the
  // dropped change is never replayed later as if it were new.
  Observe(feedback, 1, 9, 2260);
  count = Collect(feedback, 2, 2270, &state, changes, 0);
  CHECK(count == 0);
  count = Collect(feedback, 2, 2270, &state, changes, 4);
  CHECK(count == 0);

  // The protocol maximum is clamped: a snapshot cannot drive a larger loop.
  FeedbackSnapshot wide = Snapshot(kMaxJoints + 3);
  count = Collect(wide, kMaxJoints + 3, 3000, &state, changes, 4);
  CHECK(count == 0);
  return 0;
}
