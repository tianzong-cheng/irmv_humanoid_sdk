#include "native_coordinator.hpp"

#include <limits>
#include <nlohmann/json.hpp>

#include "irmv/simulation/barrier.hpp"
#include "support/check.hpp"

namespace {
using namespace irmv::simulation;
using Kind = NativeAction::Kind;
constexpr Role kRuntime = Role::Runtime;
constexpr Role kApp = Role::Application;

struct Run {
  NativeCoordinator c{
      nlohmann::json{{"run_id", std::string(32, '1')},
                     {"runtime_id", std::string(32, '2')},
                     {"config_digest", std::string(64, '3')},
                     {"application_digest", std::string(64, '4')},
                     {"engine_digest", std::string(64, '5')},
                     {"physics_dt_us", 1000},
                     {"control_dt_us", 2000}}};
  Hello hello;
  Feedback fb;
  Frame frame;

  Run() {
    frame.identity.run_id.fill(0x11);
    hello.runtime_id.fill(0x22);
    hello.config_digest.fill(0x33);
    hello.application_digest.fill(0x44);
    hello.engine_digest.fill(0x55);
    fb.imu_quaternion[0] = 1;
    fb.q.count = fb.dq.count = fb.tau.count = 1;
    fb.valid = fb.imu_valid = true;
    c.Started();
    c.OnFeedback(fb);
    for (auto role : {kRuntime, kApp}) {
      hello.role = role;
      Send(role, hello);
    }
  }

  NativeActions Send(Role role, const Payload& value) {
    frame.identity.phase = c.phase();
    frame.payload = value;
    return c.Receive(role, frame);
  }

  MessageIdentity Message(MessageKind kind) const {
    MessageIdentity m;
    m.runtime_id = hello.runtime_id;
    m.kind = kind;
    return m;
  }

  MessageIdentity State(std::uint64_t seq) const {
    auto state = Message(MessageKind::State);
    state.sequence = seq;
    state.stamp_us = frame.identity.logical_us;
    state.execution_state = 2;
    state.output_action = 1;
    return state;
  }

  Torque Output(std::uint64_t seq) const {
    return {seq, true, seq, Message(MessageKind::Command), fb.q};
  }

  PhaseSeal seal;
  NativeActions Seal(Role role, std::initializer_list<MessageIdentity> values) {
    PhaseManifest m;
    m.sender = role;
    m.consumer = role == kRuntime ? kApp : kRuntime;
    m.identity = frame.identity;
    m.identity.phase = c.phase();
    for (const auto& v : values) {
      m.Add(v);
      Send(role, Manifest{role, v});
    }
    m.Close();
    seal = m.seal;
    return Send(role, seal);
  }

  NativeActions AckPhase(Role role) {
    Send(role, InventoryReady{role, seal});
    const auto d =
        role == kApp ? Disposition::BusinessConsumed : Disposition::Ingress;
    return Send(role, PhaseAck{role, d, seal});
  }

  NativeActions Complete(bool released = false) {
    fb.physics_step += 2;
    fb.engine_time_s += 0.002;
    return c.OnFeedback(fb, released);
  }
};

int Overlap() {
  Run r;
  CHECK(r.Send(kRuntime, r.Output(1)).empty());
  CHECK(r.c.write_accepted());
  CHECK(r.Send(kRuntime, r.Output(1)).empty() && !r.c.write_accepted());
  auto a = r.Seal(kRuntime, {r.State(1)});
  CHECK(a.size() == 2 && a[1].kind == Kind::Step && a[1].substeps == 2);
  CHECK(r.Complete().empty());
  r.AckPhase(kApp);
  CHECK(r.c.step() == 0 && r.c.physics_in_flight());
  r.Seal(kApp, {});
  a = r.AckPhase(kRuntime);
  CHECK(a.size() == 3 &&
        std::get<AppliedToStep>(a[0].frame.payload).write_id == 1);
  CHECK(a[0].frame.identity.phase == 3);
  CHECK(std::get<Feedback>(a[1].frame.payload).physics_step == 2);
  const auto generation = r.c.deadline_generation();
  CHECK(r.c.Receive(kRuntime, r.frame).empty());
  CHECK(r.c.deadline_generation() == generation && r.c.step() == 1);
  CHECK(r.c.Receive(kApp, r.frame).size() == 3);
  CHECK(r.c.state() == "Failed");
  return 0;
}

int FrozenStop() {
  Run r;
  r.Send(kRuntime, r.Output(1));
  r.Seal(kRuntime, {r.State(1)});
  CHECK(r.c.Shutdown().empty());
  auto a = r.Complete();
  CHECK(r.c.step() == 1 && a.size() == 4);
  CHECK(a[3].frame.identity.control_step == 0);
  CHECK(std::get<Feedback>(a[3].frame.payload).physics_step == 0);
  r.Send(kRuntime, r.Output(2));
  auto s = r.State(2);
  s.execution_state = 1;
  s.output_action = 0;
  a = r.Seal(kRuntime, {s});
  CHECK(a.size() == 1 && a[0].kind == Kind::Stop && !r.c.stop_proven());
  a = r.c.Stopped();
  CHECK(a.size() == 2 && r.c.stop_proven());
  CHECK(a[0].frame.identity.control_step == 0);
  CHECK(std::get<ShutdownCommitted>(a[0].frame.payload).write_id == 2);
  r.c.Fail("SDK close deadline");
  CHECK(r.c.state() == "Failed" && !r.c.stop_proven());
  return 0;
}

int NoDrive() {
  Run r;
  auto s = r.State(1);
  s.execution_state = 5;
  s.output_action = 3;
  auto t = Torque{0, false, 1, r.Message(MessageKind::Command), {}};
  r.Send(kRuntime, t);
  auto a = r.Seal(kRuntime, {s});
  CHECK(a.size() == 2 && a[1].no_drive && !a[1].torque.count);
  r.AckPhase(kApp);
  r.Complete();
  a = r.Send(kApp, LeaveReady{r.Message(MessageKind::Request),
                              r.Message(MessageKind::Result), s});
  CHECK(a.size() == 5 && r.c.runtime_only() && r.c.step() == 1);
  CHECK(r.c.Disconnect(kApp).empty());
  r.frame.identity.control_step = 1;
  r.frame.identity.logical_us = 2001;
  r.Send(kRuntime, r.Output(2));
  CHECK(r.c.state() == "Failed");
  return 0;
}

int Release(bool external, bool corrupt) {
  Run r;
  r.Send(kRuntime, r.Output(1));
  r.Seal(kRuntime, {r.State(1)});
  r.AckPhase(kApp);
  auto request = r.Message(MessageKind::Request);
  request.operation = external ? 6 : 3;
  request.request_id = 1;
  request.proposed_epoch = 2;
  request.producer_id[0] = 3;
  request.session_id[0] = 4;
  auto cmd = r.Message(MessageKind::Command);
  cmd.session_id = request.session_id;
  cmd.producer_id = request.producer_id;
  cmd.epoch = 2;
  cmd.sequence = 10;
  cmd.source_state_seq = 1;
  cmd.content_digest[0] = 1;
  if (!external) r.Send(kApp, FirstCommandProof{request, cmd});
  r.Seal(kApp, {request});
  r.AckPhase(kRuntime);
  r.Complete();
  r.frame.identity.control_step = 1;
  r.frame.identity.logical_us = 2001;
  auto state = r.State(2);
  state.execution_state = 3;
  state.output_action = 2;
  state.epoch = cmd.epoch;
  state.session_id = cmd.session_id;
  state.producer_id = cmd.producer_id;
  state.source_state_seq = cmd.sequence;
  auto result = state;
  result.kind = MessageKind::Result;
  result.request_id = external && corrupt ? 2 : 1;
  auto t = r.Output(2);
  t.command = cmd;
  if (!external && corrupt) t.command.content_digest[0] = 2;
  r.Send(kRuntime, t);
  auto a = r.Seal(kRuntime, {state, result});
  if (corrupt) {
    CHECK(r.c.state() == "Failed" && !r.c.physics_in_flight());
    return 0;
  }
  CHECK(a.size() == 2 && a[1].kind == Kind::Step && a[1].release == external);
  r.AckPhase(kApp);
  if (!external) r.Send(kApp, ReleaseArm{request, cmd, result, state});
  r.Seal(kApp, {});
  r.AckPhase(kRuntime);
  r.Complete(external);
  CHECK(r.c.release_state() == (external ? "Released" : "Armed"));
  CHECK(r.c.release_events().front().proof.first_command.sequence == 10);
  r.frame.identity.control_step = 2;
  r.frame.identity.logical_us = 4001;
  state.sequence = 3;
  state.stamp_us = r.frame.identity.logical_us;
  t.state_seq = t.write_id = 3;
  r.Send(kRuntime, t);
  a = r.Seal(kRuntime, {state});
  CHECK(a.size() == 2 && a[1].release == !external);
  r.Complete(!external);
  r.AckPhase(kApp);
  r.Seal(kApp, {});
  r.AckPhase(kRuntime);
  CHECK(r.c.step() == 3 && r.c.release_state() == "Released");
  CHECK(r.c.release_events().size() == 2);
  return 0;
}

int CancelAndStop() {
  Run r;
  r.Send(kRuntime, r.Output(1));
  r.Seal(kRuntime, {r.State(1)});
  r.c.Shutdown();
  auto a = r.c.Cancelled();
  CHECK(a.size() == 3 && r.c.step() == 0 && !r.c.physics_in_flight());
  auto s = r.State(2);
  s.execution_state = 5;
  s.output_action = 3;
  r.Send(kRuntime, Torque{0, false, 2, r.Message(MessageKind::Command), {}});
  a = r.Seal(kRuntime, {s});
  CHECK(a.size() == 1 && a[0].kind == Kind::Stop && a[0].no_drive);
  a = r.c.Stopped();
  CHECK(a.size() == 2 && r.c.stop_proven());
  CHECK(std::get<ShutdownCommitted>(a[1].frame.payload).write_id == 0);
  return 0;
}

int Invalid() {
  Run r;
  r.Send(kRuntime, r.Output(1));
  r.Seal(kRuntime, {r.State(1)});
  r.Send(kApp, PhaseAck{kApp, Disposition::BusinessConsumed, r.seal});
  CHECK(r.c.state() == "Failed" && r.c.physics_in_flight());
  Run bad;
  auto t = bad.Output(1);
  t.tau.values[0] = std::numeric_limits<double>::infinity();
  bad.Send(kRuntime, t);
  CHECK(bad.c.state() == "Failed");
  Run stop;
  stop.c.Shutdown();
  stop.Send(kRuntime, stop.Output(1));
  stop.Seal(kRuntime, {stop.State(1)});
  CHECK(stop.c.state() == "Failed" && !stop.c.stop_proven());
  Run bad_feedback;
  bad_feedback.Send(kRuntime, bad_feedback.Output(1));
  bad_feedback.Seal(kRuntime, {bad_feedback.State(1)});
  bad_feedback.fb.imu_valid = false;
  bad_feedback.Complete();
  CHECK(bad_feedback.c.state() == "Failed");
  Run duplicate;
  auto state = duplicate.State(1);
  duplicate.Send(kRuntime, Manifest{kRuntime, state});
  state.content_digest[0] = 1;
  duplicate.Send(kRuntime, Manifest{kRuntime, state});
  CHECK(duplicate.c.state() == "Failed");
  Run late;
  late.c.Timeout();
  CHECK(late.c.state() == "Failed" && late.c.Stopped().empty());
  return 0;
}
}  // namespace

int main() {
  CHECK(!Overlap());
  CHECK(!FrozenStop());
  CHECK(!NoDrive());
  for (bool external : {false, true}) {
    CHECK(!Release(external, false));
    CHECK(!Release(external, true));
  }
  CHECK(!CancelAndStop());
  CHECK(!Invalid());
  return 0;
}
