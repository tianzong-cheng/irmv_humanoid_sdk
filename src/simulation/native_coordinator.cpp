#include "native_coordinator.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "irmv/simulation/barrier.hpp"
#include "irmv/simulation/codec.hpp"

namespace irmv::simulation {
namespace {
using Message = MessageIdentity;
using Kind = MessageKind;
using Action = NativeAction::Kind;
constexpr Role kRuntime = Role::Runtime;
constexpr Role kApp = Role::Application;
constexpr auto kTracking = static_cast<unsigned>(protocol::Operation::Tracking);
constexpr auto kExternal =
    static_cast<unsigned>(protocol::Operation::EnterExternal);

template <std::size_t N>
void Identity(const nlohmann::json& value, std::array<std::uint8_t, N>& out) {
  const auto& s = value.get_ref<const std::string&>();
  constexpr std::string_view digits = "0123456789abcdef";
  if (s.size() != 2 * N || s.find_first_not_of(digits) != s.npos ||
      s.find_first_not_of('0') == s.npos)
    throw std::invalid_argument("invalid bootstrap identity");
  for (std::size_t i = 0; i < N; ++i)
    out[i] = static_cast<std::uint8_t>(16 * digits.find(s[2 * i]) +
                                       digits.find(s[2 * i + 1]));
}

bool Context(const Message& a, const Message& b) {
  return a.runtime_id == b.runtime_id && a.session_id == b.session_id &&
         a.producer_id == b.producer_id && a.epoch == b.epoch;
}

bool Authorizes(const Message& request, const Message& command) {
  return request.runtime_id == command.runtime_id &&
         request.session_id == command.session_id &&
         request.producer_id == command.producer_id &&
         request.proposed_epoch == command.epoch;
}

bool Applied(const Message& result, const Message& request,
             const Message& command, const Message& state) {
  return result.kind == Kind::Result && !result.status &&
         result.request_id == request.request_id &&
         result.supervisor_id == request.supervisor_id &&
         result.stamp_us == state.stamp_us && result.execution_state == 3 &&
         result.output_action == 2 && Context(result, command);
}

bool SameSeal(const PhaseSeal& a, const PhaseSeal& b) {
  return a.sender == b.sender && a.manifest_count == b.manifest_count &&
         a.manifest_digest == b.manifest_digest;
}

// Evidence windows are independent of the retransmission cache. Iterate newest
// first, so entry and source-state lookups normally finish on the first item.
template <class T, std::size_t N>
struct History {
  std::array<T, N> items;
  std::size_t next = 0, count = 0;

  T& Push() {
    auto& slot = items[next];
    next = (next + 1) % N;
    if (count != N) ++count;
    return slot;
  }
  const T& Back(std::size_t offset = 0) const {
    return items[(next + N - 1 - offset) % N];
  }
  template <class Predicate>
  const T* Find(Predicate matches) const {
    for (std::size_t i = 0; i < count; ++i)
      if (matches(Back(i))) return &Back(i);
    return nullptr;
  }
};

struct Target {
  Message command;
  Message source;
};

// Store exact codec bytes, including signed zero, not struct padding. Only the
// matching phase needs a byte comparison; storage is reused on ring rotation.
struct Packets {
  struct Entry {
    Role role;
    std::size_t offset, size;
  };
  StepIdentity identity;
  std::array<Entry, 134> entries;
  std::size_t count = 0;
  std::vector<std::uint8_t> bytes;

  bool Contains(Role role, const ByteBuffer& b) const {
    for (std::size_t i = 0; i < count; ++i) {
      const auto& e = entries[i];
      if (role == e.role && e.size == b.size &&
          !std::memcmp(bytes.data() + e.offset, b.bytes.data(), b.size))
        return true;
    }
    return false;
  }
};
}  // namespace

NativeAction& NativeActions::Append(NativeAction::Kind kind) {
  auto& a = actions_.at(count_++);
  a.kind = kind;
  return a;
}

struct NativeCoordinator::Core {
  explicit Core(const nlohmann::json& b) {
    Identity(b.at("run_id"), run);
    Identity(b.at("runtime_id"), hello.runtime_id);
    Identity(b.at("config_digest"), hello.config_digest);
    Identity(b.at("application_digest"), hello.application_digest);
    Identity(b.at("engine_digest"), hello.engine_digest);
    if (run == hello.runtime_id)
      throw std::invalid_argument("bootstrap IDs must be independent");
    auto time = [&](const char* name) {
      const auto& v = b.at(name);
      if (!v.is_number_integer() || v.get<std::int64_t>() <= 0)
        throw std::invalid_argument("invalid bootstrap time bounds");
      return v.get<std::uint64_t>();
    };
    hello.physics_dt_us = time("physics_dt_us");
    hello.control_dt_us = time("control_dt_us");
    if (b.contains("startup_timeout_us")) time("startup_timeout_us");
    if (b.contains("phase_timeout_us")) time("phase_timeout_us");
    if (b.contains("max_duration_us")) max_duration = time("max_duration_us");
    if (max_duration > 3600000000ULL || hello.control_dt_us > max_duration ||
        hello.control_dt_us % hello.physics_dt_us)
      throw std::invalid_argument("invalid bootstrap time bounds");
    substeps = hello.control_dt_us / hello.physics_dt_us;
    inventory.identity = Header(0, 0);
  }

  protocol::Id run;
  Hello hello;
  std::uint64_t max_duration = 3600000000ULL, substeps;
  std::string_view state = "Handshake", release = "Fixed";
  std::string failure;
  std::uint64_t step = 0, generation = 0, last_write = 0;
  bool started = false, runtime = false, app = false, runtime_only = false;
  bool shutdown = false, stop_proven = false, in_flight = false;
  bool no_drive = false, latched = false, write_accepted = false;
  bool permitted = false, pending_release = false, external = false;
  std::optional<Feedback> feedback, pending;
  std::optional<Torque> torque;
  std::optional<Target> target;
  std::optional<ReleaseArm> arm;
  std::deque<ReleaseEvent> events;
  std::uint64_t drops = 0;
  PhaseManifest inventory;
  std::vector<Message> consumed;
  std::vector<FirstCommandProof> first;
  History<Message, 8192> states;
  History<Message, 64> requests;
  History<FirstCommandProof, 64> proofs;
  History<std::vector<Target>, 32> candidates;
  History<Packets, kPhaseCacheCapacity + 1> packets;
  Packets* current = nullptr;
  ByteBuffer wire;

  StepIdentity Header(std::uint64_t index, std::uint32_t phase) const {
    return {run, index, phase, 1 + index * hello.control_dt_us};
  }

  template <class T>
  Frame& Send(NativeActions& out, Role peer, const T& value) const {
    auto& a = out.Append(Action::Send);
    a.peer = peer;
    a.frame.identity = inventory.identity;
    a.frame.physics_dt_us = hello.physics_dt_us;
    a.frame.control_dt_us = hello.control_dt_us;
    a.frame.payload = value;
    return a.frame;
  }

  void CancelArm() {
    if (release == "Armed") {
      arm.reset();
      release = "Fixed";
    }
  }

  void Fail(NativeActions& out, std::string reason) {
    state = "Failed";
    failure = std::move(reason);
    stop_proven = false;
    CancelArm();
    arm.reset();
    out = NativeActions{};
    Abort abort;
    abort.code = 1;
    abort.reason.Assign(
        std::string_view(failure).substr(0, abort.reason.bytes.size()));
    if (runtime) Send(out, kRuntime, abort);
    if (app) Send(out, kApp, abort);
    out.Append(Action::Cancel);
  }

  template <class Fn>
  NativeActions Advance(Fn fn, bool starting = false) {
    NativeActions out;
    write_accepted = false;
    if (state == "Failed" || state == "Closed") return out;
    if (!started && !starting)
      Fail(out, "not started");
    else
      fn(out);
    return out;
  }

  void Enter(std::string_view next, std::uint32_t phase, std::uint64_t index) {
    state = next;
    ++generation;
    current = nullptr;
    packets.count = std::min(packets.count, kPhaseCacheCapacity);
    permitted = false;
    first.clear();
    inventory.identity = Header(index, phase);
    inventory.physics_dt_us = hello.physics_dt_us;
    inventory.control_dt_us = hello.control_dt_us;
    inventory.sender = phase == 2 ? kApp : kRuntime;
    inventory.consumer = phase == 2 ? kRuntime : kApp;
    inventory.required =
        phase == 2 ? Disposition::Ingress : Disposition::BusinessConsumed;
    inventory.count = 0;
    inventory.closed = false;
  }

  void Tick(NativeActions& out) {
    Enter("RuntimeTick", 1, step);
    torque.reset();
    no_drive = false;
    Send(out, kRuntime, *feedback);
    Send(out, kRuntime, TickPermit{kRuntime, 1});
  }

  void RevokeExternal() {
    if (external) {
      external = false;
      target.reset();
    }
  }

  void StopTick(NativeActions& out, bool freeze = false) {
    if (!feedback || !runtime)
      return Fail(out,
                  "shutdown stopped-unproven: runtime/feedback unavailable");
    RevokeExternal();
    CancelArm();
    Enter("StopTick", 4, freeze ? step - 1 : step);
    torque.reset();
    no_drive = false;
    if (!runtime_only) Send(out, kApp, ShutdownPermit{kApp});
    Send(out, kRuntime, ShutdownPermit{kRuntime});
    Send(out, kRuntime, *feedback);
  }

  void Record(std::string_view status) {
    release = status;
    if (events.size() == 64) {
      ++drops;
      events.pop_front();
    }
    events.push_back({status, step, *arm});
  }

  const char* SetArm(const ReleaseArm& proof) {
    if (release == "Released") return nullptr;
    if (release == "Releasing") return "release already in flight";
    arm = proof;
    Record("Armed");
    return nullptr;
  }

  void Complete(NativeActions& out) {
    const bool freeze = shutdown && state != "PhysicsAdvance";
    auto& applied = Send(out, kRuntime,
                         AppliedToStep{torque->write_id, step * substeps,
                                       (step + 1) * substeps});
    applied.identity = Header(step, 3);
    in_flight = false;
    ++step;
    if (pending_release) {
      if (release != "Releasing" && release != "Armed")
        return Fail(out, "unsolicited release");
      Record("Released");
      arm.reset();
    } else if (release == "Releasing") {
      return Fail(out, "missing worker release completion");
    }
    // A frozen stop repeats the exact feedback the runtime already holds.
    if (freeze) StopTick(out, true);
    feedback = *pending;
    pending.reset();
    pending_release = false;
    if (!freeze) {
      if (shutdown)
        StopTick(out);
      else
        Tick(out);
    }
  }

  void OnFeedback(NativeActions& out, const Feedback& f, bool released) {
    const bool initial = state == "Handshake";
    if (initial && feedback) return Fail(out, "duplicate initial feedback");
    if (!initial && !in_flight) return Fail(out, "unsolicited feedback");
    if (pending) return Fail(out, "duplicate engine feedback");
    if (f.physics_step != (initial ? 0 : (step + 1) * substeps))
      return Fail(out, "unexpected completed physics step");
    if (!f.valid || !f.imu_valid) return Fail(out, "invalid engine feedback");
    if (!f.q.count || f.q.count > kMaxJoints || f.q.count != f.dq.count ||
        f.q.count != f.tau.count)
      return Fail(out, "feedback joints");
    auto finite = [](const auto& v, auto n) {
      return std::all_of(v.begin(), v.begin() + n,
                         [](double x) { return std::isfinite(x); });
    };
    if (!std::isfinite(f.engine_time_s) || !finite(f.q.values, f.q.count) ||
        !finite(f.dq.values, f.q.count) || !finite(f.tau.values, f.q.count) ||
        !finite(f.imu_quaternion, 4) || !finite(f.imu_angular_velocity, 3) ||
        !finite(f.imu_specific_force, 3) || !finite(f.base_position, 3) ||
        !finite(f.base_velocity, 6))
      return Fail(out, "nonfinite feedback");
    double norm = 0;
    for (auto x : f.imu_quaternion) norm += x * x;
    if (std::abs(norm - 1) > 1e-6) return Fail(out, "invalid IMU quaternion");
    if (initial) {
      if (f.engine_time_s != 0) return Fail(out, "initial engine time");
      feedback = f;
      if (runtime && app) Tick(out);
      return;
    }
    if (f.engine_time_s <= feedback->engine_time_s)
      return Fail(out, "engine time did not advance");
    const auto dt = hello.physics_dt_us / 1e6;
    const auto upper = feedback->engine_time_s + substeps * dt;
    int exp;
    std::frexp(upper, &exp);
    const auto ulp = std::ldexp(1., std::max(-149, exp - 24));
    if (std::abs(f.engine_time_s - upper) >
        (substeps + 2) * ulp + substeps * dt * 0x1p-23)
      return Fail(out, "engine time inconsistent with physics handoff");
    pending = f;
    pending_release = released;
    if (state == "PhysicsAdvance" || shutdown) Complete(out);
  }

  Message Absent(Kind kind) const {
    Message m;
    m.kind = kind;
    m.runtime_id = hello.runtime_id;
    return m;
  }

  const Message* Source(const Message& cmd) const {
    auto matches = [&](const Message& s) {
      return s.sequence == cmd.source_state_seq;
    };
    if (auto* s = states.Find(matches)) return s;
    return target && matches(target->source) ? &target->source : nullptr;
  }

  bool Requested(const Message& m) const {
    return requests.Find([&](const Message& r) { return SameIdentity(m, r); });
  }

  bool Consumed(const Message& m) const {
    return std::any_of(consumed.begin(), consumed.end(),
                       [&](const Message& v) { return SameIdentity(v, m); });
  }

  const char* CommitIngress() {
    auto& targets = candidates.Push();
    targets.clear();
    std::size_t tracking = 0;
    bool stop = false;
    const auto begin = inventory.messages.begin(),
               end = begin + inventory.count;
    for (auto it = begin; it != end; ++it) {
      const auto& m = *it;
      if (m.kind == Kind::Command) {
        const auto* source = Source(m);
        targets.push_back({m, source ? *source : Message{}});
      } else if (m.kind == Kind::Request) {
        if (m.operation == kTracking) ++tracking;
        if (m.operation == 1 || m.operation == 2 || m.operation == 4)
          stop = true;
      }
    }
    if (tracking != first.size())
      return "RequestTracking requires exact first-command proof";
    for (const auto& proof : first) {
      if (proof.request.operation != kTracking ||
          std::none_of(begin, end, [&](const Message& m) {
            return SameIdentity(m, proof.request);
          }))
        return "first-command proof is not in sealed RequestTracking inventory";
      if (!Authorizes(proof.request, proof.command))
        return "nested first-command context mismatch";
      auto* source = Source(proof.command);
      if (!source)
        return "nested first-command source state was never observed";
      targets.push_back({proof.command, *source});
    }
    for (auto it = begin; it != end; ++it)
      if (it->kind == Kind::Request) requests.Push() = *it;
    for (const auto& proof : first) proofs.Push() = proof;
    if (tracking || stop) RevokeExternal();
    if (stop) CancelArm();
    return nullptr;
  }

  // Only the actual runtime torque, not the selection hint nested in an
  // EnterExternal request, identifies the command to release on.
  const char* BindTracking(const Message& cmd, const Message& s) {
    if (external && !Context(target->command, cmd)) RevokeExternal();
    const Message* request = nullptr;
    const Message* result = nullptr;
    for (std::size_t i = 0; !external && !request && i < requests.count; ++i) {
      const auto& r = requests.Back(i);
      if (r.operation != kExternal || !Authorizes(r, cmd)) continue;
      auto match = [&](const Message& v) {
        if (!Applied(v, r, cmd, s)) return true;
        if (result) return false;
        result = &v;
        request = &r;
        return true;
      };
      if (!std::all_of(inventory.messages.begin(),
                       inventory.messages.begin() + inventory.count, match) ||
          !std::all_of(consumed.begin(), consumed.end(), match))
        return "ambiguous Applied EnterExternal context";
    }
    if (external || request) {
      if (!cmd.sequence || !cmd.source_state_seq ||
          cmd.content_digest == Digest{})
        return "external command lacks exact identity metadata";
      auto* source = Source(cmd);
      if (!source && cmd.source_state_seq == s.sequence) source = &s;
      if (!source) return "external command source state is not a known fact";
      target = Target{cmd, *source};
      external = true;
      if (request) return SetArm({*request, cmd, *result, s});
      return nullptr;
    }
    if (target && SameIdentity(target->command, cmd)) return nullptr;
    // The earliest matching ingress is authoritative, even if its source was
    // unknown when it was ingressed. A later replay cannot repair that fact.
    for (auto i = candidates.count; i > 0; --i) {
      for (const auto& item : candidates.Back(i - 1)) {
        if (!SameIdentity(item.command, cmd)) continue;
        if (!item.source.sequence)
          return "tick target has no completed ingress/source-state provenance";
        target = item;
        return nullptr;
      }
    }
    return "tick target has no completed ingress/source-state provenance";
  }

  const char* ValidateTick() {
    const Message* s = nullptr;
    for (std::size_t i = 0; i < inventory.count; ++i) {
      const auto& m = inventory.messages[i];
      if (m.kind != Kind::State) continue;
      if (s) return "tick state does not match torque";
      s = &m;
    }
    if (!torque || !s || s->sequence != torque->state_seq ||
        s->stamp_us != inventory.identity.logical_us)
      return "tick state does not match torque";
    if (!s->sequence || (states.count && s->sequence <= states.Back().sequence))
      return "tick state sequence did not advance";
    if (no_drive) {
      if (s->execution_state != 5 || s->output_action != 3 || torque->tau.count)
        return "no-drive tick is not a latched Bench no-output";
    } else if (s->output_action == 3) {
      return "NoDriveOutput without an explicit no-drive frame";
    }
    const auto& cmd = torque->command;
    if (s->output_action != 2) {
      if (!SameIdentity(cmd, Absent(Kind::Command)))
        return "non-Tracking output must name exact no-active-command metadata";
      target.reset();
      external = false;
      candidates.count = 0;
    } else {
      if (s->execution_state != 3 || cmd.kind != Kind::Command)
        return "Tracking output requires an actual Command target";
      if (const char* error = BindTracking(cmd, *s)) return error;
      if (!Context(*s, cmd) || s->source_state_seq != cmd.sequence)
        return "tick state and actual current_target metadata disagree";
    }
    states.Push() = *s;
    return nullptr;
  }

  void Issue(NativeActions& out) {
    if ((step + 1) * hello.control_dt_us > max_duration)
      return Fail(out, "logical duration or overflow");
    if (in_flight) return Fail(out, "physics already in flight");
    if (release == "Armed" && !Context(arm->first_command, torque->command))
      CancelArm();
    auto& action = out.Append(Action::Step);
    action.substeps = substeps;
    action.no_drive = no_drive;
    action.torque = torque->tau;
    action.release = !no_drive && release == "Armed";
    if (action.release) release = "Releasing";
    in_flight = true;
  }

  void Overlap(NativeActions& out) {
    if (!torque || in_flight) return;
    if (auto error = ValidateTick()) return Fail(out, error);
    Issue(out);
  }

  void Join(NativeActions& out) {
    if (!in_flight) {
      Issue(out);
      if (!in_flight) return;
    }
    if (pending)
      Complete(out);
    else
      Enter("PhysicsAdvance", 3, step);
  }

  void Arm(NativeActions& out, const ReleaseArm& v) {
    const auto& r = v.tracking_request;
    const auto& cmd = v.first_command;
    const auto& s = v.tracking_state;
    if (!proofs.Find([&](const FirstCommandProof& p) {
          return SameIdentity(p.request, r) && SameIdentity(p.command, cmd);
        }) ||
        !Requested(r) || r.operation != kTracking ||
        !Consumed(v.applied_result) || !Consumed(s) ||
        !SameIdentity(s, states.Back()) ||
        !SameIdentity(torque->command, cmd) ||
        torque->state_seq != s.sequence || s.execution_state != 3 ||
        s.output_action != 2 || !Context(s, cmd) ||
        !Applied(v.applied_result, r, cmd, s))
      return Fail(out,
                  "ReleaseArm lacks exact consumed first-command confirmation");
    if (auto error = SetArm(v)) Fail(out, error);
  }

  void Leave(NativeActions& out, const LeaveReady& proof) {
    const auto& r = proof.stop_request;
    const auto& result = proof.stop_result;
    const auto& s = proof.stopped_state;
    const bool absent = SameIdentity(r, Absent(Kind::Request)) &&
                        SameIdentity(result, Absent(Kind::Result));
    const bool fault = absent && s.execution_state == 4 && s.output_action <= 1;
    const bool bench =
        absent && s.execution_state == 5 && s.output_action == 3 && no_drive;
    const bool damping =
        s.execution_state == 2 && s.output_action == 1 && Requested(r) &&
        r.operation == 1 && Consumed(result) && result.kind == Kind::Result &&
        !result.status && result.request_id == r.request_id &&
        result.runtime_id == r.runtime_id &&
        result.supervisor_id == r.supervisor_id &&
        result.session_id == r.session_id && result.execution_state == 2 &&
        result.output_action == 1;
    if (!Consumed(s) || !SameIdentity(s, states.Back()) ||
        s.producer_id != protocol::kNoId || torque->state_seq != s.sequence ||
        !(fault || bench || damping))
      return Fail(
          out, "LeaveReady lacks actual stopped or no-drive consumption proof");
    RevokeExternal();
    CancelArm();
    runtime_only = true;
    Send(out, kApp,
         LeaveCommitted{proof, true, s.session_id == protocol::kNoId, true});
    Send(out, kRuntime, RuntimeOnlyPermit{kRuntime});
    Join(out);
  }

  void OnTorque(NativeActions& out, Role peer, const Torque& t) {
    if ((state != "RuntimeTick" && state != "StopTick") || peer != kRuntime ||
        torque)
      return Fail(out, "unexpected torque");
    const bool passive = !t.accepted && !t.write_id && !t.tau.count;
    if (!passive && inventory.closed) {
      for (std::size_t i = 0; i < inventory.count; ++i) {
        const auto& m = inventory.messages[i];
        if (m.kind == Kind::State && m.execution_state == 5)
          return Fail(out, "powered torque with sealed Bench state");
      }
    }
    if (passive) {
      if (!t.state_seq || t.command.runtime_id != hello.runtime_id)
        return Fail(out, "invalid no-drive frame");
      latched = true;
    } else {
      if (latched || !t.accepted || t.tau.count != feedback->q.count ||
          t.write_id <= last_write || t.command.runtime_id != hello.runtime_id)
        return Fail(out, "torque identity, shape or no-drive latch");
      last_write = t.write_id;
      write_accepted = true;
    }
    torque = t;
    no_drive = passive;
    if (state == "RuntimeTick" && inventory.closed) Overlap(out);
  }

  void OnSeal(NativeActions& out, Role peer, const Frame& f) {
    if (peer != inventory.sender || inventory.closed || !inventory.Close(f))
      return Fail(out, "seal mismatch");
    const auto phase = inventory.identity.phase;
    if (phase == 2) state = "IngressWait";
    if (phase != 4 && !runtime_only) {
      Send(out, inventory.consumer, inventory.seal);
      if (phase == 1) Overlap(out);
      return;
    }
    if (auto error = ValidateTick()) return Fail(out, error);
    const auto& s = states.Back();
    if (phase == 4) {
      const auto& tau = torque->tau;
      if (!no_drive &&
          (s.execution_state != 1 || s.output_action != 0 ||
           std::any_of(tau.values.begin(), tau.values.begin() + tau.count,
                       [](double x) { return x != 0; })))
        return Fail(out,
                    "shutdown stopped-unproven: fresh ZeroTorque required");
      state = "StopEngine";
      auto& a = out.Append(Action::Stop);
      a.no_drive = no_drive;
      a.torque = tau;
    } else {
      if (s.execution_state == 3)
        return Fail(out, "RuntimeOnly forbids Tracking");
      Join(out);
    }
  }

  void Inventory(NativeActions& out, Role peer, const Frame& f) {
    if (state != "RuntimeTick" && state != "ApplicationPhase" &&
        state != "IngressWait" && state != "StopTick")
      return Fail(out, "inventory outside phase");
    const auto sender = inventory.sender, consumer = inventory.consumer;
    const auto phase = inventory.identity.phase;
    if (const auto* v = std::get_if<Manifest>(&f.payload)) {
      if (peer != sender || v->sender != sender || inventory.closed)
        return Fail(out, "manifest role or sealed");
      const auto k = v->message.kind;
      if (v->message.runtime_id != hello.runtime_id ||
          (sender == kRuntime ? k != Kind::State && k != Kind::Result
                              : k != Kind::Request && k != Kind::Heartbeat &&
                                    k != Kind::Command))
        return Fail(out, "manifest identity or kind");
      if (inventory.count == kMaxPhaseManifestEntries)
        return Fail(out, "manifest capacity");
      if (!inventory.Add(f)) return Fail(out, "conflicting manifest");
      if (!runtime_only && phase != 4) Send(out, consumer, *v);
      return;
    }
    if (std::holds_alternative<PhaseSeal>(f.payload))
      return OnSeal(out, peer, f);
    const auto* ready = std::get_if<InventoryReady>(&f.payload);
    const auto* ack = std::get_if<PhaseAck>(&f.payload);
    if (!ready && !ack) return Fail(out, "unsupported control frame");
    if (peer != consumer ||
        (ready ? ready->consumer : ack->consumer) != consumer ||
        !inventory.closed ||
        !SameSeal(ready ? ready->seal : ack->seal, inventory.seal))
      return Fail(out, "consumer seal mismatch");
    if (ready) {
      if (permitted) return Fail(out, "conflicting readiness");
      permitted = true;
      Send(out, sender, PublishPermit{inventory.seal});
      if (phase == 1) {
        state = "ApplicationPhase";
        Send(out, kApp, TickPermit{kApp, 2});
      }
      return;
    }
    if (!permitted || ack->disposition != inventory.required)
      return Fail(out, "completion before install or wrong disposition");
    if (phase == 1) {
      if (!torque) return Fail(out, "missing tick torque");
      Overlap(out);
      if (!in_flight) return;
      consumed.assign(inventory.messages.begin(),
                      inventory.messages.begin() + inventory.count);
      Enter("ApplicationPhase", 2, step);
    } else {
      if (auto error = CommitIngress()) return Fail(out, error);
      Join(out);
    }
  }

  void Receive(NativeActions& out, Role peer, const Frame& f, bool executing) {
    if (peer != kRuntime && peer != kApp) return Fail(out, "event or role");
    if (!Encode(f, &wire)) return Fail(out, "frame wire");
    const auto& id = f.identity;
    if (id.run_id != run || f.physics_dt_us != hello.physics_dt_us ||
        f.control_dt_us != hello.control_dt_us)
      return Fail(out, "run or dt");
    if (packets.Find([&](const Packets& p) {
          return SamePhase(p.identity, id) && p.Contains(peer, wire);
        }))
      return;
    if (const auto* cancel = std::get_if<ReleaseCancel>(&f.payload)) {
      if (peer != kApp || cancel->role != kApp || id.phase != 2 ||
          id.control_step > step)
        return Fail(out, "invalid release cancellation");
      if (id.control_step == step) {
        CancelArm();
        if (release == "Releasing" && !executing) {
          release = "Fixed";
          arm.reset();
        }
      }
      return;
    }
    if (shutdown && id.control_step <= step && id.phase < 4) return;
    if (runtime_only && peer == kApp)
      return Fail(out, "application membership revoked");
    if (!SamePhase(inventory.identity, id)) return Fail(out, "wrong phase");
    if (!current) {
      current = &packets.Push();
      current->identity = id;
      current->bytes.clear();
      current->count = 0;
    }
    if (current->count >= (id.phase == 2 ? 134U : 70U))
      return Fail(out, "phase frame capacity");
    current->entries[current->count++] = {peer, current->bytes.size(),
                                          wire.size};
    current->bytes.insert(current->bytes.end(), wire.bytes.begin(),
                          wire.bytes.begin() + wire.size);
    bool& connected = peer == kApp ? app : runtime;
    if (const auto* h = std::get_if<Hello>(&f.payload)) {
      if (state != "Handshake" || connected || h->role != peer ||
          !MatchesHello(*h, hello))
        return Fail(out, "hello identity");
      connected = true;
      Send(out, peer, hello);
      if (runtime && app && feedback) Tick(out);
      return;
    }
    if (!connected) return Fail(out, "peer not ready");
    if (std::holds_alternative<Abort>(f.payload))
      return Fail(out, "peer aborted");
    if (const auto* t = std::get_if<Torque>(&f.payload))
      return OnTorque(out, peer, *t);
    if (std::holds_alternative<ReleaseArm>(f.payload) ||
        std::holds_alternative<LeaveReady>(f.payload)) {
      if (peer != kApp || id.phase != 2 || state != "ApplicationPhase")
        return Fail(out, "lifecycle proof outside consumed application phase");
      if (auto* a = std::get_if<ReleaseArm>(&f.payload)) return Arm(out, *a);
      return Leave(out, std::get<LeaveReady>(f.payload));
    }
    if (auto* p = std::get_if<FirstCommandProof>(&f.payload)) {
      if (peer != kApp || id.phase != 2 || state != "ApplicationPhase" ||
          inventory.closed)
        return Fail(out, "first-command proof outside application inventory");
      if (first.size() == 64 ||
          std::any_of(first.begin(), first.end(), [&](const auto& old) {
            return SameIdentity(p->request, old.request);
          }))
        return Fail(out, "conflicting or excess first-command proof");
      first.push_back(*p);
      return;
    }
    Inventory(out, peer, f);
  }
};

NativeCoordinator::NativeCoordinator(const nlohmann::json& b)
    : core_(std::make_unique<Core>(b)) {}
NativeCoordinator::~NativeCoordinator() = default;

NativeActions NativeCoordinator::Started() {
  return core_->Advance(
      [&](NativeActions& out) {
        if (core_->started) return core_->Fail(out, "duplicate start");
        core_->started = true;
        ++core_->generation;
      },
      true);
}
NativeActions NativeCoordinator::Receive(Role role, const Frame& f,
                                         bool executing) {
  return core_->Advance(
      [&](NativeActions& out) { core_->Receive(out, role, f, executing); });
}
NativeActions NativeCoordinator::OnFeedback(const Feedback& f, bool released) {
  return core_->Advance(
      [&](NativeActions& out) { core_->OnFeedback(out, f, released); });
}
NativeActions NativeCoordinator::Stopped() {
  auto& c = *core_;
  return c.Advance([&](NativeActions& out) {
    if (c.state != "StopEngine")
      return c.Fail(out, "unsolicited engine stop completion");
    c.stop_proven = true;
    c.state = "Closed";
    const ShutdownCommitted proof{c.torque->write_id, c.torque->state_seq};
    c.Send(out, kRuntime, proof);
    if (!c.runtime_only) c.Send(out, kApp, proof);
  });
}
NativeActions NativeCoordinator::Shutdown() {
  auto& c = *core_;
  return c.Advance([&](NativeActions& out) {
    if (c.shutdown) return;
    c.shutdown = true;
    c.CancelArm();
    if (!c.in_flight)
      c.StopTick(out);
    else if (c.pending)
      c.Complete(out);
  });
}
NativeActions NativeCoordinator::Cancelled() {
  auto& c = *core_;
  return c.Advance([&](NativeActions& out) {
    if (!c.shutdown || !c.in_flight || c.pending)
      return c.Fail(out, "unsolicited cancellation");
    if (c.release == "Releasing") {
      c.release = "Fixed";
      c.arm.reset();
    }
    c.in_flight = false;
    c.StopTick(out);
  });
}
NativeActions NativeCoordinator::Disconnect(Role peer, std::string reason) {
  auto& c = *core_;
  return c.Advance([&](NativeActions& out) {
    if (peer == kRuntime) c.runtime = false;
    if (peer == kApp) c.app = false;
    if (peer == kApp && c.runtime_only) return;
    if (reason.empty()) reason = "required peer disconnected";
    c.Fail(out, "stopped-unproven: " + reason);
  });
}
NativeActions NativeCoordinator::Timeout() {
  return Fail("host phase deadline");
}
NativeActions NativeCoordinator::Fail(std::string reason) {
  // Proof delivery can still fail after the worker closes the engine.
  NativeActions out;
  if (core_->state != "Failed") core_->Fail(out, std::move(reason));
  return out;
}
std::string_view NativeCoordinator::state() const { return core_->state; }
std::uint64_t NativeCoordinator::step() const { return core_->step; }
std::uint32_t NativeCoordinator::phase() const {
  return core_->inventory.identity.phase;
}
std::uint64_t NativeCoordinator::deadline_generation() const {
  return core_->generation;
}
const std::string& NativeCoordinator::reason() const { return core_->failure; }
bool NativeCoordinator::stop_proven() const { return core_->stop_proven; }
bool NativeCoordinator::runtime_only() const { return core_->runtime_only; }
bool NativeCoordinator::shutdown_pending() const { return core_->shutdown; }
bool NativeCoordinator::physics_in_flight() const { return core_->in_flight; }
bool NativeCoordinator::write_accepted() const { return core_->write_accepted; }
std::string_view NativeCoordinator::release_state() const {
  return core_->release;
}
const std::deque<ReleaseEvent>& NativeCoordinator::release_events() const {
  return core_->events;
}
std::uint64_t NativeCoordinator::release_event_drops() const {
  return core_->drops;
}
}  // namespace irmv::simulation
