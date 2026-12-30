#include <algorithm>
#include <array>
#include <climits>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>

#include "irmv/configuration/config.hpp"
#include "native_bridge.hpp"
#include "native_worker.hpp"

namespace irmv::simulation::native {
using Json = nlohmann::json;
using Kind = NativeAction::Kind;
using Path = std::filesystem::path;

// The owner socket carries lifecycle commands and optional presentation data,
// never a tick permit. A saturated display can only lose pose packets.
class Owner {
 public:
  explicit Owner(int fd) : fd_(fd) {
    int bytes = 1024 * 1024;
    if (setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &bytes, sizeof(bytes)))
      IoError("owner socket");
  }
  int fd() const { return fd_; }
  void Send(const Json& message, bool pose = false) const {
    const auto data = message.dump();
    const auto n =
        send(fd_, data.data(), data.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
    if (n < 0 && pose && (errno == EAGAIN || errno == EINTR)) return;
    if (n < 0) IoError("owner send");
    if (static_cast<std::size_t>(n) != data.size())
      throw std::runtime_error("short owner packet");
  }
  std::string Command() const {
    char data[16];
    const auto n = recv(fd_, data, sizeof(data), MSG_DONTWAIT | MSG_TRUNC);
    if (n <= 0 || n > static_cast<ssize_t>(sizeof(data)))
      throw std::runtime_error("owner disconnected or invalid command");
    return {data, static_cast<std::size_t>(n)};
  }

 private:
  int fd_;
};

class Session {
 public:
  Session(const Json& bootstrap, const Path& socket, Owner owner, bool viewer)
      : b_(bootstrap),
        owner_(owner),
        listener_(socket),
        c_(bootstrap),
        record_(socket.parent_path() / "simulation.jsonl", bootstrap),
        worker_(viewer),
        dt_(b_.at("control_dt_us")),
        phase_timeout_(b_.value("phase_timeout_us", 30000000ULL)) {}

  int Run() {
    try {
      deadline_ = HostUs() + b_.value("startup_timeout_us", 120000000ULL);
      auto actions = c_.Started();
      generation_ = c_.deadline_generation();
      Event("event_start", actions);
      if (!Failed()) {
        auto initial =
            worker_.Initialize(b_.at("engine_config"),
                               b_.at("physics_dt_us").get<std::uint64_t>());
        Complete(initial);
      }
      if (!Failed()) {
        listener_.Listen();
        owner_.Send({{"kind", "ready"}});
        while (!Failed() && !(Closed() && PeersClosed())) Poll();
      }
    } catch (const std::exception& error) {
      if (!Failed()) Abort(error.what());
    }
    Evidence("runner_final", {});
    if (!record_.Close() && !Failed()) Abort("incomplete native recording");
    Json releases = Json::array();
    for (const auto& event : c_.release_events()) {
      Frame f;
      f.payload = event.proof;
      releases.push_back({event.state, event.step, FramePayloadJson(f)});
    }
    owner_.Send({{"kind", "final"},
                 {"state", c_.state()},
                 {"step", c_.step()},
                 {"stop_proven", c_.stop_proven()},
                 {"failure", c_.reason()},
                 {"physics_in_flight", c_.physics_in_flight()},
                 {"release_state", c_.release_state()},
                 {"release_events", std::move(releases)},
                 {"release_event_drops", c_.release_event_drops()},
                 {"runtime_only", c_.runtime_only()}});
    return Closed() && c_.stop_proven() ? 0 : 1;
  }

 private:
  bool Failed() const { return c_.state() == "Failed"; }
  bool Closed() const { return c_.state() == "Closed"; }
  bool PeersClosed() const {
    for (const auto& p : peers_)
      if (p.fd() >= 0 && !(c_.runtime_only() && p.role == Role::Application))
        return false;
    return true;
  }
  Peer* Find(Role role) {
    for (auto& p : peers_)
      if (p.fd() >= 0 && p.role == role) return &p;
    return nullptr;
  }
  void Abort(const std::string& reason) {
    worker_.Shutdown();
    for (const auto& a : c_.Fail(reason)) {
      if (a.kind != Kind::Send) continue;
      try {
        if (auto* p = Find(a.peer)) p->Send(a.frame, buffer_);
      } catch (const std::system_error&) {
        // A peer that already closed cannot receive its abort.
      }
    }
  }
  void Evidence(std::string_view kind, const NativeFacts& facts,
                std::string_view reason = {}) {
    NativeRow row;
    static_cast<NativeFacts&>(row) = facts;
    row.kind = kind;
    row.reason = reason;
    row.host_observed_us = HostUs();
    row.control_step = c_.step();
    row.phase = c_.phase();
    row.logical_us = 1 + c_.step() * dt_;
    row.coordinator_state = c_.state();
    row.release_state = c_.release_state();
    row.physics_in_flight = c_.physics_in_flight();
    row.stop_proven = c_.stop_proven();
    row.failure = c_.reason();
    record_.Offer(row);
  }
  void Event(std::string_view kind, const NativeActions& actions,
             const NativeFacts& facts = {}, std::string_view reason = {}) {
    // Failure actions include Cancel. Revoke queued physics before any
    // recording or abort sends, even if an abort delivery fails.
    if (Failed()) worker_.Shutdown();
    if (generation_ != c_.deadline_generation() || Closed()) {
      generation_ = c_.deadline_generation();
      deadline_ = HostUs() + phase_timeout_;
    }
    Evidence(kind, facts, reason);
    if (facts.frame && std::holds_alternative<Torque>(facts.frame->payload) &&
        c_.write_accepted())
      Evidence("write_accepted", facts);
    if (c_.runtime_only() && !notified_leave_) {
      owner_.Send({{"kind", "runtime_only"}});
      notified_leave_ = true;
    }
    if (Closed()) owner_.Send({{"kind", "closing"}});
    for (const auto& a : actions) {
      if (a.kind == Kind::Send) {
        NativeFacts sent;
        sent.frame = a.frame;
        if (std::holds_alternative<AppliedToStep>(a.frame.payload))
          Evidence("AppliedToStep", sent);
        else if (std::holds_alternative<ShutdownCommitted>(a.frame.payload))
          Evidence("ShutdownCommitted", sent);
        else if (std::holds_alternative<LeaveCommitted>(a.frame.payload))
          Evidence("LeaveCommitted", sent);
        auto* peer = Find(a.peer);
        if (!peer) throw std::runtime_error("missing bridge peer");
        Deliver(*peer, &a.frame);
      } else if (a.kind == Kind::Step || a.kind == Kind::Stop) {
        worker_.Submit(a);
      }
    }
  }
  void Deliver(Peer& peer, const Frame* frame) {
    try {
      if (frame)
        peer.Send(*frame, buffer_);
      else
        peer.Flush(buffer_);
    } catch (const std::system_error& e) {
      if (!c_.runtime_only() || peer.role != Role::Application ||
          (e.code().value() != EPIPE && e.code().value() != ECONNRESET))
        throw;
      peer.Close();
    }
  }
  void CheckDeadline() const {
    if (HostUs() >= deadline_)
      throw std::runtime_error(Closed() ? "SDK close deadline"
                                        : "host phase deadline");
  }
  void Complete(Completion& result) {
    CheckDeadline();
    auto& facts = result.facts;
    if (result.error) std::rethrow_exception(result.error);
    if (result.stopped) return Event("event_stopped", c_.Stopped(), facts);
    if (result.cancelled)
      return Event("event_cancelled", c_.Cancelled(), facts);
    const auto& feedback = facts.feedback.value();
    auto actions = c_.OnFeedback(feedback, facts.released);
    facts.feedback_validated = !Failed();
    Event("event_feedback", actions, facts);
    if (!result.pose.empty() && !Failed()) {
      owner_.Send({{"kind", "pose"},
                   {"qpos", result.pose},
                   {"physics_step", feedback.physics_step},
                   {"completed_host_us", feedback.host_stamp_us},
                   {"released", c_.release_state() == "Released"}},
                  true);
    }
  }
  void ReleaseFeedback() {
    if (held_ && !Failed() &&
        (c_.shutdown_pending() || c_.state() == "PhysicsAdvance")) {
      Complete(*held_);
      held_.reset();
    }
  }
  void Drain(Peer& peer) {
    for (std::size_t i = 0; i < kFrameQueueCapacity && !Failed(); ++i) {
      Frame frame;
      auto input = peer.Receive(frame, buffer_);
      if (input == Peer::Input::Empty) return;
      CheckDeadline();
      if (input == Peer::Input::Eof) {
        const auto role = peer.role;
        if (peer.pending() && !(role == Role::Application && c_.runtime_only()))
          throw std::runtime_error("peer disconnected before proof delivery");
        peer.Close();
        if (!Closed()) {
          NativeFacts facts;
          facts.peer = static_cast<unsigned>(role);
          Event("event_disconnect", c_.Disconnect(role, "peer disconnected"),
                facts, "peer disconnected");
        }
        return;
      }
      if (Closed()) {
        if (frame.identity.run_id != run_id_ ||
            frame.identity.control_step > c_.step() ||
            frame.identity.phase >= 4)
          throw std::runtime_error("unexpected output after shutdown commit");
        continue;
      }
      if (peer.role == Role::Coordinator) {
        const auto* hello = std::get_if<Hello>(&frame.payload);
        if (!hello || hello->role == Role::Coordinator || Find(hello->role))
          throw std::runtime_error("invalid or duplicate peer hello");
        peer.role = hello->role;
        run_id_ = frame.identity.run_id;
      }
      bool started = false;
      if (std::holds_alternative<ReleaseCancel>(frame.payload) &&
          frame.identity.control_step == c_.step() && c_.physics_in_flight())
        started = held_.has_value() || worker_.CancelRelease();
      NativeFacts facts;
      facts.peer = static_cast<unsigned>(peer.role);
      facts.frame = frame;
      Event("event_frame", c_.Receive(peer.role, frame, started), facts,
            started ? "operation_started" : "");
      ReleaseFeedback();
      if (peer.fd() < 0) return;
    }
  }
  void Poll() {
    std::array<pollfd, 5> fds{{{owner_.fd(), POLLIN, 0},
                               {Closed() ? -1 : listener_.fd(), POLLIN, 0},
                               {worker_.fd(), POLLIN, 0},
                               peers_[0].Watch(),
                               peers_[1].Watch()}};
    const auto now = HostUs();
    const auto ms =
        now >= deadline_
            ? 0
            : std::min<std::uint64_t>(INT_MAX, (deadline_ - now + 999) / 1000);
    if (poll(fds.data(), fds.size(), static_cast<int>(ms)) < 0) {
      if (errno == EINTR) return;
      IoError("bridge poll");
    }
    CheckDeadline();
    if (fds[0].revents) {
      auto cmd = owner_.Command();
      if (!Closed()) {
        if (cmd != "shutdown")
          throw std::runtime_error("forced stop; stopped-unproven");
        if (!c_.shutdown_pending()) {
          worker_.Shutdown();
          Event("event_stop", c_.Shutdown(), {},
                "independent experiment shutdown");
          ReleaseFeedback();
        }
      }
    }
    if (Failed()) return;
    if (fds[1].revents) {
      auto it = std::find_if(peers_.begin(), peers_.end(),
                             [](const Peer& p) { return p.fd() < 0; });
      if (it == peers_.end() || c_.runtime_only())
        throw std::runtime_error("unexpected bridge peer");
      it->Accept(listener_.fd());
    }
    if (fds[2].revents) {
      auto result = worker_.Take();
      if (result.error || result.stopped || result.cancelled ||
          c_.shutdown_pending() || c_.state() == "PhysicsAdvance")
        Complete(result);
      else
        held_ = std::move(result);
    }
    for (std::size_t i = 0; i < peers_.size() && !Failed(); ++i) {
      auto& peer = peers_[i];
      auto events = fds[i + 3].revents;
      if (peer.fd() < 0) continue;
      if (events & POLLOUT) {
        Deliver(peer, nullptr);
        if (peer.fd() < 0) continue;
      }
      if (events & (POLLIN | POLLERR | POLLHUP | POLLNVAL)) Drain(peer);
    }
  }

  const Json& b_;
  Owner owner_;
  Listener listener_;
  NativeCoordinator c_;
  NativeRecord record_;
  NativeWorker worker_;
  std::optional<Completion> held_;
  std::array<Peer, 2> peers_;
  ByteBuffer buffer_;
  protocol::Id run_id_{};
  std::uint64_t dt_, phase_timeout_, deadline_{}, generation_{};
  bool notified_leave_{};
};

int Launch(int argc, char** argv) {
  if ((argc != 7 && argc != 8) || std::string_view(argv[1]) != "--bootstrap" ||
      std::string_view(argv[3]) != "--socket" ||
      std::string_view(argv[5]) != "--status-fd" ||
      (argc == 8 && std::string_view(argv[7]) != "--viewer"))
    throw std::invalid_argument(
        "expected --bootstrap PATH --socket PATH --status-fd FD [--viewer]");
  Owner owner(std::stoi(argv[6]));
  const auto b = Json::parse(std::ifstream(argv[2]));
  if (b.at("engine") != "mujoco_cpu" ||
      b.at("engine_digest") != configuration::kMujocoCpuEngineSha256 ||
      std::string_view(mj_versionString()) != "3.9.0")
    throw std::runtime_error("native CPU engine identity mismatch");
  Session session(b, argv[4], owner, argc == 8);
  return session.Run();
}
}  // namespace irmv::simulation::native

int main(int argc, char** argv) {
  try {
    return irmv::simulation::native::Launch(argc, argv);
  } catch (const std::exception& error) {
    std::cerr << "simulation_cpu: " << error.what() << '\n';
    return 1;
  }
}
