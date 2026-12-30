#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <nlohmann/json_fwd.hpp>
#include <string>
#include <string_view>

#include "irmv/simulation/protocol.hpp"

namespace irmv::simulation {

struct NativeAction {
  enum class Kind { Send, Step, Stop, Cancel };
  Kind kind = Kind::Send;
  Role peer = Role::Coordinator;
  Frame frame;
  Joints torque;
  std::uint64_t substeps = 0;
  bool release = false;
  bool no_drive = false;
};

// LeaveCommitted + RuntimeOnlyPermit + AppliedToStep + Feedback + TickPermit.
class NativeActions {
 public:
  const NativeAction* begin() const { return actions_.data(); }
  const NativeAction* end() const { return begin() + count_; }
  std::size_t size() const { return count_; }
  bool empty() const { return count_ == 0; }
  const NativeAction& operator[](std::size_t i) const { return actions_[i]; }
  NativeAction& Append(NativeAction::Kind kind);

 private:
  std::array<NativeAction, 5> actions_;
  std::size_t count_ = 0;
};

struct ReleaseEvent {
  std::string_view state;
  std::uint64_t step;
  ReleaseArm proof;
};

// Clock-free. The runner initializes the worker after Started(), resets its
// host deadline on deadline_generation() changes and calls Timeout() on expiry.
class NativeCoordinator {
 public:
  explicit NativeCoordinator(const nlohmann::json& bootstrap);
  ~NativeCoordinator();
  NativeActions Started();
  NativeActions Receive(Role peer, const Frame&,
                        bool operation_started = false);
  NativeActions OnFeedback(const Feedback&, bool released = false);
  NativeActions Stopped();
  NativeActions Shutdown();
  NativeActions Cancelled();
  NativeActions Disconnect(Role, std::string reason = {});
  NativeActions Timeout();
  NativeActions Fail(std::string reason);

  std::string_view state() const;
  std::uint64_t step() const;
  std::uint32_t phase() const;
  std::uint64_t deadline_generation() const;
  const std::string& reason() const;
  bool stop_proven() const;
  bool runtime_only() const;
  bool shutdown_pending() const;
  bool physics_in_flight() const;
  bool write_accepted() const;
  std::string_view release_state() const;
  const std::deque<ReleaseEvent>& release_events() const;
  std::uint64_t release_event_drops() const;

 private:
  struct Core;
  std::unique_ptr<Core> core_;
};

}  // namespace irmv::simulation
