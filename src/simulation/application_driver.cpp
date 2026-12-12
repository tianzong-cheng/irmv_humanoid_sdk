#include "irmv/simulation/application_driver.hpp"
namespace irmv::simulation {
namespace {

bool NeedsFirstCommandProof(protocol::Operation operation) {
  // EnterExternal carries a wire-required selection hint only. The runtime
  // adopts its own raw target, so only local RequestTracking has an application
  // first-command proof to declare.
  return operation == protocol::Operation::Tracking;
}

}  // namespace

ApplicationDriver::ApplicationDriver(EndpointConfig c, SimulationClock& clock,
                                     transport::ClientTransport& t)
    : session_(std::move(c), clock, &t), transport_(t) {
  session_.OnPublish([this] { return Publish(); });
}
bool ApplicationDriver::Stage(const Sample& s) {
  MessageIdentity id;
  if (!permitted_ ||
      !std::visit([&](const auto& v) { return Identify(v, &id); }, s))
    return false;
  for (std::uint32_t i = 0; i < count_; ++i)
    if (SameIdentity(outputs_.messages[i], id)) return true;
  if (count_ == samples_.size() || !outputs_.Add(id)) {
    failed_ = true;
    return false;
  }
  samples_[count_++] = s;
  return true;
}
bool ApplicationDriver::PublishRequest(const protocol::ExecutionRequest& v) {
  if (!Stage(v)) return false;
  for (std::size_t i = 0; i < std::min(request_count_, requests_.size()); ++i)
    if (requests_[i].request_id == v.request_id) return true;
  requests_[request_count_++ % requests_.size()] = v;
  return true;
}
bool ApplicationDriver::PublishCommand(const protocol::JointCommand& v) {
  return Stage(v);
}
bool ApplicationDriver::PublishHeartbeat(
    const protocol::SupervisorHeartbeat& v) {
  return Stage(v);
}
bool ApplicationDriver::Publish() {
  for (std::uint32_t i = 0; i < count_; ++i) {
    bool ok = std::visit(
        [&](const auto& v) {
          using T = std::decay_t<decltype(v)>;
          if constexpr (std::is_same_v<T, protocol::ExecutionRequest>)
            return transport_.PublishRequest(v);
          else if constexpr (std::is_same_v<T, protocol::JointCommand>)
            return transport_.PublishCommand(v);
          else
            return transport_.PublishHeartbeat(v);
        },
        samples_[i]);
    if (!ok) return false;
  }
  return true;
}
bool ApplicationDriver::TakePermit(StepPermit* p) noexcept {
  if (!session_.Poll() || permitted_) return false;
  StepPermit tick;
  if (session_.TakeTick(&tick)) {
    permit_ = tick;
    events_ = transport::ClientEvents{};
    received_ = 0;
  }
  if (permit_.identity.phase != 1) return false;
  const auto& e = transport_.TakeEvents();
  for (std::size_t i = 0; i < e.result_count; ++i) {
    if (events_.result_count == events_.results.size()) {
      failed_ = true;
      return false;
    }
    events_.results[events_.result_count++] = e.results[i];
    ++received_;
  }
  if (e.has_state) {
    if (events_.has_state) {
      failed_ = true;
      return false;
    }
    events_.has_state = true;
    events_.state = e.state;
    events_.state_rx_us = e.state_rx_us;
    ++received_;
  }
  if (received_ != permit_.required.count) return false;
  outputs_ = PhaseManifest{};
  outputs_.identity = permit_.identity;
  outputs_.identity.phase = 2;
  outputs_.physics_dt_us = permit_.required.physics_dt_us;
  outputs_.control_dt_us = permit_.required.control_dt_us;
  outputs_.sender = Role::Application;
  outputs_.consumer = Role::Runtime;
  outputs_.required = Disposition::Ingress;
  count_ = 0;
  permitted_ = true;
  *p = permit_;
  return true;
}
bool ApplicationDriver::CancelRelease() noexcept {
  arm_pending_ = false;
  if (!armed_request_ || cancelled_request_ == armed_request_) return true;
  auto f = session_.Make(outputs_.identity);
  f.payload = ReleaseCancel{Role::Application};
  if (!session_.Queue(f)) return false;
  cancelled_request_ = armed_request_;
  return session_.Poll();
}
bool ApplicationDriver::PrepareLifecycle(bool locomotion,
                                         protocol::Sequence first_seq,
                                         bool exiting) noexcept {
  if (!events_.has_state) return !exiting;
  if (!locomotion) arm_pending_ = false;
  const auto& state = events_.state;
  const bool bench_no_drive =
      state.execution_state == protocol::ExecutionState::Bench &&
      state.output_action == protocol::OutputAction::NoDriveOutput;
  if (exiting && (state.execution_state == protocol::ExecutionState::Fault ||
                  bench_no_drive)) {
    // Fault and Bench are passive leaves: no Damping request was applied and
    // no physical stop is claimed. The absent request/result identities and the
    // fresh Bench/NoDriveOutput state are the whole proof.
    leave_ = LeaveReady{};
    leave_.stop_request.kind = MessageKind::Request;
    leave_.stop_request.runtime_id = state.runtime_id;
    leave_.stop_result.kind = MessageKind::Result;
    leave_.stop_result.runtime_id = state.runtime_id;
    if (!Identify(state, &leave_.stopped_state)) return false;
    leave_pending_ = true;
    return true;
  }
  for (std::size_t r = 0; r < events_.result_count; ++r) {
    const auto& result = events_.results[r].value;
    for (std::size_t i = 0; i < std::min(request_count_, requests_.size());
         ++i) {
      const auto& request = requests_[i];
      if (request.request_id != result.request_id ||
          request.session_id != result.session_id ||
          request.runtime_id != result.runtime_id ||
          request.supervisor_id != result.supervisor_id)
        continue;
      if (locomotion && request.request_id != armed_request_ &&
          request.operation == protocol::Operation::Tracking &&
          request.first_command.command_seq == first_seq &&
          result.status == protocol::ResultStatus::Applied &&
          result.epoch == request.proposed_epoch &&
          state.epoch == result.epoch &&
          state.execution_state == protocol::ExecutionState::Tracking) {
        if (!Identify(request, &arm_.tracking_request) ||
            !Identify(request.first_command, &arm_.first_command) ||
            !Identify(result, &arm_.applied_result) ||
            !Identify(state, &arm_.tracking_state))
          return false;
        arm_pending_ = true;
      }
      if (exiting && request.operation == protocol::Operation::Damping &&
          (state.execution_state == protocol::ExecutionState::Fault ||
           (result.status == protocol::ResultStatus::Applied &&
            state.execution_state == protocol::ExecutionState::Damping))) {
        if (!Identify(request, &leave_.stop_request) ||
            !Identify(result, &leave_.stop_result) ||
            !Identify(state, &leave_.stopped_state))
          return false;
        leave_pending_ = true;
      }
    }
  }
  return !exiting || leave_pending_;
}
bool ApplicationDriver::CompletePhase(const PhaseManifest& p) noexcept {
  if (!permitted_ || !SamePhase(p.identity, outputs_.identity) ||
      p.count != count_)
    return false;
  session_.BusinessComplete();
  // ACK must be queued on this same endpoint before phase-2 inventory.
  if (!session_.Poll() || session_.ShutdownAuthorized() ||
      !session_.AckQueued())
    return false;
  // Processed reports may still await the worker receipt: caller retries under
  // its host deadline. Poll emits ACK only once the transport can prove all
  // actual consumption. The caller reports every dequeued identity before
  // reaching this operation.
  if (leave_pending_) {
    if (!session_.Leave(leave_)) return false;
    permitted_ = false;
    return true;
  }
  if (arm_pending_) {
    auto f = session_.Make(outputs_.identity);
    f.payload = arm_;
    if (!session_.Queue(f)) return false;
    armed_request_ = arm_.tracking_request.request_id;
    arm_pending_ = false;
  }
  for (std::uint32_t i = 0; i < count_; ++i) {
    if (auto request = std::get_if<protocol::ExecutionRequest>(&samples_[i]);
        request && NeedsFirstCommandProof(request->operation)) {
      FirstCommandProof proof;
      proof.request = outputs_.messages[i];
      if (!Identify(request->first_command, &proof.command)) return false;
      auto f = session_.Make(outputs_.identity);
      f.payload = proof;
      if (!session_.Queue(f)) return false;
    }
  }
  if (!outputs_.Close() || !session_.Declare(outputs_)) return false;
  permitted_ = false;
  permit_.identity.phase = 0;
  return true;
}
}  // namespace irmv::simulation
