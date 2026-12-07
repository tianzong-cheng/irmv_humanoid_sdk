#include "irmv/simulation/runtime_driver.hpp"
namespace irmv::simulation {
RuntimeDriver::RuntimeDriver(EndpointConfig c, SimulationClock& clock,
                             SimulationExchange& x, transport::DdsTransport& t)
    : session_(std::move(c), clock, &t), exchange_(x), transport_(t) {
  session_.OnPublish([this] {
    transport_.Publish(buffered_);
    return true;
  });
}
bool RuntimeDriver::TakePermit(StepPermit* p) noexcept {
  if (!session_.Poll() || outstanding_) return false;
  if (!session_.TakeTick(&permit_)) return false;
  FeedbackFrame feedback;
  if (!session_.TakeFeedback(&feedback) ||
      !SamePhase(feedback.identity, permit_.identity) ||
      !exchange_.InstallFeedback(feedback))
    return false;
  outstanding_ = true;
  *p = permit_;
  return true;
}
bool RuntimeDriver::CompleteTick(const TickCompletion& c) noexcept {
  if (!outstanding_) return false;
  TorqueFrame torque;
  const bool have_torque = exchange_.TryTakeTorque(&torque);
  if (c.result.no_drive) {
    // The latched runtime attempted no write. This is a distinct phase fact,
    // never an accepted zero-torque write and never the previous torque: no
    // write id, no acceptance and no tau are carried.
    if (have_torque) return false;
    torque = TorqueFrame{};
    torque.identity = permit_.identity;
    torque.torque.state_seq = c.result.state.state_seq;
    torque.torque.command = InactiveCommand(c.result.state.runtime_id);
  } else {
    if (!have_torque) return false;
    torque.torque.state_seq = c.result.state.state_seq;
    torque.torque.command = InactiveCommand(c.result.state.runtime_id);
    if (c.active_target && !Identify(*c.active_target, &torque.torque.command))
      return false;
  }
  auto f = session_.Make(permit_.identity);
  f.payload = torque.torque;
  if (!session_.Queue(f)) return false;
  if (c.result.no_drive) session_.NoteNoDriveWrite();
  if (permit_.stop_control) {
    stop_write_ = torque.torque.write_id;
    stop_state_ = torque.torque.state_seq;
  }
  // Torque is complete; put it on the endpoint now, before the manifest build
  // and hash. FIFO keeps it ahead of the manifests and seal.
  if (!session_.Flush()) return false;
  buffered_ = c.result;
  PhaseManifest p;
  p.identity = permit_.identity;
  p.physics_dt_us = f.physics_dt_us;
  p.control_dt_us = f.control_dt_us;
  p.required = Disposition::BusinessConsumed;
  MessageIdentity id;
  if (!Identify(buffered_.state, &id) || !p.Add(id)) return false;
  for (std::uint32_t i = 0; i < buffered_.result_count; ++i)
    if (!Identify(buffered_.results[i], &id) || !p.Add(id)) return false;
  if (!p.Close() || !session_.Declare(p)) return false;
  outstanding_ = false;
  return true;
}
bool RuntimeDriver::FinishStop() noexcept {
  return session_.Poll() && session_.StopCommitted(stop_write_, stop_state_);
}
}  // namespace irmv::simulation
