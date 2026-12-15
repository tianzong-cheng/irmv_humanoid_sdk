#include "irmv/runtime/execution_fsm.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <limits>
#include <random>

#include "irmv/configuration/joint_target_limits.hpp"
#include "irmv/protocol/validation.hpp"

namespace irmv::runtime {
namespace {

// Session identifiers come from the system random source. The device is
// created once per process, outside the tick, so a control tick never opens a
// file; a failure of the random source is reported as a session that is still
// non-zero instead of an exception escaping Tick.
std::random_device &SessionEntropy() {
  static std::random_device device;
  return device;
}

protocol::Text64 ExternalLayoutText(
    const configuration::RuntimeConfig &config) {
  protocol::Text64 layout;
  static_cast<void>(layout.Assign(config.layout_id));
  return layout;
}

}  // namespace

ExecutionFsm::ExecutionFsm(const configuration::RuntimeConfig &config,
                           protocol::Id runtime_id)
    : config_(config),
      runtime_id_(runtime_id),
      gate_(config),
      external_catalog_(runtime_id, ExternalLayoutText(config),
                        config.timeouts.command_us) {}

TickResult ExecutionFsm::Tick(protocol::TimeUs now_us,
                              const protocol::FeedbackSnapshot &feedback,
                              const TickInput &input,
                              hardware::Backend &backend,
                              protocol::TimeUs external_now_us) {
  TickResult out;
  fault_tracker_.BeginTick();
  TickScope scope;
  scope.now_us = now_us;
  scope.external_now_us = external_now_us == 0 ? now_us : external_now_us;
  scope.feedback = &feedback;
  scope.unprocessed_heartbeats = &input;
  scope.backend = &backend;
  scope.out = &out;

  // 1. Tick identity; the initial state is entered on the first tick, which is
  //    also the only moment the boot start can be stamped.
  ++tick_;
  stop_applied_this_tick_ = false;
  const protocol::Sequence published_seq = ++state_seq_;
  if (!entered_) {
    entered_ = true;
    EnterState(state_, scope);
  }

  // 2. Feedback safety and the published state sequence. The observation
  //    history is updated before the check: the tick that carries an input's
  //    first sample judges it, so only an input that was never observed can
  //    still be waiting for its first frame.
  const bool real_boot = state_ == protocol::ExecutionState::Boot &&
                         config_.backend == "real";
  const bool passive_boot = real_boot && backend.ReceiveOnly();
  // Once Real has armed, even its first zero-torque tick is fully checked.
  const bool boot_grace =
      state_ == protocol::ExecutionState::Boot && boot_started_ &&
      (!real_boot || passive_boot) &&
      now_us - boot_start_us_ <= config_.boot.frequency_grace_us;
  if (boot_grace) {
    observed_.Observe(feedback, config_.joint_count());
  }
  if (passive_boot) {
    ObservePendingPairs(backend);
  }
  CheckFeedback(config_, feedback, now_us, boot_grace, observed_,
                safety_report_, passive_boot);
  const SafetyReport &report = safety_report_;
  scope.report = &report;
  // The complete diagnostic of this tick, not the bounded published view: a
  // first faulty tick records every established condition. The safety check
  // stamps neither the detection time nor the output action, so both are
  // filled here; the
  // sample time stays the feedback stamp. The action is only provisional: the
  // output decision below runs after this check, and the batch is restamped
  // with the final action once that decision is made.
  const auto backend_faults = backend.FeedbackFaults();
  for (std::size_t index = 0; index < backend_faults.size; ++index) {
    const auto &fault = backend_faults.data[index];
    auto detail = fault.detail;
    detail.detected_stamp_us = now_us;
    static_cast<void>(
        fault_tracker_.Observe(detail, fault.source, fault.binding_cause));
  }
  for (std::uint32_t index = 0; index < report.observations.count; ++index) {
    protocol::FaultDetail detail = report.observations.details[index];
    detail.detected_stamp_us = now_us;
    detail.output_action = protocol::OutputAction::ZeroTorque;
    auto source = hardware::FaultSource::ActiveAxis;
    if (config_.hardware && detail.joint_index < config_.joint_count()) {
      const configuration::ParallelBindingConfig *binding = nullptr;
      for (const auto &candidate : config_.parallel_bindings) {
        if (candidate.active_slots[0] == detail.joint_index ||
            candidate.active_slots[1] == detail.joint_index) {
          binding = &candidate;
          break;
        }
      }
      using protocol::FaultCondition;
      switch (detail.condition) {
        case FaultCondition::JointDisconnected:
        case FaultCondition::JointFeedbackStale:
        case FaultCondition::JointDriverError:
          source = hardware::FaultSource::Actuator;
          break;
        case FaultCondition::JointFrequencyLow: {
          const auto group =
              backend.FeedbackFrequencyBinding(detail.joint_index);
          if (group == protocol::kNoJointIndex) {
            source = hardware::FaultSource::Actuator;
          } else {
            source = hardware::FaultSource::Binding;
            detail.joint_index = group;
          }
          break;
        }
        case FaultCondition::JointFeedbackInvalid:
          if (binding != nullptr) {
            // Real invalidates both pair slots together. The raw failed
            // predicate above (or the preserved status) names the cause.
            continue;
          }
          source = hardware::FaultSource::Actuator;
          break;
        case FaultCondition::JointFeedbackNonFinite:
          // Successful Real projection rejects non-finite q/dq/torque and
          // replaces the frequency by a finite pair aggregate.
          source = hardware::FaultSource::Actuator;
          break;
        case FaultCondition::JointPositionExceeded:
        case FaultCondition::JointVelocityExceeded:
          if (binding != nullptr &&
              binding->control_space ==
                  configuration::ParallelControlSpace::DirectMotor) {
            source = hardware::FaultSource::Actuator;
          } else if (binding != nullptr &&
                     !feedback.joints[detail.joint_index].valid) {
            // Logical-mode invalidation clears q/dq in the active slots.
            // Those zeros are not measured positions or velocities.
            continue;
          }
          break;
        default:
          break;
      }
    }
    static_cast<void>(fault_tracker_.Observe(detail, source));
  }
  // A safety report that could not enumerate every established condition is a
  // loss the tick's diagnostic must name, exactly like a batch this tracker
  // could not store. The capacity makes it unreachable today; forwarding it
  // keeps a future bound from becoming a silent loss.
  if (report.observations.dropped != 0) {
    fault_tracker_.NoteDropped(report.observations.dropped);
  }
  gate_.RecordState(published_seq, now_us);
  // A producer that stops publishing must vanish from the bounded cache; an
  // expired entry can neither be selected nor block a restarted source once
  // the freshness window has passed. The catalog is always judged on the host
  // clock, which differs from the tick clock on a Sim runtime.
  external_catalog_.Reap(scope.external_now_us);

  // 3. Safety decision first: an observed fault is latched before any request
  // is
  //    considered, so a fault and a motion request in the same tick can never
  //    let the request win. The bench latch outlives every fault: its state and
  //    output stay terminal while the observations still reach the logs.
  if (report.fault && !bench_latched_ &&
      state_ != protocol::ExecutionState::Fault) {
    LatchFault(scope, report.reason, EventCode::FaultLatched, report.details);
  }

  // 4. Fault bookkeeping: recovery window.
  if (state_ == protocol::ExecutionState::Fault) {
    UpdateFaultRecovery(scope);
  }

  // 5. and 6. Stop requests first, then ordinary requests.
  scope.bench_from_zero_torque = state_ == protocol::ExecutionState::ZeroTorque;
  ProcessRequests(scope, input);

  // 6b. Joint commands only feed the gate while a motion epoch is authorized.
  // A direct external context consumes only the pinned producer's raw feed: the
  // ordinary command lane is ignored even when a packet copies the public
  // identity, on Real and Sim alike.
  if (state_ == protocol::ExecutionState::Tracking) {
    if (external_active_) {
      ProcessExternalContinuation(scope);
    } else {
      ProcessCommands(scope, input);
    }
  }

  // 7. Tracking deadlines.
  if (state_ == protocol::ExecutionState::Tracking) {
    ExpireTracking(scope);
  }

  // 8. Supervision lease.
  ProcessHeartbeats(scope);

  // 9. Output for the resulting state.
  out.output = ComputeStateOutput(scope);
  out.output.tracking = output_action_ == protocol::OutputAction::Tracking;
  if (bench_latched_ || backend.ReceiveOnly()) {
    // Both states prohibit every torque submission. Only Bench has physical
    // disable evidence. Receive-only can commit session and reset requests,
    // never motion, and never reports a successful write.
    output_action_ = protocol::OutputAction::NoDriveOutput;
    out.output = ZeroTorqueOutput();
    out.output_valid = false;
    out.write_attempted = false;
    out.no_drive = true;
    if (bench_latched_) {
      out.write_result.error_code = hardware::kBenchLatchedError;
      bench_status_ = backend.BenchEvidence(now_us);
      out.bench_latched = true;
      out.bench_ready = bench_status_.ready;
    }
    CommitPendingResults(scope, true);
  } else {
    SubmitOutput(scope, backend);
  }
  // 10b. The tick's output is final now: a failed write and its fallback have
  //      already degraded the action to zero torque. Every observation of this
  //      tick - including a write failure recorded after the safety check -
  //      must name the action the machine actually commands, not the
  //      provisional damping rule applied before the output was decided.
  fault_tracker_.SetOutputActionForTick(output_action_);

  // 11. Publish the state of this tick.
  PublishState(scope);

  fault_tracker_.EndTick();
  out.new_faults = &fault_tracker_.NewObservations();
  out.dropped_result_count = dropped_results_;
  out.dropped_event_count = dropped_events_;
  return out;
}

void ExecutionFsm::SubmitOutput(TickScope &scope, hardware::Backend &backend) {
  auto &out = *scope.out;
  const auto now_us = scope.now_us;
  out.output_valid = true;

  // 10. One write per tick, confirmed before any applied result is released.
  const hardware::WriteResult write = backend.Write(now_us, out.output);
  out.write_result = write;
  last_write_accepted_ = write.accepted;
  if (!write.accepted) {
    RecordWriteFailure(scope, protocol::FaultCondition::PrimaryWriteFailed,
                       write.error_code);
    const hardware::TorqueOutput fallback = ZeroTorqueOutput();
    output_action_ = protocol::OutputAction::ZeroTorque;
    out.output = fallback;
    // The safe fallback is attempted in the same tick; the failure itself is
    // what the latch reports.
    out.write_result = backend.Write(now_us, fallback);
    if (!out.write_result.accepted) {
      const protocol::FaultReport fallback_report = MakeFaultReport(
          protocol::FaultReason::WriteFailed,
          protocol::FaultCondition::FallbackWriteFailed, now_us,
          out.write_result.error_code, "zero torque fallback write refused");
      ObserveFault(scope, fallback_report.details[0]);
    }
  }
  CommitPendingResults(scope, write.accepted);
}

void ExecutionFsm::ProcessRequests(TickScope &scope, const TickInput &input) {
  const std::size_t stop_count =
      std::min(input.stop_request_count, kStopRequestBatchCapacity);
  const std::size_t count =
      std::min(input.request_count, kRequestBatchCapacity);
  for (std::size_t index = 0; index < stop_count; ++index) {
    HandleRequest(scope, input.stop_requests[index]);
  }
  for (std::size_t index = 0; index < count; ++index) {
    HandleRequest(scope, input.requests[index]);
  }
  // The runtime's own stop is applied after both received lanes, so the state
  // this tick commits is the state the leaving process commands: a start of the
  // same tick cannot keep commanding torque past it, and its answer is
  // downgraded by the write confirmation like every other answer the committed
  // state does not implement.
  if (input.local_stop_requested) {
    HandleLocalStop(scope);
  }
}

void ExecutionFsm::ProcessCommands(TickScope &scope, const TickInput &input) {
  // One command batch per runtime tick: the gate snapshots the committed slew
  // baseline once and reuses it for every packet below. A distinct Tick that
  // happens to carry the same clock stamp still starts a new batch.
  gate_.BeginCommandBatch();
  const std::size_t count =
      std::min(input.command_count, kCommandBatchCapacity);
  for (std::size_t index = 0; index < count; ++index) {
    const GateResult gate_result =
        gate_.Accept(input.commands[index], scope.now_us, scope.feedback);
    if (gate_result.accepted()) {
      last_applied_command_seq_ = input.commands[index].value.command_seq;
      continue;
    }
    // Only the authorized owner can produce an invalid owner command; a foreign
    // or stale packet is dropped by the gate without a fault.
    if (gate_result.invalid_owner_command()) {
      const protocol::FaultReport report =
          MakeFaultReport(protocol::FaultReason::CommandInvalid,
                          protocol::FaultCondition::CommandInvalid,
                          scope.now_us, 0, "authorized joint command rejected");
      ObserveFault(scope, report.details[0]);
      LatchFault(scope, protocol::FaultReason::CommandInvalid,
                 EventCode::FaultLatched, report);
    }
  }
}

void ExecutionFsm::AcceptHeartbeats(TickScope &scope) {
  const TickInput *input = scope.unprocessed_heartbeats;
  if (input == nullptr) {
    return;
  }
  scope.unprocessed_heartbeats = nullptr;
  const std::size_t count =
      std::min(input->heartbeat_count, kHeartbeatBatchCapacity);
  for (std::size_t index = 0; index < count; ++index) {
    const Received<protocol::SupervisorHeartbeat> &packet =
        input->heartbeats[index];
    const protocol::SupervisorHeartbeat &heartbeat = packet.value;
    if (heartbeat.protocol_version != protocol::kProtocolVersion) {
      RejectHeartbeat(HeartbeatReject::ProtocolVersion);
      continue;
    }
    if (heartbeat.runtime_id != runtime_id_) {
      RejectHeartbeat(HeartbeatReject::RuntimeId);
      continue;
    }
    if (session_id_ == protocol::kNoId || heartbeat.session_id != session_id_) {
      RejectHeartbeat(HeartbeatReject::SessionId);
      continue;
    }
    // A peer that only observes the published session id cannot extend a lease
    // it does not own.
    if (heartbeat.supervisor_id != session_supervisor_id_) {
      RejectHeartbeat(HeartbeatReject::SupervisorId);
      continue;
    }
    // Only a strictly newer heartbeat refreshes the lease: a repeated or
    // reordered packet must not extend it.
    if (heartbeat_seen_ && heartbeat.heartbeat_seq <= last_heartbeat_seq_) {
      RejectHeartbeat(HeartbeatReject::StaleSequence);
      continue;
    }
    // Cadence of this session's accepted heartbeats, on the tick clock. The
    // first heartbeat of a session has no predecessor of the same session,
    // which is what heartbeat_seen_ records until here.
    if (heartbeat_seen_) {
      const protocol::TimeUs gap_us =
          scope.now_us - last_accepted_heartbeat_us_;
      if (gap_us > worst_accepted_heartbeat_gap_us_) {
        worst_accepted_heartbeat_gap_us_ = gap_us;
      }
      if (gap_us > config_.timeouts.supervisor_us / 2) {
        ++heartbeats_late_;
      }
    }
    heartbeat_seen_ = true;
    last_heartbeat_seq_ = heartbeat.heartbeat_seq;
    // The watermark is never later than the tick that stored it, because the
    // lease is judged with an unsigned `now_us - last_heartbeat_rx_us_` on
    // every tick: a stamp ahead of the tick's clock underflows that subtraction
    // into an immediate expiry, and the session would die in the very tick that
    // accepted the heartbeat which proves the supervisor alive. It can happen
    // without anything being wrong: the control tick takes its clock first and
    // drains the transport lanes afterwards, so the transport thread can read
    // and stamp a heartbeat between the two. A future stamp is that race, not a
    // broken peer, so it is recorded as this tick's instant rather than
    // trusted.
    last_heartbeat_rx_us_ =
        packet.rx_us > scope.now_us ? scope.now_us : packet.rx_us;
    ++heartbeats_accepted_;
    last_accepted_heartbeat_seq_ = heartbeat.heartbeat_seq;
    last_accepted_heartbeat_us_ = scope.now_us;
  }
}

void ExecutionFsm::ProcessHeartbeats(TickScope &scope) {
  AcceptHeartbeats(scope);

  if (session_id_ != protocol::kNoId && !LeaseValid(scope.now_us)) {
    // The two stamps the lease was judged against, kept before the expiry
    // clears the session: the record is written after it, so reading the fields
    // there reports the cleared values instead of the ones that decided.
    expired_lease_rx_us_ = last_heartbeat_rx_us_;
    expired_lease_accepted_us_ = last_accepted_heartbeat_us_;
    expired_lease_tick_us_ = scope.now_us;
    ExpireSession(scope);
  }
}

void ExecutionFsm::RejectHeartbeat(HeartbeatReject reason) {
  ++heartbeat_rejections_[static_cast<std::size_t>(reason)];
}

std::uint64_t ExecutionFsm::heartbeats_rejected_count() const {
  std::uint64_t total = 0;
  for (const std::uint64_t count : heartbeat_rejections_) {
    total += count;
  }
  return total;
}

std::uint64_t ExecutionFsm::heartbeat_rejection_count(
    HeartbeatReject reason) const {
  return heartbeat_rejections_[static_cast<std::size_t>(reason)];
}

void ExecutionFsm::ExpireTracking(TickScope &scope) {
  const protocol::StopReason reason = gate_.ExpireReason(scope.now_us);
  if (reason == protocol::StopReason::None) {
    return;
  }
  const protocol::ExecutionState previous = state_;
  if (!RevokeMotion(scope)) {
    return;
  }
  SetState(protocol::ExecutionState::Damping, scope, EventCode::None);
  stop_reason_ = reason;
  EmitEvent(scope,
            reason == protocol::StopReason::CommandTimeout
                ? EventCode::CommandTimeout
                : EventCode::SourceStateTimeout,
            previous, protocol::ExecutionState::Damping,
            protocol::RejectReason::None, protocol::FaultReason::None, reason);
}

void ExecutionFsm::PublishState(TickScope &scope) {
  protocol::RobotState &state = scope.out->state;
  state = protocol::RobotState{};
  state.protocol_version = protocol::kProtocolVersion;
  state.runtime_id = runtime_id_;
  state.session_id = session_id_;
  state.producer_id = producer_id_;
  state.epoch = epoch_;
  state.state_seq = state_seq_;
  state.stamp_us = scope.now_us;
  state.execution_state = state_;
  state.output_action = output_action_;
  state.stop_reason = stop_reason_;
  state.fault_id = fault_id_;
  state.last_applied_command_seq = last_applied_command_seq_;
  // The published health is the report's own verdict: a machine that is still
  // waiting for its first feedback frame is neither faulty nor healthy.
  state.healthy = scope.report->healthy;
  state.damping_eligible = false;
  static_cast<void>(state.config_id.Assign(config_.config_id));
  static_cast<void>(state.layout_id.Assign(config_.layout_id));
  state.feedback = *scope.feedback;
  if (state_ == protocol::ExecutionState::Fault) {
    // A latch without details, such as an incomplete measured snapshot, still
    // reports the reason it latched with.
    state.faults =
        fault_report_.count > 0
            ? fault_report_
            : MakeFaultReport(fault_reason_,
                              protocol::FaultCondition::Unspecified,
                              scope.now_us, 0, "latched fault without details");
  } else {
    state.faults = scope.report->details;
  }
  if (scope.backend->ReceiveOnly()) {
    for (std::size_t i = 0; i < state.faults.count; ++i) {
      state.faults.details[i].output_action = output_action_;
    }
  }
}

protocol::ExecutionResult ExecutionFsm::MakeResult(
    const protocol::ExecutionRequest &request, protocol::TimeUs now_us) const {
  protocol::ExecutionResult result;
  result.protocol_version = protocol::kProtocolVersion;
  result.supervisor_id = request.supervisor_id;
  result.request_id = request.request_id;
  result.session_id = session_id_;
  result.runtime_id = runtime_id_;
  result.execution_state = state_;
  result.output_action = output_action_;
  result.producer_id = producer_id_;
  result.epoch = epoch_;
  result.fault_id = fault_id_;
  result.stamp_us = now_us;
  return result;
}

void ExecutionFsm::HandleRequest(
    TickScope &scope, const Received<protocol::ExecutionRequest> &packet) {
  const protocol::ExecutionRequest &request = packet.value;
  if (request.protocol_version != protocol::kProtocolVersion) {
    QueueUnrecordedRejection(scope, request,
                             protocol::RejectReason::VersionMismatch);
    return;
  }
  if (request.runtime_id != runtime_id_) {
    QueueUnrecordedRejection(scope, request,
                             protocol::RejectReason::WrongInstance);
    return;
  }
  if (!protocol::IsValid(request.operation)) {
    QueueUnrecordedRejection(scope, request, protocol::RejectReason::Malformed);
    return;
  }
  if (request.operation == protocol::Operation::AcquireSession) {
    HandleAcquireSession(scope, packet);
    return;
  }
  if (session_id_ == protocol::kNoId || request.session_id != session_id_) {
    QueueUnrecordedRejection(scope, request,
                             protocol::RejectReason::WrongSession);
    return;
  }
  // The session is bound to the supervisor it was issued to: echoing the
  // published session id is not enough to act on it. The identity is checked
  // before the request record, the staged record and every operation guard, so
  // a foreign request can neither consume a request id of the owner nor touch
  // the authorization. The runtime's own stop is not a request at all (see
  // TickInput::local_stop_requested), which is why no identity value can act as
  // a bypass here.
  if (request.supervisor_id != session_supervisor_id_) {
    QueueUnrecordedRejection(scope, request,
                             protocol::RejectReason::WrongSession);
    return;
  }

  // Exactly-once handling: the answers confirmed by earlier ticks, then the
  // answer this tick staged but has not confirmed yet.
  if (request_record_.valid &&
      request.request_id <= request_record_.request_id) {
    if (request.request_id < request_record_.request_id) {
      QueueUnrecordedRejection(scope, request,
                               protocol::RejectReason::StaleRequest);
      return;
    }
    if (PayloadMatches(request, request_record_)) {
      EmitResult(scope, request_record_.result);
      return;
    }
    QueueUnrecordedRejection(scope, request,
                             protocol::RejectReason::RequestConflict);
    return;
  }
  if (staged_record_.valid && request.request_id <= staged_record_.request_id) {
    if (request.request_id < staged_record_.request_id) {
      QueueUnrecordedRejection(scope, request,
                               protocol::RejectReason::StaleRequest);
      return;
    }
    if (PayloadMatches(request, staged_record_)) {
      // The same request twice in one tick: it is answered once, by the answer
      // that is still being confirmed, and consumes no second result.
      return;
    }
    QueueUnrecordedRejection(scope, request,
                             protocol::RejectReason::RequestConflict);
    return;
  }

  switch (request.operation) {
    case protocol::Operation::Damping:
    case protocol::Operation::ZeroTorque:
      HandleStop(scope, packet);
      return;
    case protocol::Operation::Reset:
      HandleReset(scope, packet);
      return;
    case protocol::Operation::Tracking:
      HandleTracking(scope, packet);
      return;
    case protocol::Operation::EnterExternal:
      HandleEnterExternal(scope, packet);
      return;
    case protocol::Operation::EnterBench:
      HandleBench(scope, packet);
      return;
    case protocol::Operation::AcquireSession:
      break;
  }
  QueueUnrecordedRejection(scope, request, protocol::RejectReason::Malformed);
}

void ExecutionFsm::HandleAcquireSession(
    TickScope &scope, const Received<protocol::ExecutionRequest> &packet) {
  const protocol::ExecutionRequest &request = packet.value;
  // The session is issued by the runtime: a bootstrap request carrying one is
  // malformed by contract.
  if (request.session_id != protocol::kNoId) {
    QueueUnrecordedRejection(scope, request, protocol::RejectReason::Malformed);
    return;
  }
  if (session_id_ != protocol::kNoId && LeaseValid(scope.now_us)) {
    // A healthy session is never silently taken over. The supervisor that owns
    // it can repeat its bootstrap request and read the issued session back.
    if (acquire_record_.valid &&
        acquire_record_.supervisor_id == request.supervisor_id &&
        acquire_record_.request_id == request.request_id) {
      if (acquire_record_.answered_tick == tick_) {
        // The same bootstrap packet twice in one batch: it is answered once.
        return;
      }
      EmitResult(scope, acquire_record_.result);
      return;
    }
    QueueUnrecordedRejection(scope, request,
                             protocol::RejectReason::SessionBusy);
    return;
  }
  if (session_id_ != protocol::kNoId) {
    // The lease of the previous session is over: the takeover is completed only
    // after that session stopped commanding torque.
    ExpireSession(scope);
  }
  IssueSession(scope, request);
}

void ExecutionFsm::HandleStop(
    TickScope &scope, const Received<protocol::ExecutionRequest> &packet) {
  const protocol::ExecutionRequest &request = packet.value;
  const protocol::RejectReason allowed =
      CheckStateAllows(state_, request.operation);
  if (allowed != protocol::RejectReason::None) {
    QueueRejected(scope, request, allowed);
    return;
  }
  if (!RevokeMotion(scope)) {
    QueueRejected(scope, request, protocol::RejectReason::EpochMismatch);
    return;
  }
  const protocol::ExecutionState previous = state_;
  const protocol::ExecutionState next =
      request.operation == protocol::Operation::Damping
          ? protocol::ExecutionState::Damping
          : protocol::ExecutionState::ZeroTorque;
  SetState(next, scope, EventCode::None);
  stop_applied_this_tick_ = true;
  stop_reason_ = protocol::StopReason::Requested;
  EmitEvent(scope, EventCode::StopApplied, previous, next,
            protocol::RejectReason::None, protocol::FaultReason::None,
            protocol::StopReason::Requested, request.request_id);
  QueueApplied(scope, request);
}

void ExecutionFsm::HandleLocalStop(TickScope &scope) {
  if (state_ == protocol::ExecutionState::ZeroTorque) {
    // The runtime's own stop only ever steps towards zero torque. Asking again
    // with nothing left to revoke and nothing left to change would burn a
    // watermark for no safety gain, and it would supersede the answer of a
    // received stop of this tick that the committed state still implements.
    return;
  }
  const protocol::RejectReason allowed =
      CheckStateAllows(state_, protocol::Operation::ZeroTorque);
  if (allowed != protocol::RejectReason::None) {
    // Boot is decided by its self-check and Fault by its latch: the runtime
    // never clears a latched fault by leaving, and it never skips the startup
    // path.
    return;
  }
  if (!RevokeMotion(scope)) {
    return;
  }
  const protocol::ExecutionState previous = state_;
  SetState(protocol::ExecutionState::ZeroTorque, scope, EventCode::None);
  stop_reason_ = protocol::StopReason::Requested;
  EmitEvent(scope, EventCode::StopApplied, previous,
            protocol::ExecutionState::ZeroTorque, protocol::RejectReason::None,
            protocol::FaultReason::None, protocol::StopReason::Requested);
}

void ExecutionFsm::HandleReset(
    TickScope &scope, const Received<protocol::ExecutionRequest> &packet) {
  const protocol::ExecutionRequest &request = packet.value;
  const protocol::RejectReason allowed =
      CheckStateAllows(state_, request.operation);
  if (allowed != protocol::RejectReason::None) {
    QueueRejected(scope, request, allowed);
    return;
  }
  if (request.fault_id != fault_id_) {
    QueueRejected(scope, request, protocol::RejectReason::FaultMismatch);
    return;
  }
  if (!recovery_ready_) {
    QueueRejected(scope, request, protocol::RejectReason::RecoveryNotReady);
    return;
  }
  if (!RevokeMotion(scope)) {
    QueueRejected(scope, request, protocol::RejectReason::EpochMismatch);
    return;
  }
  const protocol::ExecutionState previous = state_;
  fault_id_ = 0;
  fault_reason_ = protocol::FaultReason::None;
  fault_report_ = protocol::FaultReport{};
  recovery_window_started_ = false;
  recovery_window_start_us_ = 0;
  recovery_ready_ = false;
  stop_reason_ = protocol::StopReason::None;
  // Reset of a passive fault restarts the full boot gate. Reconnection
  // alone cannot request activation or grant motion.
  const auto next = scope.backend->ReceiveOnly()
                        ? protocol::ExecutionState::Boot
                        : protocol::ExecutionState::ZeroTorque;
  SetState(next, scope, EventCode::None);
  stop_applied_this_tick_ = true;
  EmitEvent(scope, EventCode::ResetApplied, previous, next,
            protocol::RejectReason::None,
            protocol::FaultReason::None, protocol::StopReason::None,
            request.request_id);
  QueueApplied(scope, request);
}

void ExecutionFsm::HandleTracking(
    TickScope &scope, const Received<protocol::ExecutionRequest> &packet) {
  const protocol::ExecutionRequest &request = packet.value;
  const protocol::RejectReason allowed =
      CheckStateAllows(state_, protocol::Operation::Tracking);
  if (allowed != protocol::RejectReason::None) {
    QueueRejected(scope, request, allowed);
    return;
  }
  if (request.producer_id == protocol::kNoId) {
    QueueRejected(scope, request, protocol::RejectReason::Malformed);
    return;
  }
  // The producer that already owns the motion authorization is not a mode: the
  // same component may enter a new behavior execution stage by proposing a
  // newer epoch here, exactly like a different one may take the authorization
  // over. The session, the monotonic watermark, the first frame and the
  // continuity bounds decide; a true replay is answered from the stored record
  // above, and a request that only repeats the current epoch is refused by the
  // watermark guard.
  if (request.expected_epoch != epoch_ || request.proposed_epoch <= epoch_) {
    QueueRejected(scope, request, protocol::RejectReason::EpochMismatch);
    return;
  }
  if (stop_applied_this_tick_) {
    // A stop accepted in this tick owns it. The stale-context diagnoses above
    // are more specific and are answered first; this is the one case only this
    // rule can refuse: a start carrying the watermark a stop just produced. The
    // next tick authorizes the same frame.
    QueueRejected(scope, request, protocol::RejectReason::InvalidTransition);
    return;
  }

  const protocol::JointCommand &first = request.first_command;
  const protocol::ValidationResult validation =
      ValidateTrackingCommand(config_, first);
  if (!validation.ok) {
    QueueRejected(scope, request, validation.reason);
    return;
  }
  if (first.runtime_id != runtime_id_ || first.session_id != session_id_ ||
      first.producer_id != request.producer_id ||
      first.epoch != request.proposed_epoch) {
    QueueRejected(scope, request, protocol::RejectReason::Malformed);
    return;
  }
  protocol::TimeUs generation_us = 0;
  if (!gate_.GenerationOf(first.source_state_seq, &generation_us) ||
      scope.now_us - generation_us > config_.timeouts.source_state_us) {
    QueueRejected(scope, request, protocol::RejectReason::StaleSource);
    return;
  }
  if (!CheckContinuity(scope, first)) {
    QueueRejected(scope, request, protocol::RejectReason::Discontinuity);
    return;
  }

  // Every guard passed before the authorization change: commit the producer,
  // the epoch, the gate context and the accepted target atomically.
  gate_.Authorize(runtime_id_, session_id_, request.producer_id,
                  request.proposed_epoch);
  const GateResult gate_result =
      gate_.Accept({first, packet.rx_us}, scope.now_us, scope.feedback);
  if (!gate_result.accepted()) {
    // Every gate precondition was validated above, so this is defensive. The
    // motion context is dropped together with the gate: the FSM never names an
    // authorization the gate does not hold.
    ClearMotion(scope);
    QueueRejected(scope, request, gate_result.reason);
    return;
  }
  producer_id_ = request.producer_id;
  epoch_ = request.proposed_epoch;
  last_applied_command_seq_ = first.command_seq;
  // A local Tracking authorization replaces any external ownership; the raw
  // feed of the previous pinned producer must not keep writing that context.
  ClearExternalOwnership();
  stop_reason_ = protocol::StopReason::None;
  const protocol::ExecutionState previous = state_;
  SetState(protocol::ExecutionState::Tracking, scope, EventCode::None);
  EmitEvent(scope, EventCode::AuthorizationGranted, previous,
            protocol::ExecutionState::Tracking, protocol::RejectReason::None,
            protocol::FaultReason::None, protocol::StopReason::None,
            request.request_id);
  QueueApplied(scope, request);
}

void ExecutionFsm::HandleEnterExternal(
    TickScope &scope, const Received<protocol::ExecutionRequest> &packet) {
  const protocol::ExecutionRequest &request = packet.value;
  const protocol::RejectReason allowed =
      CheckStateAllows(state_, protocol::Operation::EnterExternal);
  if (allowed != protocol::RejectReason::None) {
    QueueRejected(scope, request, allowed);
    return;
  }
  if (request.producer_id == protocol::kNoId) {
    QueueRejected(scope, request, protocol::RejectReason::Malformed);
    return;
  }
  // Only a normal (non-external) Tracking context may be replaced. Re-entering
  // External needs a Stop and a new local context first.
  if (external_active_ || !gate_.authorized() || !gate_.has_target()) {
    QueueRejected(scope, request, protocol::RejectReason::InvalidTransition);
    return;
  }
  // A prior Ready target whose own command/source watchdog already ran out is
  // no longer a live Tracking context. Replacing it here would rescue an
  // expired gate in the same tick the ordinary expiry path should end it.
  if (gate_.ExpireReason(scope.now_us) != protocol::StopReason::None) {
    QueueRejected(scope, request, protocol::RejectReason::InvalidTransition);
    return;
  }
  // A lease that already ran out cannot authorize a new owner, even if this
  // tick's heartbeat would only expire it later.
  if (!LeaseValid(scope.now_us)) {
    QueueRejected(scope, request, protocol::RejectReason::StaleRequest);
    return;
  }
  if (request.expected_epoch != epoch_ || request.proposed_epoch <= epoch_) {
    QueueRejected(scope, request, protocol::RejectReason::EpochMismatch);
    return;
  }
  if (stop_applied_this_tick_) {
    QueueRejected(scope, request, protocol::RejectReason::InvalidTransition);
    return;
  }

  // The request selects the source; its nested candidate is context only. The
  // newest host-fresh raw frame of exactly that identity is the command, on
  // Real and Sim alike. Catalog freshness is judged on the host clock while
  // every gate deadline below stays on the tick clock.
  protocol::ExternalSourceView view;
  if (!external_catalog_.LatestFor(request.producer_id, scope.external_now_us,
                                   &view)) {
    QueueRejected(scope, request, protocol::RejectReason::StaleSource);
    return;
  }
  if (!ExternalSequenceAdoptable(request.producer_id, view.target.sequence,
                                 scope.now_us)) {
    QueueRejected(scope, request, protocol::RejectReason::StaleSource);
    return;
  }
  protocol::JointCommand first;
  if (!BuildExternalCommand(view.target, request.proposed_epoch, &first)) {
    QueueRejected(scope, request, protocol::RejectReason::Malformed);
    return;
  }
  const protocol::TimeUs rx_us = ExternalGateRxUs(view, scope.now_us);

  const protocol::ValidationResult validation =
      ValidateTrackingCommand(config_, first);
  if (!validation.ok) {
    QueueRejected(scope, request, validation.reason);
    return;
  }
  protocol::TimeUs generation_us = 0;
  if (!gate_.GenerationOf(first.source_state_seq, &generation_us) ||
      scope.now_us - generation_us > config_.timeouts.source_state_us) {
    QueueRejected(scope, request, protocol::RejectReason::StaleSource);
    return;
  }
  if (!CheckContinuity(scope, first)) {
    QueueRejected(scope, request, protocol::RejectReason::Discontinuity);
    return;
  }

  // Reserve the adopted-sequence watermark before the authorization changes.
  // A full table of still-viable identities fails the entry closed: authorizing
  // without a watermark would let an already-cached sequence replay later.
  bool watermark_created = false;
  if (!ReserveExternalWatermark(request.producer_id, scope.now_us,
                                &watermark_created)) {
    QueueRejected(scope, request, protocol::RejectReason::QueueFull);
    return;
  }

  // Every guard passed before the authorization change: commit the producer,
  // the epoch, the gate context and the accepted target atomically.
  gate_.Authorize(runtime_id_, session_id_, request.producer_id,
                  request.proposed_epoch);
  const GateResult gate_result =
      gate_.Accept({first, rx_us}, scope.now_us, scope.feedback);
  if (!gate_result.accepted()) {
    if (watermark_created) {
      ReleaseExternalWatermark(request.producer_id);
    }
    ClearMotion(scope);
    QueueRejected(scope, request, gate_result.reason);
    return;
  }
  producer_id_ = request.producer_id;
  epoch_ = request.proposed_epoch;
  last_applied_command_seq_ = first.command_seq;
  external_active_ = true;
  external_first_command_seq_ = first.command_seq;
  RecordExternalSequence(request.producer_id, first.command_seq, scope.now_us);
  stop_reason_ = protocol::StopReason::None;
  const protocol::ExecutionState previous = state_;
  SetState(protocol::ExecutionState::Tracking, scope, EventCode::None);
  EmitEvent(scope, EventCode::AuthorizationGranted, previous,
            protocol::ExecutionState::Tracking, protocol::RejectReason::None,
            protocol::FaultReason::None, protocol::StopReason::None,
            request.request_id);
  QueueApplied(scope, request);
}

void ExecutionFsm::ProcessExternalContinuation(TickScope &scope) {
  gate_.BeginCommandBatch();
  protocol::ExternalSourceView view;
  // Catalog freshness is host-clock state; the adopted watermark and the gate
  // watchdog remain on the tick clock.
  if (!external_catalog_.LatestFor(producer_id_, scope.external_now_us,
                                   &view)) {
    return;
  }
  // Duplicates and delayed frames are rejected before touching the gate, so a
  // cached rewrap cannot refresh the watchdog.
  if (!ExternalSequenceAdoptable(producer_id_, view.target.sequence,
                                 scope.now_us)) {
    return;
  }
  protocol::JointCommand command;
  if (!BuildExternalCommand(view.target, epoch_, &command)) {
    char message[256];
    std::snprintf(
        message, sizeof(message),
        "external target rejected seq=%llu source_seq=%llu "
        "field=context",
        static_cast<unsigned long long>(view.target.sequence),
        static_cast<unsigned long long>(view.target.source_state_seq));
    const protocol::FaultReport report = MakeFaultReport(
        protocol::FaultReason::CommandInvalid,
        protocol::FaultCondition::CommandInvalid, scope.now_us, 0, message);
    ObserveFault(scope, report.details[0]);
    LatchFault(scope, protocol::FaultReason::CommandInvalid,
               EventCode::FaultLatched, report);
    return;
  }
  const GateResult gate_result =
      gate_.Accept({command, ExternalGateRxUs(view, scope.now_us)},
                   scope.now_us, scope.feedback);
  if (gate_result.accepted()) {
    last_applied_command_seq_ = command.command_seq;
    RecordExternalSequence(producer_id_, view.target.sequence, scope.now_us);
    return;
  }
  // Only the pinned owner can produce an invalid owner command; a foreign or
  // stale packet is dropped by the gate without a fault.
  if (gate_result.invalid_owner_command()) {
    configuration::JointTargetViolation violation;
    const char *field = "shape";
    const bool wrong_count = command.joints.count != config_.joint_count();
    if (wrong_count) {
      field = "count";
    } else if (gate_result.reason == protocol::RejectReason::InvalidCommand) {
      field = configuration::WithinJointTargetLimits(config_, command.joints,
                                                     &violation)
                  ? "slew"
                  : violation.field;
    }
    const auto count = static_cast<double>(config_.joint_count());
    const double value = wrong_count ? command.joints.count : violation.value;
    const double lower = wrong_count ? count : violation.lower;
    const double upper = wrong_count ? count : violation.upper;
    char message[256];
    std::snprintf(message, sizeof(message),
                  "external target rejected seq=%llu source_seq=%llu "
                  "field=%s value=%.9g lower=%.9g upper=%.9g",
                  static_cast<unsigned long long>(command.command_seq),
                  static_cast<unsigned long long>(command.source_state_seq),
                  field, value, lower, upper);
    auto report = MakeFaultReport(
        protocol::FaultReason::CommandInvalid,
        protocol::FaultCondition::CommandInvalid, scope.now_us,
        static_cast<std::uint32_t>(gate_result.reason), message);
    if (violation.field != nullptr) {
      auto &detail = report.details[0];
      detail.joint_index = static_cast<std::uint32_t>(violation.joint);
      detail.observed_value = value;
      detail.limit = value < lower ? lower : upper;
    }
    ObserveFault(scope, report.details[0]);
    LatchFault(scope, protocol::FaultReason::CommandInvalid,
               EventCode::FaultLatched, report);
  }
}

protocol::ExternalOfferResult ExecutionFsm::OfferExternalTarget(
    const protocol::ExternalTarget &target, protocol::TimeUs received_us) {
  // Every runtime, Sim included, consumes the raw feed directly; the transport
  // stamps the sample with the host clock it was read on.
  return external_catalog_.Offer(target, received_us);
}

bool ExecutionFsm::BuildExternalCommand(const protocol::ExternalTarget &target,
                                        protocol::Sequence epoch,
                                        protocol::JointCommand *command) const {
  if (command == nullptr || target.runtime_id != runtime_id_ ||
      target.producer_id == protocol::kNoId ||
      target.layout_id.View() != config_.layout_id) {
    return false;
  }
  command->protocol_version = protocol::kProtocolVersion;
  command->runtime_id = runtime_id_;
  command->session_id = session_id_;
  command->producer_id = target.producer_id;
  command->epoch = epoch;
  command->command_seq = target.sequence;
  command->source_state_seq = target.source_state_seq;
  command->stamp_us = target.stamp_us;
  command->layout_id = target.layout_id;
  command->joints = target.joints;
  return true;
}

bool ExecutionFsm::ExternalSequenceAdoptable(const protocol::Id &producer_id,
                                             protocol::Sequence sequence,
                                             protocol::TimeUs now_us) const {
  if (sequence == 0) {
    return false;
  }
  for (const ExternalWatermark &watermark : external_watermarks_) {
    if (!watermark.valid || watermark.producer_id != producer_id) {
      continue;
    }
    // The watermark is only meaningful while its producer is still inside the
    // same freshness window. An expired source may restart from any sequence.
    if (now_us < watermark.adopted_us ||
        now_us - watermark.adopted_us > config_.timeouts.command_us) {
      return true;
    }
    return sequence > watermark.sequence;
  }
  return true;
}

void ExecutionFsm::RecordExternalSequence(const protocol::Id &producer_id,
                                          protocol::Sequence sequence,
                                          protocol::TimeUs now_us) {
  for (ExternalWatermark &watermark : external_watermarks_) {
    if (watermark.valid && watermark.producer_id == producer_id) {
      if (now_us < watermark.adopted_us ||
          now_us - watermark.adopted_us > config_.timeouts.command_us) {
        watermark.sequence = sequence;
      } else if (sequence > watermark.sequence) {
        watermark.sequence = sequence;
      }
      watermark.adopted_us = now_us;
      return;
    }
  }
  for (ExternalWatermark &watermark : external_watermarks_) {
    const bool expired = watermark.valid && (now_us < watermark.adopted_us ||
                                             now_us - watermark.adopted_us >
                                                 config_.timeouts.command_us);
    if (!watermark.valid || expired) {
      watermark.valid = true;
      watermark.producer_id = producer_id;
      watermark.sequence = sequence;
      watermark.adopted_us = now_us;
      return;
    }
  }
  // The table has the same capacity as the catalog, and an expired identity
  // releases its slot above, so every live source has room. A full table of
  // live sources is a caller bug; failing closed (recording nothing) keeps the
  // existing stricter watermark rather than lowering it.
}

bool ExecutionFsm::ReserveExternalWatermark(const protocol::Id &producer_id,
                                            protocol::TimeUs now_us,
                                            bool *created) {
  if (created != nullptr) {
    *created = false;
  }
  for (ExternalWatermark &watermark : external_watermarks_) {
    if (!watermark.valid || watermark.producer_id != producer_id) {
      continue;
    }
    const bool expired =
        now_us < watermark.adopted_us ||
        now_us - watermark.adopted_us > config_.timeouts.command_us;
    if (expired) {
      // The identity is restarting after its freshness window: the old
      // sequence no longer constrains it.
      watermark.sequence = 0;
    }
    watermark.adopted_us = now_us;
    return true;
  }
  for (ExternalWatermark &watermark : external_watermarks_) {
    const bool expired = watermark.valid && (now_us < watermark.adopted_us ||
                                             now_us - watermark.adopted_us >
                                                 config_.timeouts.command_us);
    if (!watermark.valid || expired) {
      watermark.valid = true;
      watermark.producer_id = producer_id;
      watermark.sequence = 0;
      watermark.adopted_us = now_us;
      if (created != nullptr) {
        *created = true;
      }
      return true;
    }
  }
  return false;
}

void ExecutionFsm::ReleaseExternalWatermark(const protocol::Id &producer_id) {
  for (ExternalWatermark &watermark : external_watermarks_) {
    if (watermark.valid && watermark.producer_id == producer_id) {
      watermark = ExternalWatermark{};
      return;
    }
  }
}

void ExecutionFsm::ClearExternalOwnership() {
  external_active_ = false;
  external_first_command_seq_ = 0;
}

void ExecutionFsm::HandleBench(
    TickScope &scope, const Received<protocol::ExecutionRequest> &packet) {
  const protocol::ExecutionRequest &request = packet.value;
  if (bench_latched_) {
    // A second latch request cannot re-disable anything; the first answer is
    // replayed by the request record when it is the same request.
    QueueRejected(scope, request, protocol::RejectReason::InvalidTransition);
    return;
  }
  if (!scope.bench_from_zero_torque ||
      state_ != protocol::ExecutionState::ZeroTorque ||
      scope.backend == nullptr || !scope.backend->SupportsBenchDisable()) {
    // A backend that can latch a drive-disable (Real or Sim), and only from
    // the current ZeroTorque state: not Boot, not Damping, not Tracking and
    // never out of a latched fault.
    QueueRejected(scope, request, protocol::RejectReason::InvalidTransition);
    return;
  }
  // Do not submit a permanent drive-disable from a session whose lease has
  // expired on this tick. A valid heartbeat already in the tick can renew it.
  AcceptHeartbeats(scope);
  if (!LeaseValid(scope.now_us)) {
    QueueUnrecordedRejection(scope, request,
                             protocol::RejectReason::WrongSession);
    return;
  }
  // Revoke before the latch and before any physical write: a tracking
  // authorization must not survive the operation, and the advanced watermark
  // makes the revoked epoch unusable. Failure to advance is a protocol fault
  // and no bench latch is committed.
  if (!RevokeMotion(scope)) {
    QueueRejected(scope, request, protocol::RejectReason::EpochMismatch);
    return;
  }
  // The latch precedes the first per-axis disable submission. It is never
  // cleared, even if every disable is refused or throws.
  bench_latched_ = true;
  const protocol::ExecutionState previous = state_;
  SetState(protocol::ExecutionState::Bench, scope, EventCode::StateChanged);
  stop_applied_this_tick_ = true;
  stop_reason_ = protocol::StopReason::None;
  hardware::BenchBeginResult begin;
  try {
    begin = scope.backend->BeginBench(scope.now_us);
  } catch (...) {
    // BeginBench's contract already catches per-axis failures. Anything that
    // still escapes must not undo the latch or change the committed state; the
    // answer below reports the resulting state as failed.
    begin = hardware::BenchBeginResult{};
  }
  EmitEvent(scope, EventCode::StopApplied, previous,
            protocol::ExecutionState::Bench, protocol::RejectReason::None,
            protocol::FaultReason::None, protocol::StopReason::Requested,
            request.request_id);
  // The latch is committed either way, but an operation is Applied only when
  // every configured physical axis accepted its disable submission. A refusal
  // or a thrown submission is a write failure, never a confirmed disable.
  if (begin.attempted != 0 && begin.accepted == begin.attempted) {
    QueueApplied(scope, request);
  } else {
    QueueRejected(scope, request, protocol::RejectReason::WriteFailed);
  }
}

void ExecutionFsm::QueueApplied(TickScope &scope,
                                const protocol::ExecutionRequest &request) {
  protocol::ExecutionResult result = MakeResult(request, scope.now_us);
  result.status = protocol::ResultStatus::Applied;
  result.reason = protocol::RejectReason::None;
  StageRequestAnswer(request, result);
  if (pending_count_ >= pending_.size()) {
    ++dropped_results_;
    return;
  }
  pending_[pending_count_++] = PendingResult{result, true, true};
}

void ExecutionFsm::QueueRejected(TickScope &scope,
                                 const protocol::ExecutionRequest &request,
                                 protocol::RejectReason reason) {
  protocol::ExecutionResult result = MakeResult(request, scope.now_us);
  result.status = protocol::ResultStatus::Rejected;
  result.reason = reason;
  StageRequestAnswer(request, result);
  EmitEvent(scope, EventCode::RequestRejected, state_, state_, reason,
            protocol::FaultReason::None, protocol::StopReason::None,
            request.request_id);
  if (pending_count_ >= pending_.size()) {
    ++dropped_results_;
    return;
  }
  pending_[pending_count_++] = PendingResult{result, false, true};
}

void ExecutionFsm::QueueUnrecordedRejection(
    TickScope &scope, const protocol::ExecutionRequest &request,
    protocol::RejectReason reason) {
  protocol::ExecutionResult result = MakeResult(request, scope.now_us);
  result.status = protocol::ResultStatus::Rejected;
  result.reason = reason;
  EmitEvent(scope, EventCode::RequestRejected, state_, state_, reason,
            protocol::FaultReason::None, protocol::StopReason::None,
            request.request_id);
  if (pending_count_ >= pending_.size()) {
    ++dropped_results_;
    return;
  }
  pending_[pending_count_++] = PendingResult{result, false, false};
}

void ExecutionFsm::StartRequestRecord() {
  // A session answers only its own requests: both the confirmed record of the
  // previous session and the answer it staged during this tick are dropped.
  request_record_ = RequestRecord{};
  staged_record_ = RequestRecord{};
}

void ExecutionFsm::StageRequestAnswer(const protocol::ExecutionRequest &request,
                                      const protocol::ExecutionResult &result) {
  staged_record_.valid = true;
  staged_record_.operation = request.operation;
  staged_record_.request_id = request.request_id;
  staged_record_.supervisor_id = request.supervisor_id;
  staged_record_.expected_epoch = request.expected_epoch;
  staged_record_.proposed_epoch = request.proposed_epoch;
  staged_record_.producer_id = request.producer_id;
  staged_record_.fault_id = request.fault_id;
  staged_record_.has_command =
      request.operation == protocol::Operation::Tracking ||
      request.operation == protocol::Operation::EnterExternal;
  if (staged_record_.has_command) {
    staged_record_.first_command = request.first_command;
  }
  staged_record_.result = result;
}

bool ExecutionFsm::PayloadMatches(const protocol::ExecutionRequest &request,
                                  const RequestRecord &record) const {
  if (request.operation != record.operation ||
      request.supervisor_id != record.supervisor_id ||
      request.expected_epoch != record.expected_epoch ||
      request.proposed_epoch != record.proposed_epoch ||
      request.producer_id != record.producer_id ||
      request.fault_id != record.fault_id) {
    return false;
  }
  if (request.operation != protocol::Operation::Tracking &&
      request.operation != protocol::Operation::EnterExternal) {
    return true;
  }
  if (!record.has_command) {
    return false;
  }
  const protocol::JointCommand &left = request.first_command;
  const protocol::JointCommand &right = record.first_command;
  if (left.protocol_version != right.protocol_version ||
      left.runtime_id != right.runtime_id ||
      left.session_id != right.session_id ||
      left.producer_id != right.producer_id || left.epoch != right.epoch ||
      left.command_seq != right.command_seq ||
      left.source_state_seq != right.source_state_seq ||
      left.layout_id.View() != right.layout_id.View() ||
      left.joints.count != right.joints.count) {
    return false;
  }
  const std::uint32_t count = std::min(left.joints.count, right.joints.count);
  if (count > protocol::kMaxJoints) {
    return false;
  }
  for (std::uint32_t index = 0; index < count; ++index) {
    if (left.joints.q[index] != right.joints.q[index] ||
        left.joints.dq[index] != right.joints.dq[index] ||
        left.joints.tau_ff[index] != right.joints.tau_ff[index] ||
        left.joints.kp[index] != right.joints.kp[index] ||
        left.joints.kd[index] != right.joints.kd[index]) {
      return false;
    }
  }
  return true;
}

void ExecutionFsm::CommitPendingResults(TickScope &scope, bool write_accepted) {
  for (std::size_t index = 0; index < pending_count_; ++index) {
    PendingResult &pending = pending_[index];
    if (pending.applied) {
      if (!write_accepted) {
        pending.result.status = protocol::ResultStatus::Rejected;
        pending.result.reason = protocol::RejectReason::WriteFailed;
        pending.applied = false;
      } else if (!ImplementsAnswer(pending.result)) {
        // The committed output of this tick does not implement the state the
        // request was applied to: an in-tick fault, revocation or fallback
        // superseded it, so the request is not confirmed.
        pending.result.status = protocol::ResultStatus::Rejected;
        pending.result.reason = protocol::RejectReason::InvalidTransition;
        pending.applied = false;
      }
    }
    // Only the confirmed answer of the staged request becomes the record that a
    // later replay repeats; answers that were never recorded leave it alone.
    if (pending.recorded && staged_record_.valid &&
        staged_record_.request_id == pending.result.request_id) {
      staged_record_.result = pending.result;
    }
    EmitResult(scope, pending.result);
  }
  pending_count_ = 0;

  // A provisional answer is never replayable and never survives its tick as
  // Applied: the record is published only here, after the write committed.
  if (staged_record_.valid) {
    request_record_ = staged_record_;
    staged_record_ = RequestRecord{};
  }
}

bool ExecutionFsm::ImplementsAnswer(
    const protocol::ExecutionResult &answer) const {
  return state_ == answer.execution_state &&
         output_action_ == answer.output_action && epoch_ == answer.epoch &&
         producer_id_ == answer.producer_id;
}

void ExecutionFsm::EmitResult(TickScope &scope,
                              const protocol::ExecutionResult &result) {
  if (scope.out->result_count >= kResultCapacity) {
    ++dropped_results_;
    return;
  }
  scope.out->results[scope.out->result_count++] = result;
}

void ExecutionFsm::EmitEvent(TickScope &scope, EventCode code,
                             protocol::ExecutionState from,
                             protocol::ExecutionState to,
                             protocol::RejectReason reject_reason,
                             protocol::FaultReason fault_reason,
                             protocol::StopReason stop_reason,
                             protocol::Sequence request_id) {
  if (scope.out->event_count >= kEventCapacity) {
    ++dropped_events_;
    return;
  }
  RuntimeEvent event;
  event.stamp_us = scope.now_us;
  event.tick = tick_;
  event.code = code;
  event.from = from;
  event.to = to;
  event.reject_reason = reject_reason;
  event.fault_reason = fault_reason;
  event.stop_reason = stop_reason;
  event.producer_id = producer_id_;
  event.epoch = epoch_;
  event.request_id = request_id;
  scope.out->events[scope.out->event_count++] = event;
}

void ExecutionFsm::EnterState(protocol::ExecutionState state,
                              TickScope &scope) {
  switch (state) {
    case protocol::ExecutionState::Boot:
      EnterBoot(scope);
      return;
    case protocol::ExecutionState::ZeroTorque:
      EnterZeroTorque(scope);
      return;
    case protocol::ExecutionState::Damping:
      EnterDamping(scope);
      return;
    case protocol::ExecutionState::Tracking:
      EnterTracking(scope);
      return;
    case protocol::ExecutionState::Fault:
      EnterFault(scope);
      return;
    case protocol::ExecutionState::Bench:
      EnterBench(scope);
      return;
  }
}

void ExecutionFsm::LeaveState(protocol::ExecutionState state,
                              TickScope &scope) {
  switch (state) {
    case protocol::ExecutionState::Boot:
      LeaveBoot(scope);
      return;
    case protocol::ExecutionState::ZeroTorque:
      LeaveZeroTorque(scope);
      return;
    case protocol::ExecutionState::Damping:
      LeaveDamping(scope);
      return;
    case protocol::ExecutionState::Tracking:
      LeaveTracking(scope);
      return;
    case protocol::ExecutionState::Fault:
      LeaveFault(scope);
      return;
    case protocol::ExecutionState::Bench:
      LeaveBench(scope);
      return;
  }
}

void ExecutionFsm::SetState(protocol::ExecutionState next, TickScope &scope,
                            EventCode code) {
  if (next == state_) {
    return;
  }
  const protocol::ExecutionState previous = state_;
  LeaveState(previous, scope);
  state_ = next;
  EnterState(next, scope);
  if (code != EventCode::None) {
    EmitEvent(scope, code, previous, next);
  }
}

hardware::TorqueOutput ExecutionFsm::ComputeStateOutput(TickScope &scope) {
  const protocol::ExecutionState before = state_;
  hardware::TorqueOutput output;
  switch (state_) {
    case protocol::ExecutionState::Boot:
      output = StepBoot(scope);
      break;
    case protocol::ExecutionState::ZeroTorque:
      output = StepZeroTorque(scope);
      break;
    case protocol::ExecutionState::Damping:
      output = StepDamping(scope);
      break;
    case protocol::ExecutionState::Tracking:
      output = StepTracking(scope);
      break;
    case protocol::ExecutionState::Fault:
      output = StepFault(scope);
      break;
    case protocol::ExecutionState::Bench:
      output = StepBench(scope);
      break;
  }
  if (state_ == protocol::ExecutionState::Fault &&
      before != protocol::ExecutionState::Fault) {
    // The step latched a fault: the output follows the fault rules instead.
    output = StepFault(scope);
  }
  return output;
}

hardware::TorqueOutput ExecutionFsm::ZeroTorqueOutput() const {
  hardware::TorqueOutput output;
  output.count = static_cast<std::uint32_t>(config_.joint_count());
  return output;
}

protocol::RejectReason ExecutionFsm::CheckStateAllows(
    protocol::ExecutionState state, protocol::Operation operation) const {
  switch (state) {
    case protocol::ExecutionState::Boot:
      return BootAllows(operation);
    case protocol::ExecutionState::ZeroTorque:
      return ZeroTorqueAllows(operation);
    case protocol::ExecutionState::Damping:
      return DampingAllows(operation);
    case protocol::ExecutionState::Tracking:
      return TrackingAllows(operation);
    case protocol::ExecutionState::Fault:
      return FaultAllows(operation);
    case protocol::ExecutionState::Bench:
      return BenchAllows(operation);
  }
  return protocol::RejectReason::InvalidTransition;
}

void ExecutionFsm::ClearMotion(TickScope &scope) {
  const bool authorized = gate_.authorized();
  gate_.Revoke();
  ClearExternalOwnership();
  producer_id_ = protocol::kNoId;
  if (authorized) {
    EmitEvent(scope, EventCode::AuthorizationRevoked, state_, state_);
  }
}

bool ExecutionFsm::RevokeMotion(TickScope &scope) {
  if (!AdvanceWatermark(scope)) {
    return false;
  }
  ClearMotion(scope);
  return true;
}

bool ExecutionFsm::AdvanceWatermark(TickScope &scope) {
  if (epoch_ == std::numeric_limits<protocol::Sequence>::max()) {
    const protocol::FaultReport report = MakeFaultReport(
        protocol::FaultReason::ProtocolExhausted,
        protocol::FaultCondition::ProtocolExhausted, scope.now_us, 0,
        "authorization epoch watermark exhausted");
    ObserveFault(scope, report.details[0]);
    LatchFault(scope, protocol::FaultReason::ProtocolExhausted,
               EventCode::ProtocolExhausted, report);
    return false;
  }
  ++epoch_;
  return true;
}

protocol::Id ExecutionFsm::GenerateSessionId() {
  protocol::Id id{};
  try {
    std::random_device &entropy = SessionEntropy();
    for (std::size_t attempt = 0; attempt < 4; ++attempt) {
      std::size_t index = 0;
      while (index < id.size()) {
        const std::random_device::result_type value = entropy();
        for (std::size_t byte = 0; byte < sizeof(value) && index < id.size();
             ++byte, ++index) {
          id[index] = static_cast<std::uint8_t>((value >> (8 * byte)) & 0xFFu);
        }
      }
      if (id != protocol::kNoId) {
        return id;
      }
    }
  } catch (const std::exception &) {
    // The session identity is mandatory: fall through to a non-zero value
    // instead of letting an entropy failure escape the control tick.
  }
  id = protocol::kNoId;
  id[protocol::kIdSize - 1] = 1;
  return id;
}

bool ExecutionFsm::LeaseValid(protocol::TimeUs now_us) const {
  return session_id_ != protocol::kNoId &&
         now_us - last_heartbeat_rx_us_ <= config_.timeouts.supervisor_us;
}

void ExecutionFsm::IssueSession(TickScope &scope,
                                const protocol::ExecutionRequest &request) {
  session_id_ = GenerateSessionId();
  session_supervisor_id_ = request.supervisor_id;
  last_heartbeat_rx_us_ = scope.now_us;
  last_heartbeat_seq_ = 0;
  heartbeat_seen_ = false;
  StartRequestRecord();
  protocol::ExecutionResult result = MakeResult(request, scope.now_us);
  result.status = protocol::ResultStatus::Applied;
  result.reason = protocol::RejectReason::None;
  acquire_record_.valid = true;
  acquire_record_.supervisor_id = request.supervisor_id;
  acquire_record_.request_id = request.request_id;
  acquire_record_.answered_tick = tick_;
  acquire_record_.result = result;
  // Issuing a session commands no torque, so its answer is complete the moment
  // the session exists: it is released without waiting for the write
  // confirmation of this tick, which is what keeps a lost handshake reply
  // retryable even when the send path is failing.
  EmitResult(scope, result);
  EmitEvent(scope, EventCode::SessionAcquired, state_, state_,
            protocol::RejectReason::None, protocol::FaultReason::None,
            protocol::StopReason::None, request.request_id);
}

void ExecutionFsm::ExpireSession(TickScope &scope) {
  if (session_id_ == protocol::kNoId) {
    return;
  }
  session_id_ = protocol::kNoId;
  session_supervisor_id_ = protocol::kNoId;
  last_heartbeat_rx_us_ = 0;
  last_heartbeat_seq_ = 0;
  heartbeat_seen_ = false;
  acquire_record_ = AcquireRecord{};
  StartRequestRecord();
  EmitEvent(scope, EventCode::SessionExpired, state_, state_);
  if (!RevokeMotion(scope)) {
    return;
  }
  if (state_ == protocol::ExecutionState::Tracking) {
    const protocol::ExecutionState previous = state_;
    SetState(protocol::ExecutionState::Damping, scope, EventCode::None);
    stop_reason_ = protocol::StopReason::SupervisorTimeout;
    EmitEvent(scope, EventCode::SupervisorTimeout, previous,
              protocol::ExecutionState::Damping, protocol::RejectReason::None,
              protocol::FaultReason::None,
              protocol::StopReason::SupervisorTimeout);
    return;
  }
  // Damping, ZeroTorque and a latched Fault stay where they are.
  stop_reason_ = state_ == protocol::ExecutionState::Fault
                     ? stop_reason_
                     : protocol::StopReason::SupervisorTimeout;
}

bool ExecutionFsm::CheckContinuity(
    TickScope &scope, const protocol::JointCommand &command) const {
  if (!config_.enforce_continuity) {
    return true;
  }
  const protocol::FeedbackSnapshot &feedback = *scope.feedback;
  const std::size_t joint_count = config_.joint_count();
  if (joint_count == 0 || joint_count > protocol::kMaxJoints ||
      feedback.count != joint_count || command.joints.count != joint_count) {
    return false;
  }
  for (std::size_t index = 0; index < joint_count; ++index) {
    if (!(std::fabs(command.joints.q[index] - feedback.joints[index].q) <=
          config_.continuity.position_delta[index])) {
      return false;
    }
    if (!(std::fabs(command.joints.dq[index] - feedback.joints[index].dq) <=
          config_.continuity.velocity_delta[index])) {
      return false;
    }
  }
  for (std::size_t index = 0; index < joint_count; ++index) {
    const double expected_new =
        RawTrackingTorque(command.joints, feedback, index);
    const double expected_old = ExpectedCurrentTorque(feedback, index);
    if (!(std::fabs(expected_new - expected_old) <=
          config_.continuity.torque_delta[index])) {
      return false;
    }
  }
  return true;
}

double ExecutionFsm::ExpectedCurrentTorque(
    const protocol::FeedbackSnapshot &feedback, std::size_t index) const {
  if (state_ == protocol::ExecutionState::Tracking && gate_.has_target()) {
    return RawTrackingTorque(gate_.current_target().joints, feedback, index);
  }
  if (state_ == protocol::ExecutionState::Damping) {
    return -config_.damping_kd[index] * feedback.joints[index].dq;
  }
  return 0.0;
}

// ---- Bench ----------------------------------------------------------------
//
// The latched maintenance state is terminal within the process. Entering it
// revokes motion and asks the backend to disable every configured axis once
// (Real physical drives, or the Sim backend's simulation-local latch); the tick
// then never writes a torque, zero or damping frame again. Read-only feedback,
// fault observations and the diagnosis of the per-axis evidence continue.

void ExecutionFsm::EnterBench(TickScope &scope) {
  static_cast<void>(scope);
  output_action_ = protocol::OutputAction::NoDriveOutput;
}

void ExecutionFsm::LeaveBench(TickScope &scope) { static_cast<void>(scope); }

hardware::TorqueOutput ExecutionFsm::StepBench(TickScope &scope) {
  static_cast<void>(scope);
  output_action_ = protocol::OutputAction::NoDriveOutput;
  // This output is never written; the caller skips the backend write in the
  // latched state.
  return ZeroTorqueOutput();
}

protocol::RejectReason ExecutionFsm::BenchAllows(
    protocol::Operation operation) const {
  switch (operation) {
    case protocol::Operation::AcquireSession:
      // Session bookkeeping carries no device action and keeps the diagnosis
      // addressable; every control, reset and re-enable operation below is
      // refused for the rest of the process.
      return protocol::RejectReason::None;
    case protocol::Operation::Damping:
    case protocol::Operation::ZeroTorque:
    case protocol::Operation::Tracking:
    case protocol::Operation::EnterExternal:
    case protocol::Operation::Reset:
    case protocol::Operation::EnterBench:
      return protocol::RejectReason::InvalidTransition;
  }
  return protocol::RejectReason::InvalidTransition;
}

}  // namespace irmv::runtime
