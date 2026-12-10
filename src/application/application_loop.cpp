#include "irmv/application/application_loop.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <limits>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <thread>
#include <vector>

#include "irmv/application/behavior_fsm.hpp"
#include "irmv/application/input_router.hpp"
#include "irmv/application/policy_session_record.hpp"
#include "irmv/application/robot_client.hpp"
#include "irmv/application/viewer_input.hpp"
#include "irmv/build_identity.hpp"
#include "irmv/configuration/application_config.hpp"
#include "irmv/configuration/joint_target_limits.hpp"
#include "irmv/policy/action.hpp"
#include "irmv/policy/inference.hpp"
#include "irmv/policy/observation.hpp"
#include "irmv/policy/onnx_model.hpp"
#include "irmv/protocol/external_source_catalog.hpp"
#include "irmv/protocol/validation.hpp"
#include "irmv/simulation/application_driver.hpp"
#include "irmv/telemetry/record_context.hpp"
#include "irmv/telemetry/velocity_record.hpp"
#include "irmv/transport/client_transport.hpp"
#include "irmv/transport/external_target_transport.hpp"

namespace irmv::application {

namespace {

using Clock = std::chrono::steady_clock;

// Bytes read from the terminal in one iteration, and how many reads one
// iteration performs: bounded so a stream nobody drains cannot starve the
// supervision checks, generous enough for a burst of keystrokes.
constexpr std::size_t kReadChunk = 64;
constexpr int kReadAttempts = 64;

// ---------------------------------------------------------------------------
// Names of the enumerations of the status line
// ---------------------------------------------------------------------------

const char *BehaviorName(BehaviorState state) {
  switch (state) {
    case BehaviorState::Starting:
      return "Starting";
    case BehaviorState::Standby:
      return "Standby";
    case BehaviorState::Damping:
      return "Damping";
    case BehaviorState::Initializing:
      return "Initializing";
    case BehaviorState::Ready:
      return "Ready";
    case BehaviorState::Locomotion:
      return "Locomotion";
    case BehaviorState::External:
      return "External";
    case BehaviorState::Fault:
      return "Fault";
    case BehaviorState::Bench:
      return "Bench";
  }
  return "Unknown";
}

const char *StateName(protocol::ExecutionState state) {
  switch (state) {
    case protocol::ExecutionState::Boot:
      return "Boot";
    case protocol::ExecutionState::ZeroTorque:
      return "ZeroTorque";
    case protocol::ExecutionState::Damping:
      return "Damping";
    case protocol::ExecutionState::Tracking:
      return "Tracking";
    case protocol::ExecutionState::Fault:
      return "Fault";
    case protocol::ExecutionState::Bench:
      return "Bench";
  }
  return "Unknown";
}

const char *OutputName(protocol::OutputAction action) {
  switch (action) {
    case protocol::OutputAction::ZeroTorque:
      return "ZeroTorque";
    case protocol::OutputAction::Damping:
      return "Damping";
    case protocol::OutputAction::Tracking:
      return "Tracking";
    case protocol::OutputAction::NoDriveOutput:
      return "NoDriveOutput";
  }
  return "Unknown";
}

const char *OperationName(protocol::Operation operation) {
  switch (operation) {
    case protocol::Operation::AcquireSession:
      return "AcquireSession";
    case protocol::Operation::Damping:
      return "Damping";
    case protocol::Operation::ZeroTorque:
      return "ZeroTorque";
    case protocol::Operation::Tracking:
      return "Tracking";
    case protocol::Operation::Reset:
      return "Reset";
    case protocol::Operation::EnterBench:
      return "EnterBench";
  }
  return "-";
}

// The upper layer's own latch. "-" while it holds none, so the display never
// reports a cause for a behaviour that is not Faulted.
const char *FaultCauseName(FaultCause cause) {
  switch (cause) {
    case FaultCause::None:
      return "-";
    case FaultCause::OperatorEmergencyStop:
      return "OperatorEmergencyStop";
    case FaultCause::RuntimeFault:
      return "RuntimeFault";
    case FaultCause::RuntimeUnreachable:
      return "RuntimeUnreachable";
    case FaultCause::RuntimeRestarted:
      return "RuntimeRestarted";
    case FaultCause::InitializationFailed:
      return "InitializationFailed";
    case FaultCause::RequestTimeout:
      return "RequestTimeout";
    case FaultCause::UnexpectedContext:
      return "UnexpectedContext";
  }
  return "-";
}

// The lower layer's own reason for leaving tracking, as the last trustworthy
// state reported it. "-" means it reported none (or is not known), never that a
// stop happened.
const char *StopReasonName(protocol::StopReason reason) {
  switch (reason) {
    case protocol::StopReason::None:
      return "-";
    case protocol::StopReason::Requested:
      return "Requested";
    case protocol::StopReason::CommandTimeout:
      return "CommandTimeout";
    case protocol::StopReason::SourceStateTimeout:
      return "SourceStateTimeout";
    case protocol::StopReason::SupervisorTimeout:
      return "SupervisorTimeout";
  }
  return "-";
}

const char *RejectName(protocol::RejectReason reason) {
  switch (reason) {
    case protocol::RejectReason::None:
      return "-";
    case protocol::RejectReason::VersionMismatch:
      return "VersionMismatch";
    case protocol::RejectReason::Malformed:
      return "Malformed";
    case protocol::RejectReason::WrongInstance:
      return "WrongInstance";
    case protocol::RejectReason::WrongSession:
      return "WrongSession";
    case protocol::RejectReason::SessionBusy:
      return "SessionBusy";
    case protocol::RejectReason::StaleRequest:
      return "StaleRequest";
    case protocol::RejectReason::RequestConflict:
      return "RequestConflict";
    case protocol::RejectReason::EpochMismatch:
      return "EpochMismatch";
    case protocol::RejectReason::InvalidTransition:
      return "InvalidTransition";
    case protocol::RejectReason::InvalidCommand:
      return "InvalidCommand";
    case protocol::RejectReason::StaleSource:
      return "StaleSource";
    case protocol::RejectReason::Discontinuity:
      return "Discontinuity";
    case protocol::RejectReason::RecoveryNotReady:
      return "RecoveryNotReady";
    case protocol::RejectReason::FaultMismatch:
      return "FaultMismatch";
    case protocol::RejectReason::WriteFailed:
      return "WriteFailed";
    case protocol::RejectReason::QueueFull:
      return "QueueFull";
  }
  return "-";
}

// ---------------------------------------------------------------------------
// The external target source
// ---------------------------------------------------------------------------

// Whether one selected source can support an EnterExternal activation at this
// instant. Presence in the catalog is not eligibility: the target must still
// describe this runtime's layout and size, and its source-state reference must
// name a state the runtime has published and still retains. Exact continuity
// and freshness of that referenced state remain the runtime's own checks.
bool ExternalSourceEligible(const configuration::ApplicationConfig &config,
                            const ClientView &view,
                            const protocol::ExternalSourceView &source,
                            protocol::TimeUs now_us) {
  if (!(view.state_known && view.state_fresh) ||
      view.state.execution_state != protocol::ExecutionState::Tracking) {
    return false;
  }
  const protocol::ExternalTarget &target = source.target;
  if (!protocol::IsValidExternalTarget(target)) {
    return false;
  }
  if (target.layout_id.View() != config.layout_id() ||
      target.joints.count != config.joint_count() ||
      !configuration::WithinJointTargetLimits(config.runtime, target.joints)) {
    return false;
  }
  if (target.source_state_seq == 0 ||
      target.source_state_seq > view.state.state_seq) {
    return false;
  }
  const auto lag = view.state.state_seq - target.source_state_seq;
  const auto newest_age = now_us - std::min(now_us, view.state.stamp_us);
  const auto max_age = config.runtime.timeouts.source_state_us;
  return lag < config.runtime.state_window_capacity && newest_age <= max_age &&
         lag <= (max_age - newest_age) / config.runtime.control_period_us;
}

struct SourceState {
  protocol::Sequence sequence{0};
  protocol::TimeUs stamp_us{0};
};

bool HasSimSource(const std::vector<SourceState> &states,
                  protocol::Sequence sequence, protocol::TimeUs logical_now,
                  protocol::TimeUs max_age) {
  if (states.empty()) return true;  // Real checks its published-state history.
  const SourceState &state = states[sequence % states.size()];
  return state.sequence == sequence && state.stamp_us <= logical_now &&
         logical_now - state.stamp_us <= max_age;
}

// One raw external target as the candidate proof of an EnterExternal request.
// The producer identity, raw source sequence, source state reference and
// producer stamp are carried unchanged; the runtime fills only the routing and
// authorization context from the request envelope.
void ExternalCandidateFrame(const protocol::ExternalSourceView &source,
                            protocol::JointCommand *frame) {
  const protocol::ExternalTarget &target = source.target;
  *frame = protocol::JointCommand{};
  frame->layout_id = target.layout_id;
  frame->producer_id = target.producer_id;
  frame->command_seq = target.sequence;
  frame->source_state_seq = target.source_state_seq;
  frame->stamp_us = target.stamp_us;
  frame->joints = target.joints;
}

// The lower-case hexadecimal rendering of one protocol identity. The operator
// compares these lines with the producer's own log and with the runtime's
// trace, both of which name the same bytes the same way.
std::array<char, 33> IdText(const protocol::Id &id) {
  static constexpr char kDigits[] = "0123456789abcdef";
  std::array<char, 33> text{};
  for (std::size_t index = 0; index < id.size(); ++index) {
    text[index * 2] = kDigits[id[index] >> 4];
    text[index * 2 + 1] = kDigits[id[index] & 0x0F];
  }
  return text;
}

// ---------------------------------------------------------------------------
// Clock and pacing
// ---------------------------------------------------------------------------

protocol::TimeUs MonotonicUs() {
  const auto elapsed = Clock::now().time_since_epoch();
  return static_cast<protocol::TimeUs>(
      std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count());
}

// The loop period: the shortest period the behaviour asks for, so neither a
// target nor a heartbeat can be late because the iteration was waiting for the
// other one. The configuration guarantees positive periods; the guard keeps a
// hand-written one from turning the loop into a spin.
protocol::TimeUs LoopPeriodUs(const configuration::ApplicationConfig &config) {
  const protocol::TimeUs target = config.supervision.target_period_us;
  const protocol::TimeUs heartbeat = config.supervision.heartbeat_period_us;
  const protocol::TimeUs period = target < heartbeat ? target : heartbeat;
  return period == 0 ? 1 : period;
}

// Reads everything the terminal has, bounded per iteration. Returns true when
// the input device is lost, which is an EOF or a terminal error and asks for
// the ordered exit - never for an emergency stop and never for a claim that the
// hardware stopped.
//
// Precondition: STDIN_FILENO is already O_NONBLOCK (main's terminal guard set
// it). That flag is what makes "nothing to read" return EAGAIN instead of
// waiting for a byte, so this read, the pacing poll at the end of the iteration
// and the supervision heartbeat stay independent of the typing hand.
// `gui_session` is true when a viewer input channel was handed to this
// simulation. A terminal that is absent (a run without a tty) is then only one
// source of two: its EOF retires the terminal without asking the application to
// exit, which is the same semantics a terminal-only run keeps unchanged.
bool ReadTerminal(InputRouter *router, std::array<char, kReadChunk> *buffer,
                  protocol::TimeUs now_us, bool gui_session) {
  for (int attempt = 0; attempt < kReadAttempts; ++attempt) {
    const ssize_t count = ::read(STDIN_FILENO, buffer->data(), buffer->size());
    if (count > 0) {
      for (ssize_t index = 0; index < count; ++index) {
        const char key = (*buffer)[static_cast<std::size_t>(index)];
        // A terminal byte stream carries presses; a release of a one-shot key
        // is the absence of a byte, which InputRouter's repeat guard already
        // treats as one event per press.
        static_cast<void>(router->OnKey(key, true, now_us));
      }
      continue;
    }
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      return false;
    }
    if (gui_session) {
      router->ReleaseAllVelocity();
    } else {
      router->OnInputLost();
    }
    return true;
  }
  return false;
}

// Bounded host slice for waits whose wake source is not a descriptor (a host
// stop request, or a phase that fails without a signal). Ready work always
// wakes a descriptor, so this only bounds cancellation latency and never adds a
// retry delay to a handoff.
constexpr protocol::TimeUs kHostWakeSliceUs = 10000;

int PollTimeoutMs(protocol::TimeUs timeout_us) {
  if (timeout_us == 0) return 0;
  const protocol::TimeUs ms = (timeout_us + 999) / 1000;
  return ms > static_cast<protocol::TimeUs>(std::numeric_limits<int>::max())
             ? std::numeric_limits<int>::max()
             : static_cast<int>(ms);
}

// Waits up to `timeout_us` for the next simulation-space progress: endpoint
// traffic, DDS simulation receipts, the policy response signal, terminal input,
// or a viewer frame. A site passes only the input descriptors it is about to
// read (or -1), and the caller still bounds the whole wait with its own
// deadline. Only the level-triggered notices are drained; the queues that carry
// the data are read by the caller's own condition checks. Every wait site
// checks its condition before calling this and after it returns.
void WaitSimulationProgress(simulation::ApplicationDriver *driver,
                            policy::InferenceWorker *worker, int terminal_fd,
                            int viewer_fd, protocol::TimeUs timeout_us) {
  struct pollfd descriptors[5] = {};
  nfds_t count = 0;
  const auto add = [&](int fd) {
    if (fd >= 0) descriptors[count++] = {fd, POLLIN, 0};
  };
  add(driver->WaitFd());
  add(driver->TransportWaitFd());
  add(worker->ResponseFd());
  add(terminal_fd);
  add(viewer_fd);
  const int ready = ::poll(descriptors, count, PollTimeoutMs(timeout_us));
  if (ready < 0 && errno == EINTR) {
    // Let the caller recheck its absolute host deadline and stop flags with a
    // recomputed budget instead of restarting the whole timeout here.
    return;
  }
  driver->DrainWait();
  worker->DrainResponseSignal();
}

// ---------------------------------------------------------------------------
// Transport adapter
// ---------------------------------------------------------------------------

// The three forwards of ClientSink to the transport, plus the one display fact
// the client does not expose: the operation of the request that was handed over
// last. irmv_transport must not depend on irmv_application, so ClientTransport
// cannot implement ClientSink itself, and the application executable is the
// only place that knows both.
class StageSink final : public ClientSink {
 public:
  explicit StageSink(transport::ClientTransport &transport,
                     simulation::ApplicationDriver *simulation = nullptr)
      : transport_(transport), simulation_(simulation) {}

  bool PublishRequest(const protocol::ExecutionRequest &request) override {
    // Recorded before the lane decides: the display shows the operation of the
    // request the client is waiting on, whether or not the transport could
    // queue that copy of it.
    last_operation_ = request.operation;
    have_operation_ = true;
    return simulation_ ? simulation_->PublishRequest(request)
                       : transport_.PublishRequest(request);
  }

  bool PublishCommand(const protocol::JointCommand &command) override {
    return simulation_ ? simulation_->PublishCommand(command)
                       : transport_.PublishCommand(command);
  }

  bool PublishHeartbeat(
      const protocol::SupervisorHeartbeat &heartbeat) override {
    return simulation_ ? simulation_->PublishHeartbeat(heartbeat)
                       : transport_.PublishHeartbeat(heartbeat);
  }

  const char *PendingOperation() const {
    return have_operation_ ? OperationName(last_operation_) : "-";
  }

 private:
  transport::ClientTransport &transport_;
  simulation::ApplicationDriver *simulation_;
  protocol::Operation last_operation_{protocol::Operation::AcquireSession};
  bool have_operation_{false};
};

// ---------------------------------------------------------------------------
// Status line
// ---------------------------------------------------------------------------

// One rendering of the status line. Every field is a name of a frozen
// enumeration, so the line is compared field by field and nothing on this path
// allocates.
struct StatusFields {
  const char *behavior{"Unknown"};
  const char *runtime{"Unknown"};
  const char *output{"Unknown"};
  const char *session{"none"};
  const char *pending{"-"};
  const char *reject{"-"};
  const char *fresh{"no"};
  const char *init{"-"};
  // The upper layer's latched cause and the lower layer's own stop reason:
  // without them an operator cannot tell an operator emergency stop from an
  // unreachable runtime, or a lower command timeout from a supervisor timeout.
  const char *cause{"-"};
  const char *stop{"-"};
  // The external mode of this iteration: "-" none, "refused" an attempt that
  // did not become a request, "pending" an EnterExternal on the wire, "owned"
  // the confirmed pinned source.
  const char *external{"-"};
  // The pinned identity, only while pending/owned.
  std::array<char, 96> external_context{};
  protocol::Id fault_runtime{};
  protocol::Sequence fault_id{0};
  std::uint32_t fault_reasons{0};
};

bool SameFields(const StatusFields &left, const StatusFields &right) {
  return std::strcmp(left.behavior, right.behavior) == 0 &&
         std::strcmp(left.runtime, right.runtime) == 0 &&
         std::strcmp(left.output, right.output) == 0 &&
         std::strcmp(left.session, right.session) == 0 &&
         std::strcmp(left.pending, right.pending) == 0 &&
         std::strcmp(left.reject, right.reject) == 0 &&
         std::strcmp(left.fresh, right.fresh) == 0 &&
         std::strcmp(left.init, right.init) == 0 &&
         std::strcmp(left.cause, right.cause) == 0 &&
         std::strcmp(left.stop, right.stop) == 0 &&
         std::strcmp(left.external, right.external) == 0 &&
         std::strcmp(left.external_context.data(),
                     right.external_context.data()) == 0 &&
         left.fault_runtime == right.fault_runtime &&
         left.fault_id == right.fault_id &&
         left.fault_reasons == right.fault_reasons;
}

void PrintStatus(const StatusFields &fields) {
  // Fault details are a latched set, not ordered by primary reason. Print
  // each distinct reported reason without implying a priority.
  std::array<char, 256> reasons{};
  std::size_t reason_length = 0;
  for (std::uint32_t code = 1; code < 32; ++code) {
    if (!(fields.fault_reasons & (std::uint32_t{1} << code))) continue;
    const char *name =
        protocol::FaultReasonName(static_cast<protocol::FaultReason>(code));
    const auto length = std::strlen(name);
    if (reason_length + length + 1 >= reasons.size()) break;
    if (reason_length != 0) reasons[reason_length++] = ',';
    std::memcpy(reasons.data() + reason_length, name, length);
    reason_length += length;
  }
  // Sized for the longest names of every field with room to spare; a line that
  // did not fit would be truncated, which the length clamp below turns into a
  // shorter line rather than an unterminated one.
  std::array<char, 640> line{};
  const int written = std::snprintf(
      line.data(), line.size(),
      "[application] behavior=%s runtime=%s output=%s session=%s pending=%s "
      "reject=%s fresh=%s init=%s cause=%s stop=%s external=%s context=%s "
      "fault=%s\n",
      fields.behavior, fields.runtime, fields.output, fields.session,
      fields.pending, fields.reject, fields.fresh, fields.init, fields.cause,
      fields.stop, fields.external,
      fields.external_context[0] != '\0' ? fields.external_context.data() : "-",
      reason_length != 0 ? reasons.data() : "-");
  if (written <= 0) {
    return;
  }
  const std::size_t length =
      std::min<std::size_t>(static_cast<std::size_t>(written), line.size() - 1);
  static_cast<void>(std::fwrite(line.data(), 1, length, stdout));
  // A harness reads the pipe while the process runs: nothing may sit in a
  // buffer until the exit.
  static_cast<void>(std::fflush(stdout));
}

const char *SessionField(const RobotClient &client, const ClientView &view) {
  if (view.session_owned) {
    return "owned";
  }
  if (view.session_lost || client.session_id() != protocol::kNoId) {
    return "lost";
  }
  return "none";
}

// The pending request of the display: the operation of the request the client
// is waiting on, and nothing while none is pending.
void PendingField(const RobotClient &client, const StageSink &sink,
                  StatusFields *fields) {
  fields->pending = client.request_pending() ? sink.PendingOperation() : "-";
}

// ---------------------------------------------------------------------------
// Startup and the supervision loop
// ---------------------------------------------------------------------------

int LoadConfiguration(const ApplicationOptions &options,
                      configuration::ApplicationConfig *config) {
  configuration::ConfigOverrides overrides;
  if (options.dds_domain) {
    overrides.dds_domain = *options.dds_domain;
  }
  try {
    *config =
        configuration::LoadApplicationConfig(options.config_path, overrides);
  } catch (const std::exception &error) {
    // No claim about hardware, a device or the lower process: the invocation,
    // the file or a field of it was refused, and the process leaves before the
    // transport - the first thing that touches DDS - is constructed.
    std::fprintf(stderr, "application: %s\n", error.what());
    return kExitStartupError;
  }
  return kExitOk;
}

}  // namespace

// The metadata of one application run's velocity directory. It is what makes
// the directory self-describing: the schema identity, the build revision, the
// two configuration digests, the clock the stamps are taken from, the sampling
// rate, the units of the three values, and the explicit model status. The model
// block never invents a name: a local run names the file name of the model that
// was actually loaded, while an external or sourceless run states that absence
// with a null name, and a local run without a loaded model says `unloaded`.
std::string BuildVelocityMetadata(
    const configuration::ApplicationConfig &config, LocomotionSource source,
    const policy::OnnxModel *model, const telemetry::RecordClockIdentity &clock,
    const std::string &clock_error, protocol::TimeUs loop_period_us,
    protocol::TimeUs sample_period_us) {
  using nlohmann::json;
  json metadata;
  metadata["schema"] = std::string(telemetry::kVelocitySchema);
  metadata["version"] = telemetry::kVelocitySchemaVersion;
  metadata["sdk_git_sha"] = std::string(irmv::SdkGitSha());
  metadata["build_manifest"] =
      nlohmann::json::parse(irmv::SdkBuildManifestJson());
  metadata["application_config_id"] = config.application_config_id;
  metadata["config_id"] = config.runtime_config_id();
  metadata["layout_id"] = config.layout_id();
  metadata["joint_count"] = config.joint_count();
  metadata["sample_hz"] = config.runtime.telemetry.recorder.sample_hz;
  // The application's own pacing, so a reader can see whether the sample
  // deadline or the nominal loop period determined the cadence. Neither is
  // guessed: both come from the configuration and the schedule in effect.
  metadata["loop_period_us"] = loop_period_us;
  metadata["sampling"] = {
      {"paced_by_deadline", loop_period_us > sample_period_us}};
  metadata["source"] = source == LocomotionSource::Local ? "local" : "none";
  metadata["clock"] = json::parse(telemetry::EncodeRecordClock(clock));
  if (!clock.available) {
    metadata["clock"]["diagnostic"] = clock_error;
  }
  if (config.runtime.simulation)
    metadata["simulation"] = nlohmann::json::parse(
        telemetry::SimulationRecordMetadata(config.runtime));
  metadata["units"] = {
      {"forward", "m_s"}, {"lateral", "m_s"}, {"yaw", "rad_s"}, {"time", "us"}};
  json model_info;
  if (source == LocomotionSource::Local && model != nullptr) {
    model_info["status"] = "loaded";
    model_info["name"] =
        std::filesystem::path(config.policy.model_path).filename().string();
    model_info["path"] = config.policy.model_path.string();
    model_info["sha256"] = model->sha256();
    model_info["contract_sha256"] = model->contract_sha256();
  } else {
    // A sourceless run loaded no model. The external behaviour is requested at
    // runtime and is not a configured policy source, so this metadata names the
    // local policy of the run and never invents a model for an external
    // session.
    model_info["status"] = source == LocomotionSource::Local
                               ? "unloaded"
                               : metadata["source"].get<std::string>();
    model_info["name"] = nullptr;
    model_info["path"] = nullptr;
    model_info["sha256"] = nullptr;
    model_info["contract_sha256"] = nullptr;
  }
  metadata["model"] = std::move(model_info);
  metadata["row"] =
      "one due body-velocity intent sample: the values the application held, "
      "the runtime/session identity and latest state sequence in force, and "
      "the "
      "declared business-clock stamp; missed deadlines are not replayed";
  return metadata.dump(1);
}

// One line of the session sidecar, written the moment a context is confirmed -
// the point at which the model or producer, the gains and the identity the
// runtime granted are known. An external session only reports gains when the
// candidate frame can be matched to the committed state.
void RecordPolicySession(application::PolicySessionRecorder *recorder,
                         bool external, const RobotClient &client,
                         const BehaviorFsm &fsm,
                         const policy::ResolvedGains &resolved_gains,
                         const policy::OnnxModel *model,
                         const configuration::ApplicationConfig &config,
                         const protocol::JointCommand &first_frame,
                         protocol::TimeUs logical_us) {
  if (recorder == nullptr) {
    return;
  }
  application::PolicySessionEvent event;
  event.runtime_id = client.runtime_id();
  event.session_id = client.session_id();
  event.epoch = external ? fsm.external_epoch() : fsm.locomotion_epoch();
  event.external = external;
  if (event.external) {
    event.producer_process_id = fsm.external_producer();
    if (first_frame.command_seq != 0) {
      application::FillFrameGains(first_frame, config.joint_names(),
                                  &event.gains);
    }
  } else if (model != nullptr) {
    // The name is the file name of the model path that was actually loaded -
    // never a title invented for the run and never derived from the digest.
    event.model_name =
        std::filesystem::path(config.policy.model_path).filename().string();
    event.model_sha256 = model->sha256();
    event.model_path = config.policy.model_path;
    event.model_input = model->contract().input.name;
    event.model_output = model->contract().output.name;
    event.contract_sha256 = model->contract_sha256();
    application::FillGainOverrides(resolved_gains, &event.gains);
  }
  if (!recorder->TryRecord(event, logical_us)) {
    std::fprintf(stderr, "application: session record dropped\n");
    std::fflush(stderr);
  }
}

int RunApplication(const ApplicationOptions &options,
                   const std::atomic<bool> &stop_requested) {
  configuration::ApplicationConfig config;
  const int load_error = LoadConfiguration(options, &config);
  if (load_error != kExitOk) {
    return load_error;
  }

  // The source of this run is decided before the transport exists: what the
  // operator asked for, or - with no explicit request - the local model this
  // configuration carries. A deployment that configures no model therefore runs
  // without a locomotion source, exactly as it did before this phase, instead
  // of refusing to start. The effective source also decides whether the Real
  // IMU requirement applies: a configuration may carry a model for a later
  // run while this one explicitly selects none/external and never loads it.
  const LocomotionSource source = options.locomotion_source.value_or(
      config.policy.model_path.empty() ? LocomotionSource::None
                                       : LocomotionSource::Local);
  try {
    configuration::ValidateRealLocomotionImu(
        config, source == LocomotionSource::Local ? "local" : "none");
  } catch (const std::exception &error) {
    std::fprintf(stderr, "application: %s\n", error.what());
    return kExitStartupError;
  }

  // The transport is the first thing of this process that touches DDS, and
  // after this point every decision of the loop is a decision about a live
  // link.
  std::optional<simulation::EndpointConfig> simulation_config;
  std::unique_ptr<simulation::SimulationClock> simulation_clock;
  if (config.runtime.backend == "sim") {
    try {
      simulation_config = simulation::LoadBootstrap(
          config.runtime, simulation::Role::Application,
          config.application_config_id);
      simulation_clock = std::make_unique<simulation::SimulationClock>(
          simulation_config->run_id, config.runtime.control_period_us);
    } catch (const std::exception &error) {
      std::fprintf(stderr, "application: simulation startup: %s\n",
                   error.what());
      return kExitStartupError;
    }
  }

  // The local policy source: its model, the gains its frames are sent with and
  // the worker that runs it. Everything that could refuse the model is decided
  // before the transport exists, so a deployment that cannot run its policy
  // never depends on DDS success and never starts supervising a link.
  std::shared_ptr<policy::OnnxModel> model;
  std::unique_ptr<policy::InferenceWorker> worker;
  policy::ResolvedGains gains;
  if (source == LocomotionSource::Local) {
    if (config.policy.model_path.empty()) {
      std::fprintf(stderr,
                   "application: the local locomotion source needs "
                   "application.policy.model_path\n");
      return kExitStartupError;
    }
    try {
      model = policy::OnnxModel::Load(config.policy.model_path,
                                      config.joint_names());
    } catch (const std::exception &error) {
      std::fprintf(stderr, "application: %s\n", error.what());
      return kExitStartupError;
    }
    if (!policy::CoversEveryJoint(model->contract(), config.joint_count())) {
      std::fprintf(stderr,
                   "application: the policy commands %zu joints but the "
                   "deployment has %zu\n",
                   model->contract().action.joints.size(),
                   config.joint_count());
      return kExitStartupError;
    }
    if (model->contract().policy_period_us >
        config.policy.inference_timeout_us) {
      // The deadline has to leave room for at least one policy step, or every
      // step of the model would be latched as a failure before it could finish.
      std::fprintf(
          stderr,
          "application: application.policy.inference_timeout_us (%llu) "
          "is below the model's policy period (%llu)\n",
          static_cast<unsigned long long>(config.policy.inference_timeout_us),
          static_cast<unsigned long long>(model->contract().policy_period_us));
      return kExitStartupError;
    }
    if (!policy::ResolveGains(model->contract(), model->mapping(),
                              config.joint_names(), config.policy,
                              model->sha256(), &gains)) {
      std::fprintf(stderr,
                   "application: the model's gains cannot be applied to this "
                   "deployment\n");
      return kExitStartupError;
    }
    worker = std::make_unique<policy::InferenceWorker>(
        model, simulation_clock != nullptr);
    std::printf(
        "[application] policy=%s sha256=%s joints=%zu period_us=%llu "
        "timeout_us=%llu overrides=%u\n",
        config.policy.model_path.c_str(), model->sha256().c_str(),
        model->contract().action.joints.size(),
        static_cast<unsigned long long>(model->contract().policy_period_us),
        static_cast<unsigned long long>(config.policy.inference_timeout_us),
        gains.override_count);
    for (std::uint32_t index = 0; index < gains.override_count; ++index) {
      const policy::GainOverride &record = gains.overrides[index];
      std::printf(
          "[application] override joint=%.*s kp=%s %.6f->%.6f "
          "kd=%s %.6f->%.6f\n",
          static_cast<int>(record.joint.View().size()),
          record.joint.View().data(), record.kp_overridden ? "yes" : "no",
          record.model_kp, record.applied_kp,
          record.kd_overridden ? "yes" : "no", record.model_kd,
          record.applied_kd);
    }
    std::fflush(stdout);
  }
  // A simulation policy is checked before DDS exists: its source and period
  // are properties of the loaded model and the configured clock, not of a live
  // link. A rejected run therefore names the offending input even when the DDS
  // interface it was also given cannot start.
  if (simulation_clock) {
    try {
      configuration::ValidateSimulationPolicy(
          config, source == LocomotionSource::Local ? "local" : "none",
          model ? model->contract().policy_period_us : 0);
    } catch (const std::exception &error) {
      std::fprintf(stderr, "application: %s\n", error.what());
      return kExitStartupError;
    }
  }
  transport::ClientTransport transport(config);
  std::unique_ptr<simulation::ApplicationDriver> simulation_driver;
  if (simulation_clock) {
    if (!transport.ConfigureSimulation(*simulation_clock))
      return kExitStartupError;
    simulation_driver = std::make_unique<simulation::ApplicationDriver>(
        *simulation_config, *simulation_clock, transport);
  }
  if (simulation_driver && worker) {
    try {
      if (worker->ResponseFd() < 0)
        throw std::runtime_error(
            "simulation policy response signal unavailable");
      // Warm the actual session under the startup host deadline before Hello.
      // The worker runs on its own thread and the configured simulation
      // endpoints already exist, so this wait needs no started DDS link; only
      // the coordinator handshake below waits for the transport.
      policy::PolicyRequest warmup;
      warmup.observation.count = model->contract().observation.dimension;
      worker->Submit(warmup);
      policy::PolicyResponse warmed;
      const auto end = simulation::DriverHostUs() +
                       config.runtime.simulation->host_startup_timeout_us;
      while (!worker->TryTake(&warmed)) {
        if (worker->ResponseWakeFailed())
          throw std::runtime_error("simulation policy response wake failed");
        const auto now = simulation::DriverHostUs();
        if (stop_requested.load() || now >= end)
          throw std::runtime_error(
              "simulation model warmup cancelled or timed out");
        // Startup has no input read of its own: the wait stays bounded to the
        // host slice and does not park on a descriptor it would not drain.
        WaitSimulationProgress(simulation_driver.get(), worker.get(), -1, -1,
                               std::min(end - now, kHostWakeSliceUs));
      }
      if (!warmed.ok)
        throw std::runtime_error("simulation model warmup failed");
    } catch (const std::exception &error) {
      std::fprintf(stderr, "application: simulation policy/startup: %s\n",
                   error.what());
      return kExitStartupError;
    }
  }
  try {
    transport.Start();
  } catch (const std::exception &error) {
    std::fprintf(stderr, "application: transport start failed: %s\n",
                 error.what());
    return kExitStartupError;
  }

  // The identity, the client, the behaviour and the input router, in that
  // order: the client is the only writer of the protocol, the behaviour is the
  // only decision maker, and the router is the only reader of the keyboard.
  StageSink sink(transport, simulation_driver.get());
  RobotClient client(sink, config, MakeSupervisorId());
  BehaviorFsm fsm(config, client, source);
  InputRouter router(config);
  // The viewer channel belongs to a simulation run only. A terminal-only run
  // never constructs it, and a non-simulation deployment ignores the flag: it
  // did not launch a viewer and gains no input source it cannot own.
  const bool gui_session =
      simulation_driver != nullptr && options.viewer_input_fd.has_value();
  std::optional<ViewerInput> viewer_input;
  if (gui_session) {
    viewer_input.emplace(*options.viewer_input_fd, config, MonotonicUs());
    if (!viewer_input->usable()) {
      std::fprintf(stderr,
                   "application: viewer input fd %d is unusable; continuing "
                   "without viewer input\n",
                   *options.viewer_input_fd);
      std::fflush(stderr);
    }
  }
  // A held viewer intent takes precedence as a whole. A focused but idle
  // viewer must not mask terminal movement, and the sources never mix axes.
  const auto effective_intent = [&router,
                                 &viewer_input]() -> const VelocityIntent & {
    if (viewer_input && viewer_input->active() &&
        viewer_input->velocity_intent().active) {
      return viewer_input->velocity_intent();
    }
    return router.velocity_intent();
  };

  // The coordinator handshake stays ordered after the warmed worker and the
  // started transport; only the validation and warmup above moved ahead of DDS.
  if (simulation_driver) {
    try {
      simulation_driver->Start();
    } catch (const std::exception &error) {
      std::fprintf(stderr, "application: simulation policy/startup: %s\n",
                   error.what());
      return kExitStartupError;
    }
  }
  // The independent external target feed is read by every run: a producer may
  // start long after this process, and the operator requests its source with
  // the external key from Ready. Reading the feed grants nothing - the runtime
  // authorizes the selected identity through EnterExternal. A feed that cannot
  // be opened is reported and costs only the external mode; the local and
  // sourceless paths keep supervising as before.
  std::unique_ptr<transport::ExternalTargetTransport> external_transport;
  try {
    external_transport =
        std::make_unique<transport::ExternalTargetTransport>(config);
    external_transport->Start();
    std::printf("[application] external_feed=ready topic=%.*s\n",
                static_cast<int>(protocol::kExternalTargetTopic.name.size()),
                protocol::kExternalTargetTopic.name.data());
  } catch (const std::exception &error) {
    std::fprintf(stderr, "application: external feed unavailable: %s\n",
                 error.what());
    external_transport.reset();
    external_transport = nullptr;
  }
  std::fflush(stdout);
  if (source == LocomotionSource::None) {
    std::printf("[application] policy=none source=none\n");
    std::fflush(stdout);
  }

  // The application's own recording. The velocity recorder comes first: it
  // owns the `app_run_*` directory and the independent sample stream, and the
  // policy session sidecar is written beside it in that same directory so two
  // applications can never share one sessions file. Recording is best-effort:
  // a run it cannot record still supervises the link, and the failure is
  // reported instead of turning into a startup error.
  const protocol::TimeUs period_us = LoopPeriodUs(config);
  telemetry::SampleSchedule velocity_schedule(
      config.runtime.telemetry.recorder.sample_hz);
  std::unique_ptr<telemetry::VelocityRecorder> velocity_recorder;
  std::unique_ptr<application::PolicySessionRecorder> session_recorder;
  std::uint64_t velocity_sample_seq = 0;

  if (config.runtime.telemetry.recorder.enabled) {
    telemetry::RecordClockIdentity record_clock;
    std::string record_clock_error;
    if (!telemetry::LoadRecordClockIdentity(&record_clock,
                                            &record_clock_error)) {
      // The run may still be saved, but it cannot be merged automatically with
      // another process's stamps: an identity is what proves both share a boot.
      std::fprintf(stderr,
                   "application: velocity record clock identity unavailable: "
                   "%s\n",
                   record_clock_error.c_str());
      std::fflush(stderr);
    }
    if (simulation_config)
      record_clock = telemetry::SimulationRecordClock(
          simulation_config->run_id, config.runtime.simulation->physics_dt_us,
          config.runtime.control_period_us);
    if (!velocity_schedule.Enabled()) {
      std::fprintf(stderr,
                   "application: velocity record unavailable: sample_hz %u "
                   "is not representable\n",
                   config.runtime.telemetry.recorder.sample_hz);
      std::fflush(stderr);
    } else if (!CanServeSampleRate(period_us, velocity_schedule.PeriodUs())) {
      // The poll floor cannot wake the loop once per sample period; recording
      // slower than the metadata would claim is refused rather than faked.
      std::fprintf(stderr,
                   "application: velocity record unavailable: loop period "
                   "%llu us cannot serve %u Hz\n",
                   static_cast<unsigned long long>(period_us),
                   config.runtime.telemetry.recorder.sample_hz);
      std::fflush(stderr);
    } else {
      if (period_us > velocity_schedule.PeriodUs()) {
        // The loop's nominal period is longer than the sample period; the wait
        // cap below is what wakes it once per sample instead of leaving the
        // stream short of the configured rate.
        std::printf(
            "[application] velocity record sample_hz=%u loop_period_us=%llu "
            "paced_by_sample_deadline=yes\n",
            config.runtime.telemetry.recorder.sample_hz,
            static_cast<unsigned long long>(period_us));
        std::fflush(stdout);
      }
      velocity_recorder = std::make_unique<telemetry::VelocityRecorder>();
      telemetry::LiveTelemetryOptions live_telemetry;
      if (const char *socket = std::getenv("IRMV_WEB_TELEMETRY_SOCKET");
          socket != nullptr && *socket != '\0') {
        live_telemetry.socket_path = socket;
      }
      std::string error;
      if (!velocity_recorder->Start(
              config.runtime.telemetry.recorder,
              BuildVelocityMetadata(config, source, model.get(), record_clock,
                                    record_clock_error, period_us,
                                    velocity_schedule.PeriodUs()),
              &error, live_telemetry)) {
        std::fprintf(stderr, "application: velocity record unavailable: %s\n",
                     error.c_str());
        std::fflush(stderr);
        velocity_recorder.reset();
      }
    }
    if (velocity_recorder) {
      // The sidecar lands in this run's own directory, not the shared recorder
      // base: two applications writing the same file would merge their
      // sessions into one stream no identity could separate.
      session_recorder = std::make_unique<application::PolicySessionRecorder>(
          velocity_recorder->run_directory().string());
      if (!session_recorder->started()) {
        std::fprintf(stderr, "application: session record unavailable: %s\n",
                     session_recorder->error().c_str());
        std::fflush(stderr);
      }
    } else {
      std::fprintf(stderr,
                   "application: session record unavailable: the application "
                   "run directory was not created\n");
      std::fflush(stderr);
    }
  }

  // The local source's own state across iterations: the authorization
  // generation that drops a result of a withdrawn stop, the previous arming
  // (so the transition out of it can be detected), whether a result is on its
  // way, and the raw action the observation carries.
  std::uint64_t generation = 0;
  simulation::InferencePhase inference_phase;
  bool armed_previously = false;
  bool result_outstanding = false;
  bool submitted_once = false;
  bool simulation_inference_wait_reported = false;
  protocol::TimeUs last_submit_us = 0;
  std::array<float, protocol::kMaxJoints> last_action{};

  // The external source's own state across iterations. The catalog exists once
  // the runtime instance this client is bound to is known, and is rebuilt for a
  // new instance: targets are only eligible for the instance they name. The
  // drain buffer is fixed and reused; no iteration allocates for the feed.
  std::optional<protocol::ExternalSourceCatalog> external_catalog;
  std::array<transport::ExternalTargetSample,
             protocol::kExternalTargetDdsCapacity>
      external_samples{};
  // The freshness window of the raw feed is the runtime's own command deadline:
  // an older sample could not be adopted by the runtime either, so selecting it
  // would only produce a refusal. Source-state usability is the runtime's exact
  // check; the application only rejects a reference it already knows is stale.
  const protocol::TimeUs external_freshness_us =
      config.runtime.timeouts.command_us;
  // Sim seals exact source-state references. Allocate the ring once.
  std::vector<SourceState> sim_source_states(
      simulation_driver && external_transport
          ? config.runtime.state_window_capacity
          : 0);
  protocol::Sequence staged_external_epoch = 0;
  protocol::Sequence staged_external_sequence = 0;
  // The locomotion context the previous iteration observed, for either source:
  // the session record is written on the transition into one.
  bool locomotion_previously = false;
  bool external_previously = false;

  std::array<char, kReadChunk> bytes{};

  StatusFields last{};
  bool have_status = false;
  // The terminal retired (EOF/error) and is no longer polled. In a
  // terminal-only run that also asked the router for the ordered exit; in a GUI
  // session it is just one of two sources going quiet.
  bool terminal_closed = false;

  // The loop's own pacing, counted the way the runtime counts its ticks: an
  // iteration is an overrun when it started more than two loop periods after
  // the one before it, and the worst gap is what tells an operator whether the
  // process kept its schedule. The runtime prints the same numbers in its
  // shutdown line; without them on this side, a supervision stall can only be
  // guessed at from a lease that expired.
  std::uint64_t iterations = 0;
  std::uint64_t overruns = 0;
  protocol::TimeUs worst_gap_us = 0;
  protocol::TimeUs previous_start_us = 0;
  // The two halves of the transport as this thread sees them: draining the
  // inbound lanes, and the sends the behaviour asked for. They are measured
  // apart from the loop's own gap because a stall of either one is a stall of
  // the process, and the runtime's supervision deadline does not care which of
  // them it was - while an operator deciding what to fix does.
  protocol::TimeUs worst_rx_us = 0;
  protocol::TimeUs worst_tx_us = 0;

  auto owner_shutdown = [&]() -> std::optional<int> {
    if (!simulation_driver) return std::nullopt;
    simulation_driver->Poll();
    if (!simulation_driver->OwnerShutdown()) return std::nullopt;
    ++generation;
    inference_phase.Cancel();
    result_outstanding = submitted_once = false;
    const auto end = simulation::DriverHostUs() +
                     config.runtime.simulation->host_phase_timeout_us;
    while (!simulation_driver->OwnerStopCommitted()) {
      const auto now = simulation::DriverHostUs();
      if (simulation_driver->Failed() || now >= end) return kExitStopUnknown;
      simulation_driver->Poll();
      if (simulation_driver->OwnerStopCommitted()) break;
      simulation_driver->WaitForProgress(std::min(end - now, kHostWakeSliceUs));
    }
    // The authenticated owner attests accepted ZeroTorque AND engine close.
    // This completion never clears an existing upper fault.
    const bool healthy = fsm.fault_cause() == FaultCause::None;
    std::fprintf(stderr, "application: owner stop=confirmed fault=%s\n",
                 FaultCauseName(fsm.fault_cause()));
    return healthy ? kExitOk : kExitStopUnknown;
  };

  while (true) {
    if (simulation_driver) {
      // A sourceless run has no policy worker: there is no response signal to
      // judge, and no wake failure that could belong to it.
      if (worker && worker->ResponseWakeFailed()) {
        std::fprintf(stderr, "application: simulation policy wake failed\n");
        return kExitStopUnknown;
      }
      simulation::StepPermit permit;
      if (stop_requested.load() && !simulation_driver->CancelRelease())
        return kExitStopUnknown;
      while (!simulation_driver->TakePermit(&permit)) {
        if (auto code = owner_shutdown()) return *code;
        if (stop_requested.load() && !simulation_driver->CancelRelease())
          return kExitStopUnknown;
        if (simulation_driver->Failed()) {
          std::fprintf(stderr,
                       "application: simulation stopped-unproven: coordinator "
                       "unavailable\n");
          return kExitStopUnknown;
        }
        simulation_driver->WaitForProgress(kHostWakeSliceUs);
      }
    }
    // Business instants use committed logical time in simulation and host
    // monotonic time otherwise. Receive stamps use that same business domain;
    // host time separately bounds waits, cancellation and display cadence.
    const protocol::TimeUs input_now =
        simulation_clock ? simulation_clock->NowUs() : MonotonicUs();

    // (1) The input sources. A read that would block is not the loop's pacing:
    // the poll at the end of the iteration is, so no source can stall the
    // heartbeat. The viewer's lease is host-monotonic even when the terminal
    // stamps use the simulation clock.
    if (!terminal_closed) {
      terminal_closed = ReadTerminal(&router, &bytes, input_now, gui_session);
    }
    if (viewer_input) {
      viewer_input->Poll(&router, input_now, MonotonicUs());
    }

    // (2) Everything the transport thread received since the last iteration.
    const transport::ClientEvents &events = simulation_driver
                                                ? simulation_driver->Events()
                                                : transport.TakeEvents();
    protocol::TimeUs newest_rx_us = 0;
    for (std::size_t index = 0; index < events.result_count; ++index) {
      client.ObserveResult(events.results[index].value,
                           events.results[index].rx_us);
      if (events.results[index].rx_us > newest_rx_us) {
        newest_rx_us = events.results[index].rx_us;
      }
    }
    if (events.has_state) {
      client.ObserveState(events.state, events.state_rx_us);
      if (events.state_rx_us > newest_rx_us) {
        newest_rx_us = events.state_rx_us;
      }
    }
    // Only ordinary runtime shares a clock with the raw feed. Do not move a
    // simulation phase's logical decision instant to a host timestamp.
    std::size_t external_sample_count = 0;
    bool external_discovery_incomplete = false;
    if (external_transport) {
      const transport::ExternalTargetBatch batch =
          external_transport->TakeSamples(external_samples.data(),
                                          external_samples.size());
      external_sample_count = batch.count;
      external_discovery_incomplete = batch.discovery_incomplete;
      if (!simulation_clock) {
        for (std::size_t index = 0; index < external_sample_count; ++index) {
          newest_rx_us =
              std::max(newest_rx_us, external_samples[index].received_us);
        }
      }
    }
    const protocol::TimeUs decision_now = DecisionInstant(
        simulation_clock ? simulation_clock->NowUs() : MonotonicUs(),
        newest_rx_us);
    const protocol::TimeUs external_host_now =
        simulation_clock && external_transport ? MonotonicUs() : decision_now;
    // The catalog is bound to the runtime instance the client talks to; a new
    // instance starts from an empty cache. It is created after the client
    // observed this iteration's state, so a first sample can already be
    // offered for the instance it names.
    if (external_transport) {
      if (client.runtime_id() == protocol::kNoId) {
        external_catalog.reset();
      } else if (!external_catalog ||
                 external_catalog->runtime_id() != client.runtime_id()) {
        protocol::Text64 layout;
        static_cast<void>(layout.Assign(config.layout_id()));
        external_catalog.emplace(client.runtime_id(), layout,
                                 external_freshness_us);
      }
      if (external_catalog) {
        if (external_discovery_incomplete) {
          external_catalog->MarkDiscoveryIncomplete(external_host_now);
        }
        for (std::size_t index = 0; index < external_sample_count; ++index) {
          static_cast<void>(
              external_catalog->Offer(external_samples[index].target,
                                      external_samples[index].received_us));
        }
        external_catalog->Reap(external_host_now);
      }
    }
    ++iterations;
    if (previous_start_us != 0) {
      const protocol::TimeUs gap =
          (simulation_driver ? MonotonicUs() : decision_now) -
          previous_start_us;
      if (gap > worst_gap_us) {
        worst_gap_us = gap;
      }
      // An overrun is an iteration that skipped at least one whole turn of the
      // loop: the wait that paces it is one period long, so a gap of one period
      // is the cadence itself and not a late iteration.
      if (gap > 2 * period_us) {
        ++overruns;
      }
    }
    previous_start_us = simulation_driver ? MonotonicUs() : decision_now;
    router.Tick(decision_now);

    // (3) Exactly one poll per iteration: the outcome it reports is edge
    // triggered, and the behaviour consumes the serial of this poll for its
    // own outcome handling.
    const protocol::TimeUs poll_start_us = MonotonicUs();
    const ClientView view = client.Poll(decision_now);
    if (!sim_source_states.empty() && view.state_known && view.state_fresh) {
      const auto sequence = view.state.state_seq;
      sim_source_states[sequence % sim_source_states.size()] = {
          sequence, view.state.stamp_us};
    }
    const auto eligible_source = [&](const protocol::ExternalSourceView &item) {
      return ExternalSourceEligible(config, view, item, decision_now) &&
             HasSimSource(sim_source_states, item.target.source_state_seq,
                          decision_now,
                          config.runtime.timeouts.source_state_us);
    };
    const protocol::TimeUs poll_us = MonotonicUs() - poll_start_us;
    if (poll_us > worst_rx_us) {
      worst_rx_us = poll_us;
    }

    // The signal is not a keystroke and never a control path of its own: it
    // asks for the same ordered exit the exit key does.
    if (stop_requested.load(std::memory_order_relaxed)) {
      fsm.RequestExit(decision_now);
    }

    // (4) One Step per input event, then one final Step that does the periodic
    // work, and (5) the sends each Step asked for. The sends happen per Step
    // because a Step's target belongs to the iteration that produced it.
    BehaviorStep behavior{};
    bool initialization_refused = false;
    bool external_refused = false;
    protocol::TimeUs sends_us = 0;
    for (;;) {
      const InputEvent event = router.TakeEvent();
      if (event == InputEvent::StartLocomotion &&
          source == LocomotionSource::None) {
        // A sourceless deployment has no first frame to arm: the press is an
        // explicit refusal the operator can see, once per press, rather than a
        // silent no-op. It is a display fact, never a fault, and it selects or
        // releases nothing of the independent external mode.
        std::printf("[application] locomotion=unavailable reason=no-policy\n");
        std::fflush(stdout);
      }
      if (event == InputEvent::StartExternal) {
        // Selection happens at the press, on the sources visible at this
        // decision instant: zero or more than one is a refusal of this attempt,
        // and a unique source is offered as the one candidate the behaviour may
        // propose. Nothing is armed in the background and no stale candidate
        // survives to the next press.
        fsm.DropExternalCandidate();
        if (external_catalog) {
          const protocol::ExternalSelection selection =
              external_catalog->Select(external_host_now, eligible_source);
          if (selection.kind == protocol::ExternalSelectionKind::Unique) {
            protocol::JointCommand candidate;
            ExternalCandidateFrame(selection.source, &candidate);
            if (simulation_clock) candidate.stamp_us = decision_now;
            fsm.OfferExternalCandidate(candidate, decision_now);
          }
        }
      }
      behavior =
          fsm.Step(decision_now, event, view, simulation_driver != nullptr);
      if (behavior.initialization_refused) {
        initialization_refused = true;
      }
      if (behavior.external_refused) {
        external_refused = true;
      }
      if (event == InputEvent::StartExternal) {
        // An attempt that the state or the presence of another request did not
        // consume must not become a candidate for a later press.
        fsm.DropExternalCandidate();
      }
      if (behavior.send_command) {
        const protocol::TimeUs send_start_us = MonotonicUs();
        static_cast<void>(client.SendCommand(&behavior.command, decision_now));
        sends_us += MonotonicUs() - send_start_us;
      }
      if (behavior.send_heartbeat) {
        const protocol::TimeUs send_start_us = MonotonicUs();
        static_cast<void>(client.SendHeartbeat(decision_now));
        sends_us += MonotonicUs() - send_start_us;
      }
      if (behavior.exit_ready || event == InputEvent::None) {
        break;
      }
    }
    // A phase admits at most one unseen raw target from the confirmed owner.
    // No new sample is not an error; it does not refresh runtime's watchdog.
    if (simulation_driver && external_catalog && fsm.external_owned() &&
        behavior.state == BehaviorState::External) {
      const auto epoch = fsm.external_epoch();
      if (epoch != staged_external_epoch) {
        staged_external_epoch = epoch;
        staged_external_sequence = fsm.external_first_command_seq();
      }
      protocol::ExternalSourceView sample;
      if (external_catalog->LatestFor(fsm.external_producer(),
                                      external_host_now, &sample) &&
          sample.target.sequence > staged_external_sequence &&
          eligible_source(sample)) {
        protocol::JointCommand command;
        ExternalCandidateFrame(sample, &command);
        command.epoch = epoch;
        if (!client.SendCommand(&command, decision_now))
          return kExitStopUnknown;
        staged_external_sequence = command.command_seq;
      }
    }
    if (sends_us > worst_tx_us) {
      worst_tx_us = sends_us;
    }

    // (5a) The independent velocity sample. It is taken after this iteration's
    // input and expiry processing, so the intent it stores is the one the
    // iteration acted on, and it is gated by its own schedule rather than by
    // the loop's period: a due deadline missed by a stall yields one sample
    // with this iteration's real stamp, never a replayed burst of fabricated
    // rows. `decision_now` is the iteration's own clock read; sampling adds
    // none.
    if (velocity_recorder && velocity_schedule.Due(decision_now)) {
      telemetry::VelocitySample sample;
      sample.stamp_us = decision_now;
      sample.sample_seq = velocity_sample_seq++;
      sample.identity_known = client.runtime_id() != protocol::kNoId &&
                              client.session_id() != protocol::kNoId;
      if (sample.identity_known) {
        sample.runtime_id = client.runtime_id();
        sample.session_id = client.session_id();
      }
      sample.latest_state_seq = view.state_known ? view.state.state_seq : 0;
      const VelocityIntent &intent = effective_intent();
      sample.forward = intent.forward;
      sample.lateral = intent.lateral;
      sample.yaw = intent.yaw;
      // A full handoff or a stopped recorder costs the sample, never the
      // iteration; the recorder counts it and names the loss in its index.
      static_cast<void>(velocity_recorder->TryRecord(sample));
    }

    // (5b) The local policy source. The behaviour above decided whether it is
    // wanted - a stop, a fault or the exit clears that - and this is the only
    // place that runs it: the observation is submitted to the worker, the
    // newest result is taken back and the frame it produced is offered to the
    // behaviour, which is what publishes it. The loop never blocks on the
    // model, and a result that is late, of a withdrawn authorization or not
    // usable is a latched upper fault instead of a frame.
    if (worker) {
      if (!behavior.locomotion_armed && armed_previously) {
        // The authorization ended: every result still on its way belongs to it,
        // the next one starts from the contract's own initial action, and the
        // generation makes the identity of the two unmistakable.
        ++generation;
        if (simulation_driver) inference_phase.Cancel();
        policy::PolicyResponse withdrawn;
        while (worker->TryTake(&withdrawn)) {
        }
        result_outstanding = false;
        submitted_once = false;
        policy::ResetLastAction(model->contract().action, &last_action);
      }
      armed_previously = behavior.locomotion_armed;
      const bool generating = behavior.locomotion_armed &&
                              (behavior.state == BehaviorState::Ready ||
                               behavior.state == BehaviorState::Locomotion);
      if (generating && !result_outstanding &&
          (!submitted_once || decision_now - last_submit_us >=
                                  model->contract().policy_period_us) &&
          view.state_known && view.state_fresh) {
        const VelocityIntent &intent = effective_intent();
        policy::VelocityCommand command;
        command.forward = intent.forward;
        command.lateral = intent.lateral;
        command.yaw = intent.yaw;
        policy::Observation observation;
        if (!policy::BuildObservation(model->contract(), model->mapping(),
                                      view.state, command, last_action,
                                      &observation)) {
          // A snapshot the observation cannot be built from is a failure of the
          // local source, not a reason to feed the model something else.
          fsm.LatchLocalPolicyFault(decision_now);
        } else {
          policy::PolicyRequest request;
          request.generation = generation;
          request.epoch = fsm.locomotion_epoch();
          request.state_seq = view.state.state_seq;
          request.state_stamp_us = view.state.stamp_us;
          request.submitted_us = decision_now;
          request.observation = observation;
          if (!simulation_driver ||
              inference_phase.Begin(decision_now, generation, request.epoch,
                                    model->contract().policy_period_us)) {
            worker->Submit(request);
            result_outstanding = true;
            submitted_once = true;
            last_submit_us = decision_now;
          }
        }
      }
      if (result_outstanding &&
          decision_now - last_submit_us > config.policy.inference_timeout_us) {
        // No result inside the deadline the configuration gave this source.
        // The step is written off here, and the deadline below is what makes
        // the result of it - which the worker may still be computing - a value
        // that drives nothing instead of a frame.
        result_outstanding = false;
        fsm.LatchLocalPolicyFault(decision_now);
      }
      policy::PolicyResponse response;
      auto take_response = [&]() {
        while (worker->TryTake(&response)) {
          if (!simulation_driver ||
              inference_phase.Matches(response.submitted_us,
                                      response.generation, response.epoch))
            return true;
        }
        return false;
      };
      bool have_response = take_response();
      if (simulation_driver && result_outstanding && !have_response) {
        const auto end = simulation::DriverHostUs() +
                         config.runtime.simulation->host_phase_timeout_us;
        if (!simulation_inference_wait_reported) {
          std::fprintf(stderr, "application: simulation inference pending\n");
          simulation_inference_wait_reported = true;
        }
        while (!have_response) {
          if (auto code = owner_shutdown()) return *code;
          if (!simulation_driver->Poll() || simulation_driver->Failed() ||
              simulation::DriverHostUs() >= end) {
            std::fprintf(
                stderr,
                "application: simulation inference cancelled or timed out\n");
            return kExitStopUnknown;
          }
          if (!terminal_closed) {
            terminal_closed =
                ReadTerminal(&router, &bytes, decision_now, gui_session);
          }
          if (viewer_input) {
            viewer_input->Poll(&router, decision_now, MonotonicUs());
          }
          const auto event =
              stop_requested.load() ? InputEvent::Exit : router.TakeEvent();
          if (event != InputEvent::None) {
            behavior = fsm.Step(decision_now, event, view, true);
            if (behavior.send_command)
              client.SendCommand(&behavior.command, decision_now);
            if (behavior.send_heartbeat) client.SendHeartbeat(decision_now);
            if (!behavior.locomotion_armed) {
              if (!simulation_driver->CancelRelease()) return kExitStopUnknown;
              ++generation;
              inference_phase.Cancel();
              result_outstanding = false;
              submitted_once = false;
              break;
            }
          }
          have_response = take_response();
          if (have_response) break;
          const auto wait_now = simulation::DriverHostUs();
          if (worker->ResponseWakeFailed()) {
            std::fprintf(stderr,
                         "application: simulation inference wake failed\n");
            return kExitStopUnknown;
          }
          WaitSimulationProgress(
              simulation_driver.get(), worker.get(),
              terminal_closed ? -1 : STDIN_FILENO,
              viewer_input ? viewer_input->fd() : -1,
              std::min(end > wait_now ? end - wait_now : 0, kHostWakeSliceUs));
        }
      }
      if (have_response) {
        // The result of the step this loop is waiting for is the only one that
        // may reopen the lane or drive a frame. The identity is checked whole -
        // the submission instant that names the step, the local generation, the
        // authorization epoch - and so are the response deadline and the source
        // state it was computed from: a result of a withdrawn authorization, of
        // a step this loop already wrote off as late, or of a state the runtime
        // would no longer accept is dropped here, before it can touch
        // `last_action` or become a candidate.
        const bool current =
            result_outstanding && response.submitted_us == last_submit_us;
        if (current) {
          if (simulation_driver)
            inference_phase.Complete(response.submitted_us, response.generation,
                                     response.epoch);
          result_outstanding = false;
        }
        switch (policy::JudgePolicyResult(
            response, generation, fsm.locomotion_epoch(), decision_now,
            config.policy.inference_timeout_us, last_submit_us)) {
          case policy::PolicyVerdict::Ignored:
            // A result of another authorization or of another step: it drives
            // nothing, and the current generation is unaffected.
            break;
          case policy::PolicyVerdict::Failed:
            fsm.LatchLocalPolicyFault(decision_now);
            break;
          case policy::PolicyVerdict::Usable:
            if (!view.state_known || !view.state_fresh) {
              break;
            }
            if (!policy::PolicySourceStateUsable(
                    response, view.state.state_seq, view.state.stamp_us,
                    config.runtime.timeouts.source_state_us)) {
              // The state the action was computed from is not one the runtime
              // can still look the target up against.
              fsm.LatchLocalPolicyFault(decision_now);
              break;
            }
            {
              // The frame is stamped with the state the action was computed
              // from - not with the newest one the loop happens to hold -
              // because that sequence is what the runtime checks the target's
              // source age against.
              protocol::RobotState source = view.state;
              source.state_seq = response.state_seq;
              source.stamp_us = response.state_stamp_us;
              protocol::JointCommand frame;
              // The action of this step is what the observation of the next one
              // carries, in the stage the contract names, and the same step is
              // what the frame carries: both come from one action, so neither
              // can describe a step the other does not.
              if (!policy::BuildCommand(
                      model->contract(), model->mapping(), gains,
                      response.action.data(), response.action_count, source,
                      config.layout_id(), fsm.locomotion_producer(),
                      fsm.locomotion_epoch(), 0, &frame)) {
                fsm.LatchLocalPolicyFault(decision_now);
              } else if (!policy::LastActionFromAction(
                             model->contract().action, response.action.data(),
                             response.action_count, &last_action)) {
                fsm.LatchLocalPolicyFault(decision_now);
              } else if (behavior.state == BehaviorState::Ready) {
                // Not authorized yet: the frame is the candidate the behaviour
                // turns into the first frame of its request, and nothing of it
                // is published before that request is confirmed.
                fsm.OfferLocomotionCandidate(frame, decision_now);
              } else if (behavior.state == BehaviorState::Locomotion) {
                fsm.OfferLocomotionTarget(frame, decision_now);
              }
            }
            break;
        }
      }
    }

    if (simulation_driver && worker && behavior.locomotion_armed) {
      behavior = fsm.Step(decision_now, InputEvent::None, view);
      if (behavior.send_command)
        client.SendCommand(&behavior.command, decision_now);
      if (behavior.send_heartbeat) client.SendHeartbeat(decision_now);
    }
    // Record one session per confirmed motion context.
    if (behavior.state == BehaviorState::Locomotion && !locomotion_previously) {
      RecordPolicySession(session_recorder.get(), /*external=*/false, client,
                          fsm, gains, model.get(), config,
                          protocol::JointCommand{},
                          simulation_clock ? decision_now : 0);
    }
    locomotion_previously = behavior.state == BehaviorState::Locomotion;
    if (behavior.state == BehaviorState::External && !external_previously) {
      const auto applied = view.state.last_applied_command_seq;
      const auto &candidate = fsm.external_first_frame();
      RecordPolicySession(session_recorder.get(), /*external=*/true, client,
                          fsm, gains, model.get(), config,
                          applied == candidate.command_seq
                              ? candidate
                              : protocol::JointCommand{},
                          simulation_clock ? decision_now : 0);
      const std::array<char, 33> producer_text =
          IdText(fsm.external_producer());
      std::printf(
          "[application] external=owned id=%s epoch=%llu "
          "adopted_seq=%llu candidate_seq=%llu\n",
          producer_text.data(),
          static_cast<unsigned long long>(fsm.external_epoch()),
          static_cast<unsigned long long>(applied),
          static_cast<unsigned long long>(candidate.command_seq));
      std::fflush(stdout);
    }
    external_previously = behavior.state == BehaviorState::External;

    // (6) The display: only when a field changes, so a mode request, a
    // transition, a refusal or a lost session is reported exactly once and an
    // idle run stays silent.
    StatusFields fields;
    fields.behavior = BehaviorName(behavior.state);
    fields.runtime = behavior.runtime_state_known
                         ? StateName(behavior.runtime_state)
                         : "Unknown";
    fields.output = behavior.runtime_state_known
                        ? OutputName(behavior.runtime_output)
                        : "Unknown";
    fields.session = SessionField(client, view);
    PendingField(client, sink, &fields);
    fields.reject = RejectName(behavior.last_reject_reason);
    fields.fresh = view.state_fresh ? "yes" : "no";
    if (initialization_refused) {
      fields.init = "refused";
    } else if (behavior.state == BehaviorState::Initializing ||
               behavior.state == BehaviorState::Ready) {
      fields.init = "ok";
    }
    // The latched cause is the upper layer's own statement and stays visible
    // while it holds; the lower stop reason is a present fact of the state, so
    // it is shown only while a current state is known.
    fields.cause = FaultCauseName(behavior.fault_cause);
    fields.stop = behavior.runtime_state_known
                      ? StopReasonName(behavior.runtime_stop_reason)
                      : "-";
    if (external_refused) {
      fields.external = "refused";
    } else if (fsm.external_owned()) {
      fields.external =
          behavior.state == BehaviorState::External ? "owned" : "pending";
      const protocol::Id producer = fsm.external_producer();
      if (producer != protocol::kNoId) {
        const std::array<char, 33> producer_text = IdText(producer);
        static_cast<void>(std::snprintf(
            fields.external_context.data(), fields.external_context.size(),
            "id=%s epoch=%llu candidate_seq=%llu", producer_text.data(),
            static_cast<unsigned long long>(fsm.external_epoch()),
            static_cast<unsigned long long>(fsm.external_first_command_seq())));
      }
    }
    if (view.state_known && view.state_fresh &&
        view.state.execution_state == protocol::ExecutionState::Fault) {
      fields.fault_runtime = view.state.runtime_id;
      fields.fault_id = view.state.fault_id;
      if (have_status && fields.fault_runtime == last.fault_runtime &&
          fields.fault_id == last.fault_id) {
        fields.fault_reasons = last.fault_reasons;
      } else {
        const auto &report = view.state.faults;
        for (std::size_t i = 0;
             i < std::min<std::size_t>(report.count, report.details.size());
             ++i) {
          const auto code =
              static_cast<std::uint32_t>(report.details[i].reason);
          if (code != 0 && code < 32) {
            fields.fault_reasons |= std::uint32_t{1} << code;
          }
        }
      }
    }
    if (!have_status || !SameFields(fields, last)) {
      PrintStatus(fields);
      last = fields;
      have_status = true;
    }

    // (7) The exit. `exit_ready` is the FSM's own statement that the sequence
    // it was asked for is over: either a fresh lower state shows the damping
    // stop, or the sequence reached its own deadline and proved nothing.
    if (simulation_driver) {
      const bool external =
          behavior.state == BehaviorState::External && fsm.external_owned();
      const bool local = behavior.state == BehaviorState::Locomotion &&
                         behavior.locomotion_armed;
      const auto first_sequence = external ? fsm.external_first_command_seq()
                                           : fsm.locomotion_first_command_seq();
      if (!simulation_driver->PrepareLifecycle(
              (local || external) && !behavior.exit_ready, first_sequence,
              behavior.exit_ready))
        return kExitStopUnknown;
      const auto end = simulation::DriverHostUs() +
                       config.runtime.simulation->host_phase_timeout_us;
      auto report = [&](const auto &sample) {
        simulation::MessageIdentity id;
        if (!simulation::Identify(sample, &id)) return false;
        while (!simulation_driver->Processed(id)) {
          simulation_driver->Poll();
          if (simulation_driver->OwnerShutdown()) return false;
          const auto now = simulation::DriverHostUs();
          if (simulation_driver->Failed() || now >= end) return false;
          simulation_driver->WaitForProgress(
              std::min(end - now, kHostWakeSliceUs));
        }
        return true;
      };
      for (std::size_t i = 0; i < events.result_count; ++i)
        if (!report(events.results[i].value)) {
          if (auto code = owner_shutdown()) return *code;
          return kExitStopUnknown;
        }
      if (events.has_state && !report(events.state)) {
        if (auto code = owner_shutdown()) return *code;
        return kExitStopUnknown;
      }
      while (!simulation_driver->CompletePhase(simulation_driver->Outputs())) {
        if (auto code = owner_shutdown()) return *code;
        const auto now = simulation::DriverHostUs();
        if (simulation_driver->Failed() || now >= end) return kExitStopUnknown;
        simulation_driver->WaitForProgress(
            std::min(end - now, kHostWakeSliceUs));
      }
      if (!behavior.exit_ready) continue;
    }
    if (simulation_driver && behavior.exit_ready) {
      const auto end = simulation::DriverHostUs() +
                       config.runtime.simulation->host_phase_timeout_us;
      while (!simulation_driver->LeaveComplete()) {
        if (auto code = owner_shutdown()) return *code;
        const auto now = simulation::DriverHostUs();
        if (simulation_driver->Failed() || now >= end) {
          std::fprintf(stderr,
                       "application: LeaveCommitted stopped-unproven\n");
          return kExitStopUnknown;
        }
        simulation_driver->WaitForProgress(
            std::min(end - now, kHostWakeSliceUs));
      }
    }
    if (behavior.exit_ready) {
      const char *lower = behavior.runtime_state_known
                              ? StateName(behavior.runtime_state)
                              : "Unknown";
      // The loop's own pacing first, the way the runtime prints its ticks and
      // overruns in the clean-shutdown line, then the outcome of the exit.
      std::printf(
          "application: loop iterations=%llu overruns=%llu worst_gap_us=%llu "
          "worst_rx_us=%llu worst_tx_us=%llu period_us=%llu\n",
          static_cast<unsigned long long>(iterations),
          static_cast<unsigned long long>(overruns),
          static_cast<unsigned long long>(worst_gap_us),
          static_cast<unsigned long long>(worst_rx_us),
          static_cast<unsigned long long>(worst_tx_us),
          static_cast<unsigned long long>(period_us));
      // The link's own counters, printed beside the loop's pacing: a stall of
      // the processes is what the pacing shows, and a silence on the wire that
      // no control loop caused is what these show - a lane that refused a
      // sample, a sample that failed validation, a read that ended a loop. The
      // application is the only place they exist; the runtime prints its own.
      // The heartbeat chain, application side: what this process generated,
      // what it enqueued, and what its transport thread really handed to the
      // DDS writer - the three steps between the supervision loop and the
      // wire. Together with the runtime's read/accepted/rejected counts and
      // the lease's age in its own status line, they say which step a silence
      // belongs to; the loop's own gap says nothing about the write, because
      // the write happens on the transport thread.
      std::printf(
          "application: link results_dropped=%llu states_dropped=%llu "
          "requests_dropped=%llu commands_dropped=%llu heartbeats_dropped=%llu "
          "inbound_rejected=%llu read_failures=%llu heartbeats_queued=%llu "
          "heartbeats_published=%llu last_queued_seq=%llu "
          "last_published_seq=%llu last_published_us=%llu "
          "worst_heartbeat_gap_us=%llu heartbeats_late=%llu\n",
          static_cast<unsigned long long>(transport.dropped_result_count()),
          static_cast<unsigned long long>(transport.dropped_state_count()),
          static_cast<unsigned long long>(transport.dropped_request_count()),
          static_cast<unsigned long long>(transport.dropped_command_count()),
          static_cast<unsigned long long>(transport.dropped_heartbeat_count()),
          static_cast<unsigned long long>(transport.inbound_rejected_count()),
          static_cast<unsigned long long>(
              transport.inbound_read_failure_count()),
          static_cast<unsigned long long>(transport.heartbeats_queued_count()),
          static_cast<unsigned long long>(
              transport.heartbeats_published_count()),
          static_cast<unsigned long long>(
              transport.last_queued_heartbeat_seq()),
          static_cast<unsigned long long>(
              transport.last_published_heartbeat_seq()),
          static_cast<unsigned long long>(
              transport.last_published_heartbeat_us()),
          static_cast<unsigned long long>(transport.worst_heartbeat_gap_us()),
          static_cast<unsigned long long>(transport.heartbeats_late_count()));
      int exit_code = kExitStopUnknown;
      if (behavior.exit_stop_confirmed) {
        std::printf("application: exit stop=confirmed state=%s\n", lower);
        exit_code = kExitOk;
      } else if (behavior.exit_no_drive_confirmed) {
        // The latched Bench state is a separate confirmed no-drive outcome,
        // never a Damping stop and never a claim about physical torque.
        std::printf("application: exit no-drive=confirmed state=%s\n", lower);
        exit_code = kExitOk;
      } else {
        std::printf("application: exit stop=unknown lower=%s\n", lower);
      }
      static_cast<void>(std::fflush(stdout));
      // Nothing of this process keeps running behind the exit line: the
      // transport thread is joined here, and the runtime is not touched - its
      // own watchdog owns the link this process leaves behind. Shutdown asks
      // the session sidecar to finish before the velocity recorder finalizes
      // its directory and index, so the two records of a run normally complete
      // in that order. A sidecar that misses its deadline is left to its
      // detached worker and may finish after the velocity index, so this is a
      // best-effort order, not a guarantee.
      if (session_recorder && !session_recorder->Stop()) {
        std::fprintf(stderr,
                     "application: policy session record did not finalize "
                     "inside %u ms; its worker will finish on its own\n",
                     kPolicySessionStopTimeoutMs);
        std::fflush(stderr);
      }
      if (velocity_recorder && !velocity_recorder->Stop()) {
        std::fprintf(stderr,
                     "application: velocity record did not finalize inside "
                     "%u ms; its worker will finish on its own\n",
                     telemetry::kVelocityStopTimeoutMs);
        std::fflush(stderr);
      }
      if (worker) {
        worker->Stop();
      }
      if (external_transport) {
        // The reader owns its participant and thread; joining it here leaves
        // no feed running behind the exit line.
        external_transport->Stop();
      }
      transport.Stop();
      return exit_code;
    }

    // The wait that paces the iteration, and the live input waits with it. A
    // source that is gone is not polled at all - a terminal that reported EOF
    // would report it forever - so with no descriptor left the pacing becomes a
    // plain sleep instead of a spin. In both forms the wait is the loop's own
    // period capped at the next velocity sample deadline: the cap can only
    // shorten this idle stretch, so every heartbeat and FSM deadline - judged
    // at the next iteration's decision instant - keeps the same bound it had
    // before.
    const protocol::TimeUs next_sample_us =
        velocity_recorder ? velocity_schedule.NextDeadlineUs() : 0;
    const int viewer_fd = viewer_input ? viewer_input->fd() : -1;
    if (terminal_closed && viewer_fd < 0) {
      const protocol::TimeUs budget =
          WaitBudgetUs(period_us, next_sample_us, decision_now);
      std::this_thread::sleep_for(std::chrono::microseconds(budget));
    } else {
      struct pollfd descriptors[2] = {};
      nfds_t count = 0;
      if (!terminal_closed) {
        descriptors[count++] = {STDIN_FILENO, POLLIN, 0};
      }
      if (viewer_fd >= 0) {
        descriptors[count++] = {viewer_fd, POLLIN, 0};
      }
      const int wait_timeout_ms =
          WaitTimeoutMs(period_us, next_sample_us, decision_now);
      // An interrupted wait and every other result just end the wait: the next
      // iteration re-reads the clock and re-runs its checks, which is also what
      // keeps a signalled exit bounded.
      static_cast<void>(::poll(descriptors, count, wait_timeout_ms));
    }
  }
}

}  // namespace irmv::application
