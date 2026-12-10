// The example external producer of the Fake deployment: a process that watches
// one robot runtime and publishes an independent external target stream.
//
// It is an example and a test peer, never a machine-safe program. The gains,
// amplitude and targets it uses are demonstration values and not a validated
// machine limit; nothing here decides what a real machine may be commanded, the
// runtime's own guards do.
//
// The producer holds no session, no epoch and no authorization. It reads the
// runtime's RobotState, and while it has a healthy state of the current layout
// and shape it publishes one ExternalTarget per period on the independent feed.
// Publishing grants nothing: only a later EnterExternal request the SDK
// application sends can make the runtime track that source.
//
//   external_producer --config <sdk.json> --domain <N> [--rate <hz>]
//                     [--duration-us <us>]
//
// The process identity is generated from system entropy once, at startup. It is
// deliberately not selectable on the command line: two producers that could be
// handed the same bytes would be indistinguishable to the bounded catalog.
//
// Every edge is printed on stdout and flushed, so an operator and the
// integration test can follow it:
//
//   producer=started id=<hex>
//   producer=state runtime=<hex> seq=N
//   producer=target seq=N source_state_seq=N
//   producer=paused reason=<name>
//   producer=exiting
//
// It exits 0 on every orderly end of the process - a --duration-us that elapsed
// or a SIGINT/SIGTERM - and keeps running otherwise. Every DDS refusal is
// counted and reported on stderr at exit instead of being dropped silently.
//
// Exit codes: 0 orderly end, 2 the command line was rejected, 3 startup
// (configuration, DDS or a period the runtime could never keep) failed.

#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <dds/dds.hpp>
#include <exception>
#include <filesystem>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "execution.hpp"
#include "external_target.hpp"
#include "irmv/configuration/application_config.hpp"
#include "irmv/configuration/config.hpp"
#include "irmv/protocol/external_target.hpp"
#include "irmv/protocol/types.hpp"
#include "irmv/transport/codec.hpp"
#include "irmv/transport/external_target_transport.hpp"

namespace {

namespace codec = irmv::transport::codec;
namespace external_target_codec = irmv::transport::external_target_codec;
namespace wire = irmv::protocol::wire;

using irmv::configuration::ApplicationConfig;
using irmv::protocol::ExternalTarget;
using irmv::protocol::Id;
using irmv::protocol::kExternalTargetTopic;
using irmv::protocol::kNoId;
using irmv::protocol::kRobotStateTopic;
using irmv::protocol::RobotState;
using irmv::protocol::TimeUs;

constexpr int kExitOk = 0;
constexpr int kExitUsage = 2;
constexpr int kExitStartup = 3;

// The loop is short because the runtime publishes at its control rate; a
// longer sleep only delays the next target without saving meaningful work.
constexpr TimeUs kLoopSleepUs = 1'000;

// A small slow cycle around the initialized stance: enough to be distinct from
// the hold the application publishes, far inside every configured position,
// velocity and continuity bound. It is a demonstration target, not a policy.
constexpr double kPi = 3.14159265358979323846;
constexpr double kStepAmplitude = 0.02;  // rad
constexpr double kStepFrequencyHz = 0.2;
constexpr double kOmega = 2.0 * kPi * kStepFrequencyHz;

// Set by the SIGINT/SIGTERM handler and read by the loop. The handler does
// nothing else - no logging, no allocation, no DDS call - which is why it may
// only touch this flag. std::atomic is required to be lock free for that to
// hold, which the assertion below pins.
std::atomic<bool> g_stop_requested{false};
static_assert(std::atomic<bool>::is_always_lock_free,
              "the stop flag must be usable from a signal handler");

extern "C" void HandleStopSignal(int signal_number) {
  static_cast<void>(signal_number);
  g_stop_requested.store(true, std::memory_order_relaxed);
}

bool InstallStopHandlers() {
  struct sigaction action {};
  action.sa_handler = HandleStopSignal;
  sigemptyset(&action.sa_mask);
  action.sa_flags = 0;
  return ::sigaction(SIGINT, &action, nullptr) == 0 &&
         ::sigaction(SIGTERM, &action, nullptr) == 0;
}

TimeUs MonotonicUs() {
  return static_cast<TimeUs>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

std::string IdHex(const Id &id) {
  constexpr char kHex[] = "0123456789abcdef";
  std::string text(2 * id.size(), '0');
  for (std::size_t index = 0; index < id.size(); ++index) {
    text[2 * index] = kHex[(id[index] >> 4) & 0x0f];
    text[2 * index + 1] = kHex[id[index] & 0x0f];
  }
  return text;
}

// The identity of this process. It comes from the system random source like the
// runtime's session ids, with the process id and the clock as the fallback, and
// it is never the all-zero "none" identity: the catalog keys on it and would be
// unable to tell two all-zero producers apart.
Id MakeProducerId() {
  Id id{};
  bool filled = false;
  try {
    std::random_device entropy;
    std::size_t index = 0;
    while (index < id.size()) {
      const std::random_device::result_type value = entropy();
      for (std::size_t byte = 0; byte < sizeof(value) && index < id.size();
           ++byte, ++index) {
        id[index] = static_cast<std::uint8_t>((value >> (8U * byte)) & 0xFFU);
      }
    }
    filled = true;
  } catch (const std::exception &) {
    // `filled` stays false: the fallback below takes over.
  }
  if (!filled || id == kNoId) {
    std::uint64_t mixed =
        (static_cast<std::uint64_t>(::getpid()) << 32) ^ MonotonicUs();
    for (std::size_t index = 0; index < id.size(); ++index) {
      mixed = mixed * 6364136223846793005ULL + 1442695040888963407ULL;
      id[index] = static_cast<std::uint8_t>((mixed >> 33) & 0xFFU);
    }
  }
  if (id == kNoId) {
    id[0] = 1;
  }
  return id;
}

// Pins the participant to the interface the runtime binds, exactly like the
// transport does: both processes must meet on one domain and one network.
std::string InterfaceConfig(const std::string &interface_name) {
  return "<CycloneDDS><Domain "
         "id=\"any\"><General><Interfaces><NetworkInterface "
         "name=\"" +
         interface_name + "\"/></Interfaces></General></Domain></CycloneDDS>";
}

void Print(const std::string &line) {
  std::fwrite(line.data(), 1, line.size(), stdout);
  std::fputc('\n', stdout);
  std::fflush(stdout);
}

// ---------------------------------------------------------------------------
// Command line
// ---------------------------------------------------------------------------

constexpr std::string_view kUsageLine =
    "usage: external_producer --config PATH [--domain N] [--rate HZ]"
    " [--duration-us US]";

struct Options {
  std::filesystem::path config_path;
  std::uint32_t domain{1};
  double rate_hz{50.0};
  std::optional<TimeUs> duration_us;
};

struct CommandLine {
  bool ok{false};
  int exit_code{kExitUsage};
  std::string error;
  Options options;
};

CommandLine ParseCommandLine(int argc, char **argv) {
  CommandLine result;
  for (int index = 1; index < argc; ++index) {
    const std::string_view argument(argv[index]);
    const bool has_value = index + 1 < argc;
    const auto value = [&]() -> std::string {
      return has_value ? std::string(argv[++index]) : std::string();
    };
    if (argument == "--config") {
      if (!has_value) {
        result.error = "--config requires a path";
        return result;
      }
      result.options.config_path = value();
      continue;
    }
    if (argument == "--domain") {
      if (!has_value) {
        result.error = "--domain requires a value";
        return result;
      }
      const std::string text = value();
      std::size_t consumed = 0;
      std::uint64_t domain = 0;
      try {
        domain = std::stoull(text, &consumed);
      } catch (const std::exception &) {
        result.error = "--domain must be an integer, got \"" + text + "\"";
        return result;
      }
      if (consumed != text.size() ||
          domain > irmv::configuration::kMaxDdsDomain) {
        result.error = "--domain must be between 0 and " +
                       std::to_string(irmv::configuration::kMaxDdsDomain) +
                       ", got \"" + text + "\"";
        return result;
      }
      result.options.domain = static_cast<std::uint32_t>(domain);
      continue;
    }
    if (argument == "--rate") {
      if (!has_value) {
        result.error = "--rate requires a value";
        return result;
      }
      const std::string text = value();
      try {
        result.options.rate_hz = std::stod(text);
      } catch (const std::exception &) {
        result.error = "--rate must be a number, got \"" + text + "\"";
        return result;
      }
      if (!(result.options.rate_hz > 0.0) ||
          !std::isfinite(result.options.rate_hz)) {
        result.error = "--rate must be finite and positive";
        return result;
      }
      continue;
    }
    if (argument == "--duration-us") {
      if (!has_value) {
        result.error = "--duration-us requires a value";
        return result;
      }
      const std::string text = value();
      std::size_t consumed = 0;
      std::uint64_t duration = 0;
      try {
        duration = std::stoull(text, &consumed);
      } catch (const std::exception &) {
        result.error = "--duration-us must be an integer, got \"" + text + "\"";
        return result;
      }
      if (consumed != text.size() || duration == 0) {
        result.error =
            "--duration-us must be a positive integer, got \"" + text + "\"";
        return result;
      }
      result.options.duration_us = static_cast<TimeUs>(duration);
      continue;
    }
    result.error = "unknown argument \"" + std::string(argument) + "\"";
    return result;
  }

  if (result.options.config_path.empty()) {
    result.error = "--config is required";
    return result;
  }
  result.ok = true;
  result.exit_code = kExitOk;
  return result;
}

// ---------------------------------------------------------------------------
// The process
// ---------------------------------------------------------------------------

// One external producer over real DDS. It owns one participant, the typed feed
// writer and the RobotState reader, and one thread - this one - that drains the
// state and publishes the target. Every read is a non-blocking take and every
// write is best effort, so neither a slow peer nor a stopped one can stall the
// stop handler.
class ExternalProducer {
 public:
  ExternalProducer(const ApplicationConfig &config, const Options &options,
                   Id own_id, TimeUs period_us)
      : config_(config),
        own_id_(own_id),
        period_us_(period_us),
        duration_us_(options.duration_us),
        participant_(options.domain, dds::domain::qos::DomainParticipantQos(),
                     nullptr, dds::core::status::StatusMask::none(),
                     config.dds().interface.empty()
                         ? std::string()
                         : InterfaceConfig(config.dds().interface)),
        publisher_(participant_),
        subscriber_(participant_),
        target_topic_(participant_, std::string(kExternalTargetTopic.name)),
        state_topic_(participant_, std::string(kRobotStateTopic.name)),
        target_writer_(publisher_, target_topic_,
                       external_target_codec::WriterQos()),
        state_reader_(subscriber_, state_topic_,
                      codec::ToReaderQos(kRobotStateTopic.qos)) {
    // The walk is measured from the target the configuration initializes to:
    // the first frame is the stance itself, and every later frame is clamped
    // against the one before so the stream never jumps.
    last_q_ = config_.initialization.target_q;
  }

  int Run() {
    Print("producer=started id=" + IdHex(own_id_));
    start_us_ = MonotonicUs();
    next_publish_us_ = start_us_;
    for (;;) {
      const TimeUs now_us = MonotonicUs();
      if (g_stop_requested.load(std::memory_order_relaxed) ||
          (duration_us_.has_value() && now_us - start_us_ >= *duration_us_)) {
        return FinishOrderly();
      }
      DrainStates();
      // The state drain may have stamped a sample after the top-of-loop read;
      // judge freshness against a clock taken after it, so a just-received
      // reference is never mistaken for a future one.
      MaybePublish(MonotonicUs());
      std::this_thread::sleep_for(std::chrono::microseconds(kLoopSleepUs));
    }
  }

 private:
  template <typename Writer, typename Sample>
  bool TryWrite(Writer &writer, const Sample &sample) {
    try {
      writer.write(sample);
      return true;
    } catch (const std::exception &) {
      ++write_failures_;
      return false;
    }
  }

  // A state is stamped with the local host instant at which this process read
  // it. The runtime's own stamp travels in the payload but is not an age: in a
  // Sim run it is logical time and it is not comparable with this host clock.
  void DrainStates() {
    TimeUs received_us = 0;
    try {
      const auto samples = state_reader_.select()
                               .state(dds::sub::status::DataState::any())
                               .take();
      for (const auto &sample : samples) {
        if (!sample.info().valid()) {
          continue;
        }
        RobotState state;
        if (!codec::FromWire(sample.data(), state)) {
          ++rejected_samples_;
          continue;
        }
        if (received_us == 0) {
          received_us = MonotonicUs();
        }
        Consume(state, received_us);
      }
    } catch (const std::exception &) {
      ++read_failures_;
    }
  }

  // A state is usable as a reference only when it is healthy and describes the
  // configured layout with the configured joint count. The sequence is kept
  // monotonically, and a runtime replacement starts a new lineage: a delayed
  // frame of the previous process must not make this producer reference a
  // state the new runtime never published.
  void Consume(const RobotState &state, TimeUs received_us) {
    if (state.runtime_id == kNoId) {
      return;
    }
    if (have_state_ && state.runtime_id == runtime_id_ &&
        state.state_seq <= state_seq_) {
      return;
    }
    if (!have_state_ || state.runtime_id != runtime_id_) {
      have_state_ = false;
      state_seq_ = 0;
      runtime_id_ = kNoId;
    }
    runtime_id_ = state.runtime_id;
    state_seq_ = state.state_seq;
    have_state_ = true;
    state_valid_ = StateUsable(state);
    state_rx_us_ = state_valid_ ? received_us : 0;
    if (state_valid_ && !state_reported_) {
      state_reported_ = true;
      Print("producer=state runtime=" + IdHex(runtime_id_) +
            " seq=" + std::to_string(state_seq_));
    }
  }

  bool StateUsable(const RobotState &state) const {
    if (!state.healthy || state.state_seq == 0) {
      return false;
    }
    if (state.layout_id.View() != config_.layout_id() ||
        state.feedback.count != config_.joint_count()) {
      return false;
    }
    for (std::size_t index = 0; index < config_.joint_count(); ++index) {
      const auto &joint = state.feedback.joints[index];
      if (!joint.valid || !joint.connected || !std::isfinite(joint.q) ||
          !std::isfinite(joint.dq)) {
        return false;
      }
    }
    return true;
  }

  bool StateFresh(TimeUs now_us) const {
    if (!have_state_ || !state_valid_ || state_rx_us_ == 0) {
      return false;
    }
    if (now_us < state_rx_us_) {
      return false;
    }
    return now_us - state_rx_us_ <= config_.runtime.timeouts.source_state_us;
  }

  const char *PauseReason(TimeUs now_us) const {
    if (!have_state_) {
      return "no_state";
    }
    if (!state_valid_) {
      return "state_invalid";
    }
    if (now_us < state_rx_us_ ||
        now_us - state_rx_us_ > config_.runtime.timeouts.source_state_us) {
      return "state_stale";
    }
    return nullptr;
  }

  // One target per period while a fresh reference exists. The stream is
  // published regardless of any prior SDK mode or authorization: a sample here
  // is a suggestion, and only an explicit EnterExternal request can arm it.
  void MaybePublish(TimeUs now_us) {
    const char *pause_reason = PauseReason(now_us);
    if (pause_reason != nullptr) {
      if (pause_reason != reported_pause_) {
        reported_pause_ = pause_reason;
        Print(std::string("producer=paused reason=") + pause_reason);
      }
      return;
    }
    reported_pause_ = nullptr;
    if (now_us < next_publish_us_) {
      return;
    }
    next_publish_us_ = now_us + period_us_;

    FillTarget(now_us);
    wire::ExternalTarget sample;
    external_target_codec::ToWire(target_, sample);
    if (TryWrite(target_writer_, sample)) {
      Print("producer=target seq=" + std::to_string(next_sequence_) +
            " source_state_seq=" + std::to_string(state_seq_));
      ++next_sequence_;
    }
  }

  // The target: the initialization stance plus a small slow per-joint cycle.
  // Every frame is clamped against the configuration's position and target
  // velocity limits and against the continuity delta of the previous frame, so
  // consecutive frames stay inside the guards the runtime applies anyway, and
  // no value is ever non-finite.
  void FillTarget(TimeUs now_us) {
    const std::size_t count = config_.joint_count();
    const double elapsed_s = static_cast<double>(now_us - start_us_) / 1e6;
    const double phase_base = kOmega * elapsed_s;

    target_ = ExternalTarget{};
    target_.runtime_id = runtime_id_;
    target_.producer_id = own_id_;
    target_.sequence = next_sequence_;
    target_.source_state_seq = state_seq_;
    target_.stamp_us = now_us;
    static_cast<void>(target_.layout_id.Assign(config_.layout_id()));
    target_.joints.count = static_cast<std::uint32_t>(count);

    for (std::size_t index = 0; index < count; ++index) {
      const double phase = phase_base + (index % 2 == 0 ? 0.0 : kPi);
      double q = config_.initialization.target_q[index] +
                 kStepAmplitude * std::sin(phase);
      double dq = kStepAmplitude * kOmega * std::cos(phase);
      if (!std::isfinite(q)) {
        q = config_.initialization.target_q[index];
      }
      if (!std::isfinite(dq)) {
        dq = 0.0;
      }
      q = std::min(std::max(q, config_.runtime.position_min[index]),
                   config_.runtime.position_max[index]);
      const double velocity_limit =
          config_.runtime.target_velocity_limits[index];
      dq = std::min(std::max(dq, -velocity_limit), velocity_limit);
      const double step_limit =
          config_.runtime.continuity.position_delta[index];
      const double delta = q - last_q_[index];
      if (delta > step_limit) {
        q = last_q_[index] + step_limit;
      } else if (delta < -step_limit) {
        q = last_q_[index] - step_limit;
      }
      last_q_[index] = q;
      target_.joints.q[index] = q;
      target_.joints.dq[index] = dq;
      target_.joints.tau_ff[index] = 0.0;
      target_.joints.kp[index] = config_.initialization.gains.kp[index];
      target_.joints.kd[index] = config_.initialization.gains.kd[index];
    }
  }

  int FinishOrderly() {
    Print("producer=exiting");
    if (write_failures_ != 0 || read_failures_ != 0 || rejected_samples_ != 0) {
      std::fprintf(stderr,
                   "external_producer: refusals write_failures=%llu "
                   "read_failures=%llu rejected_samples=%llu\n",
                   static_cast<unsigned long long>(write_failures_),
                   static_cast<unsigned long long>(read_failures_),
                   static_cast<unsigned long long>(rejected_samples_));
    }
    return kExitOk;
  }

  const ApplicationConfig &config_;
  Id own_id_{};
  TimeUs period_us_{0};
  std::optional<TimeUs> duration_us_;

  dds::domain::DomainParticipant participant_;
  dds::pub::Publisher publisher_;
  dds::sub::Subscriber subscriber_;
  dds::topic::Topic<wire::ExternalTarget> target_topic_;
  dds::topic::Topic<wire::RobotState> state_topic_;
  dds::pub::DataWriter<wire::ExternalTarget> target_writer_;
  dds::sub::DataReader<wire::RobotState> state_reader_;

  // The walk's state: the last frame this process produced, and the monotonic
  // origin its phase is measured from.
  std::array<double, irmv::protocol::kMaxJoints> last_q_{};
  TimeUs start_us_{0};
  TimeUs next_publish_us_{0};
  ExternalTarget target_{};
  irmv::protocol::Sequence next_sequence_{1};

  // The newest usable reference. Its age is the local host receive age.
  bool have_state_{false};
  bool state_valid_{false};
  bool state_reported_{false};
  Id runtime_id_{};
  irmv::protocol::Sequence state_seq_{0};
  TimeUs state_rx_us_{0};

  const char *reported_pause_{nullptr};

  // Every refusal is counted so the exit can report it.
  std::uint64_t write_failures_{0};
  std::uint64_t read_failures_{0};
  std::uint64_t rejected_samples_{0};
};

}  // namespace

int main(int argc, char **argv) {
  // The whole command line is validated before anything else: a rejected
  // invocation touches no DDS entity and no configuration file.
  const CommandLine command_line = ParseCommandLine(argc, argv);
  if (!command_line.ok) {
    std::fprintf(stderr, "external_producer: %s\n%.*s\n",
                 command_line.error.c_str(),
                 static_cast<int>(kUsageLine.size()), kUsageLine.data());
    return command_line.exit_code;
  }
  if (!InstallStopHandlers()) {
    std::fprintf(stderr,
                 "external_producer: cannot install the stop handlers\n");
    return kExitStartup;
  }

  // The configuration is loaded before any endpoint exists, so a missing or
  // unreadable file is a diagnostic and not a half-built process.
  ApplicationConfig config;
  try {
    config = irmv::configuration::LoadApplicationConfig(
        command_line.options.config_path);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "external_producer: cannot load %s: %s\n",
                 command_line.options.config_path.c_str(), error.what());
    return kExitStartup;
  }

  const Id own_id = MakeProducerId();
  if (own_id == kNoId) {
    std::fprintf(stderr, "external_producer: refusing the all-zero identity\n");
    return kExitStartup;
  }

  // A rate this fast cannot be expressed in whole microseconds. The runtime's
  // command deadline is not checked here: this process publishes a suggestion,
  // not an authorized stream, so a slow producer only makes itself
  // unselectable.
  const double period = 1e6 / command_line.options.rate_hz;
  if (!std::isfinite(period) || period < 1.0) {
    std::fprintf(stderr,
                 "external_producer: --rate %g is beyond a 1 us "
                 "period\n",
                 command_line.options.rate_hz);
    return kExitStartup;
  }
  const TimeUs period_us = static_cast<TimeUs>(std::llround(period));

  try {
    ExternalProducer producer(config, command_line.options, own_id, period_us);
    return producer.Run();
  } catch (const std::exception &error) {
    std::fprintf(stderr, "external_producer: internal error: %s\n",
                 error.what());
    return kExitStartup;
  } catch (...) {
    std::fprintf(stderr, "external_producer: internal error: unknown\n");
    return kExitStartup;
  }
}
