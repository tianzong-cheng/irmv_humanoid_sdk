#include "irmv/maintenance/commands.hpp"

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <ostream>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace irmv::maintenance {
namespace {

namespace hardware = irmv::hardware;

constexpr int kExitOk = 0;
constexpr int kExitFailure = 1;
constexpr int kExitUsage = 2;

constexpr std::uint8_t kResetZeroCommand = 0xFF;

// Bounds of one maintenance invocation. They are deliberately conservative
// software caps, not hardware limits: the tool cannot measure duty, thermal or
// current margins, so it refuses to run an unbounded experiment on a bench.
constexpr long long kMaxDurationMs = 60'000;
constexpr long long kMaxRateHz = 1'000;
constexpr long long kMaxVerifyTimeoutMs = 60'000;
constexpr double kMaxPositionToleranceRad = 0.5;
constexpr double kMaxVelocityToleranceRadS = 5.0;
// A closing zero frame is the only stop request this tool can submit. It is
// submitted at most kZeroCleanupAttempts times in total (the first attempt
// plus at most two retries) before the disable; a single accepted submission
// is still host evidence, never proof of physical state.
constexpr int kZeroCleanupAttempts = 3;

std::atomic<bool> g_stop{false};

extern "C" void HandleStop(int) { g_stop.store(true); }

std::uint64_t MonotonicUs() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

struct Arguments {
  std::filesystem::path config_path;
  std::string command;
  bool execute{false};
  bool isolated_bench{false};
  std::vector<std::string> joints;
  double torque_nm{0.0};
  bool torque_given{false};
  long long duration_ms{0};
  bool duration_given{false};
  std::uint32_t rate_hz{500};
  double position_tolerance{0.0};
  double velocity_tolerance{0.0};
  long long verify_timeout_ms{0};
};

bool ReadValue(const std::vector<std::string> &arguments, std::size_t *index,
               std::string *value) {
  if (*index + 1 >= arguments.size()) {
    return false;
  }
  *value = arguments[++(*index)];
  return true;
}

bool ParseDouble(const std::string &text, double *value) {
  try {
    std::size_t consumed = 0;
    const double parsed = std::stod(text, &consumed);
    if (consumed != text.size() || !std::isfinite(parsed)) {
      return false;
    }
    *value = parsed;
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

bool ParseInteger(const std::string &text, long long *value) {
  try {
    std::size_t consumed = 0;
    const long long parsed = std::stoll(text, &consumed);
    if (consumed != text.size()) {
      return false;
    }
    *value = parsed;
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

bool Parse(std::vector<std::string> arguments, bool require_config,
           Arguments *parsed, std::string *error) {
  for (std::size_t index = 0; index < arguments.size(); ++index) {
    const std::string &argument = arguments[index];
    std::string value;
    if (argument == "--config") {
      if (!ReadValue(arguments, &index, &value)) {
        *error = "--config requires a path";
        return false;
      }
      parsed->config_path = value;
    } else if (argument == "--execute") {
      parsed->execute = true;
    } else if (argument == "--isolated-bench") {
      parsed->isolated_bench = true;
    } else if (argument == "--joint") {
      if (!ReadValue(arguments, &index, &value)) {
        *error = "--joint requires a name";
        return false;
      }
      parsed->joints.push_back(value);
    } else if (argument == "--torque-nm") {
      if (!ReadValue(arguments, &index, &value) ||
          !ParseDouble(value, &parsed->torque_nm)) {
        *error = "--torque-nm requires a finite number";
        return false;
      }
      parsed->torque_given = true;
    } else if (argument == "--duration-ms") {
      if (!ReadValue(arguments, &index, &value) ||
          !ParseInteger(value, &parsed->duration_ms) ||
          parsed->duration_ms <= 0 || parsed->duration_ms > kMaxDurationMs) {
        *error = "--duration-ms requires an integer in [1, " +
                 std::to_string(kMaxDurationMs) + "]";
        return false;
      }
      parsed->duration_given = true;
    } else if (argument == "--rate-hz") {
      long long rate = 0;
      if (!ReadValue(arguments, &index, &value) ||
          !ParseInteger(value, &rate) || rate <= 0 || rate > kMaxRateHz) {
        *error = "--rate-hz requires an integer in [1, " +
                 std::to_string(kMaxRateHz) + "]";
        return false;
      }
      parsed->rate_hz = static_cast<std::uint32_t>(rate);
    } else if (argument == "--verify-position-tolerance-rad") {
      if (!ReadValue(arguments, &index, &value) ||
          !ParseDouble(value, &parsed->position_tolerance) ||
          parsed->position_tolerance <= 0.0 ||
          parsed->position_tolerance > kMaxPositionToleranceRad) {
        *error = "--verify-position-tolerance-rad requires a number in (0, " +
                 std::to_string(kMaxPositionToleranceRad) + "]";
        return false;
      }
    } else if (argument == "--verify-velocity-tolerance-rad-s") {
      if (!ReadValue(arguments, &index, &value) ||
          !ParseDouble(value, &parsed->velocity_tolerance) ||
          parsed->velocity_tolerance <= 0.0 ||
          parsed->velocity_tolerance > kMaxVelocityToleranceRadS) {
        *error = "--verify-velocity-tolerance-rad-s requires a number in (0, " +
                 std::to_string(kMaxVelocityToleranceRadS) + "]";
        return false;
      }
    } else if (argument == "--verify-timeout-ms") {
      if (!ReadValue(arguments, &index, &value) ||
          !ParseInteger(value, &parsed->verify_timeout_ms) ||
          parsed->verify_timeout_ms <= 0 ||
          parsed->verify_timeout_ms > kMaxVerifyTimeoutMs) {
        *error = "--verify-timeout-ms requires an integer in [1, " +
                 std::to_string(kMaxVerifyTimeoutMs) + "]";
        return false;
      }
    } else if (argument.size() > 2 && argument.rfind("--", 0) == 0) {
      *error = "unknown option " + argument;
      return false;
    } else if (parsed->command.empty()) {
      parsed->command = argument;
    } else {
      *error = "unexpected argument " + argument;
      return false;
    }
  }
  if (require_config && parsed->config_path.empty()) {
    *error = "--config is required";
    return false;
  }
  if (parsed->command.empty()) {
    *error = "a subcommand is required";
    return false;
  }
  return true;
}

bool InstallStopHandlers() {
  return std::signal(SIGINT, HandleStop) != SIG_ERR &&
         std::signal(SIGTERM, HandleStop) != SIG_ERR;
}

const configuration::HardwareJointConfig *FindJoint(
    const configuration::HardwareConfig &hardware, const std::string &name) {
  for (const auto &joint : hardware.joints) {
    if (joint.name == name) {
      return &joint;
    }
  }
  return nullptr;
}

std::size_t JointIndex(const configuration::HardwareConfig &hardware,
                       const std::string &name) {
  for (std::size_t index = 0; index < hardware.joints.size(); ++index) {
    if (hardware.joints[index].name == name) {
      return index;
    }
  }
  return hardware.joints.size();
}

const configuration::BusConfig *FindBus(
    const configuration::HardwareConfig &hardware, const std::string &name) {
  for (const auto &bus : hardware.buses) {
    if (bus.name == name) {
      return &bus;
    }
  }
  return nullptr;
}

// An executed maintenance write is authorized only for one physically isolated
// actuator. The flag is the operator's attestation that no other drive shares
// the bus; the software can check the configuration shape, not the wiring.
bool CheckIsolatedBench(const configuration::RuntimeConfig &config,
                        const Arguments &arguments, std::string *reason) {
  if (!config.hardware) {
    *reason = "an executed write requires a configured hardware table";
    return false;
  }
  const auto &hardware = *config.hardware;
  if (!arguments.isolated_bench) {
    *reason =
        "an executed write requires --isolated-bench to attest that exactly "
        "one actuator is physically isolated; nothing was opened or written";
    return false;
  }
  if (!config.parallel_bindings.empty()) {
    *reason =
        "executed writes are refused for a coupled mechanism; use the "
        "runtime's paired control";
    return false;
  }
  if (hardware.joints.size() != 1) {
    *reason =
        "executed writes require a configuration with exactly one "
        "actuator; this configuration names " +
        std::to_string(hardware.joints.size());
    return false;
  }
  if (hardware.buses.size() != 1) {
    *reason =
        "executed writes require a configuration with exactly one bus; "
        "this configuration names " +
        std::to_string(hardware.buses.size());
    return false;
  }
  if (arguments.joints.size() != 1) {
    *reason = "executed writes require exactly one --joint";
    return false;
  }
  if (arguments.joints.front() != hardware.joints.front().name) {
    *reason = "the selected joint is not the single configured actuator";
    return false;
  }
  if (hardware.joints.front().bus != hardware.buses.front().name) {
    *reason = "the single actuator does not name the single configured bus";
    return false;
  }
  return true;
}

void PrintUsage(std::ostream &out) {
  out << "usage: irmv_maintenance --config PATH <subcommand> [options]\n"
         "subcommands:\n"
         "  heartbeat-decode       show fresh feedback, error codes and age\n"
         "  motor-load-test        send torque to explicit joints\n"
         "  motor-load-test-can1   same, restricted to configured channel 1\n"
         "  motor-zero-reset       disable then reset zero for explicit "
         "joints\n"
         "  motor-zero-reset-single  the same for exactly one joint\n"
         "options:\n"
         "  --help, -h             show this message and exit\n"
         "  --execute              perform writes (default: dry run)\n"
         "  --isolated-bench       operator attestation required by every "
         "executed write;\n"
         "                         the configuration must name exactly one "
         "actuator on\n"
         "                         exactly one bus, with no coupled mechanism\n"
         "  --joint NAME           target joint (repeatable, required)\n"
         "  --torque-nm N          load torque, within runtime.torque_limits\n"
         "  --duration-ms N        load duration or heartbeat window\n"
         "  --rate-hz N            load/read rate (default 500)\n"
         "  --verify-position-tolerance-rad N\n"
         "  --verify-velocity-tolerance-rad-s N\n"
         "  --verify-timeout-ms N\n"
         "The flag attests physical isolation. Software cannot tell whether "
         "another\n"
         "drive shares the bus; check the bench before every executed run.\n";
}

bool IsFiniteFeedback(const protocol::JointFeedback &joint) {
  return std::isfinite(joint.q) && std::isfinite(joint.dq) &&
         std::isfinite(joint.tau_est);
}

bool IsCausalFresh(const protocol::JointFeedback &joint, std::uint64_t now_us,
                   std::uint64_t age_limit_us) {
  return joint.rx_stamp_us != 0 && joint.rx_stamp_us <= now_us &&
         now_us - joint.rx_stamp_us <= age_limit_us;
}

bool IsUsableFeedback(const protocol::JointFeedback &joint,
                      std::uint64_t now_us, std::uint64_t age_limit_us) {
  return joint.valid && joint.connected && joint.error_code == 0 &&
         IsFiniteFeedback(joint) && IsCausalFresh(joint, now_us, age_limit_us);
}

// Position and velocity bounds come from the deployment configuration; the
// maintenance tool does not invent a hardware threshold of its own.
std::string LimitViolation(const configuration::RuntimeConfig &config,
                           std::size_t index,
                           const protocol::JointFeedback &joint) {
  if (joint.q < config.position_min[index] ||
      joint.q > config.position_max[index]) {
    return "configured position limit exceeded";
  }
  if (!(std::abs(joint.dq) <= config.joint_velocity_limits[index])) {
    return "configured velocity limit exceeded";
  }
  return {};
}

int Heartbeat(const configuration::RuntimeConfig &config,
              const Arguments &arguments, hardware::DriverPort &port,
              std::ostream &out) {
  const long long duration_ms =
      arguments.duration_given ? arguments.duration_ms : 1000;
  if (!InstallStopHandlers()) {
    out << "heartbeat-decode: cannot install stop handlers\n";
    return kExitFailure;
  }
  const auto &hardware = *config.hardware;
  port.Open(hardware);
  const auto period = std::chrono::microseconds(
      1'000'000 / std::max<std::uint32_t>(arguments.rate_hz, 1));
  auto deadline = std::chrono::steady_clock::now();
  const auto end = deadline + std::chrono::milliseconds(duration_ms);
  while (!g_stop.load() && std::chrono::steady_clock::now() < end) {
    const protocol::FeedbackSnapshot snapshot = port.ReadLatest();
    const std::uint64_t now = MonotonicUs();
    for (std::size_t index = 0; index < hardware.joints.size(); ++index) {
      const configuration::HardwareJointConfig &mapping =
          hardware.joints[index];
      const protocol::JointFeedback &joint = snapshot.joints[index];
      const bool have_stamp = joint.rx_stamp_us != 0;
      out << mapping.name << " bus=" << mapping.bus
          << " motor=" << mapping.motor_id << " error=0x" << std::hex
          << joint.error_code << std::dec;
      if (have_stamp && now >= joint.rx_stamp_us) {
        out << " age_us=" << (now - joint.rx_stamp_us);
      } else {
        out << " age_us=none";
      }
      out << " freq_hz=" << std::fixed << std::setprecision(1) << joint.freq_hz
          << std::setprecision(6) << " q=" << joint.q << " dq=" << joint.dq
          << " tau_est=" << joint.tau_est << " valid=" << (joint.valid ? 1 : 0)
          << " connected=" << (joint.connected ? 1 : 0)
          << " temperature=unsupported voltage=unsupported\n";
    }
    out.flush();
    deadline += period;
    std::this_thread::sleep_until(deadline);
  }
  port.Close();
  return kExitOk;
}

int LoadTest(const configuration::RuntimeConfig &config,
             const Arguments &arguments, bool channel_one_only,
             hardware::DriverPort &port, MaintenancePort &maintenance,
             std::ostream &out) {
  const auto &hardware = *config.hardware;
  if (arguments.joints.empty()) {
    out << "motor-load-test: --joint is required; no joint is driven by "
           "default\n";
    return kExitUsage;
  }
  if (!arguments.torque_given || !arguments.duration_given) {
    out << "motor-load-test: --torque-nm and --duration-ms are required\n";
    return kExitUsage;
  }
  if (arguments.execute) {
    std::string reason;
    if (!CheckIsolatedBench(config, arguments, &reason)) {
      out << "motor-load-test: " << reason << "\n";
      return kExitUsage;
    }
  }
  std::vector<std::size_t> indices;
  for (const std::string &name : arguments.joints) {
    const std::size_t index = JointIndex(hardware, name);
    if (index == hardware.joints.size()) {
      out << "motor-load-test: unknown joint " << name << "\n";
      return kExitUsage;
    }
    for (const auto &binding : config.parallel_bindings) {
      if (index == binding.active_slots[0] ||
          index == binding.active_slots[1]) {
        out << "motor-load-test: " << name
            << " is a coupled actuator; use the runtime's paired control\n";
        return kExitUsage;
      }
    }
    const auto &mapping = hardware.joints[index];
    const configuration::BusConfig *bus = FindBus(hardware, mapping.bus);
    if (bus == nullptr) {
      out << "motor-load-test: joint " << name << " names an unknown bus\n";
      return kExitFailure;
    }
    if (channel_one_only && bus->channel != 1) {
      out << "motor-load-test-can1: joint " << name
          << " is not on a configured channel 1 bus\n";
      return kExitUsage;
    }
    if (std::abs(arguments.torque_nm) > config.torque_limits[index]) {
      out << "motor-load-test: torque " << arguments.torque_nm
          << " exceeds torque_limits[" << name
          << "]=" << config.torque_limits[index] << "\n";
      return kExitUsage;
    }
    indices.push_back(index);
  }

  const std::uint32_t count =
      static_cast<std::uint32_t>(hardware.joints.size());
  hardware::TorqueOutput output;
  output.count = count;
  for (const std::size_t index : indices) {
    output.torque[index] = arguments.torque_nm;
  }

  out << (arguments.execute ? "execute" : "dry-run") << ": "
      << arguments.joints.size() << " joint(s) at " << arguments.torque_nm
      << " Nm for " << arguments.duration_ms << " ms at " << arguments.rate_hz
      << " Hz\n";
  if (arguments.execute) {
    out << "  isolated-bench attestation accepted; the configuration names one "
           "actuator on one bus\n";
  }
  for (std::size_t index = 0; index < hardware.joints.size(); ++index) {
    out << "  " << hardware.joints[index].name
        << " torque=" << output.torque[index] << "\n";
  }
  if (!arguments.execute) {
    return kExitOk;
  }

  if (!InstallStopHandlers()) {
    out << "motor-load-test: cannot install stop handlers\n";
    return kExitFailure;
  }
  const std::size_t target = indices.front();
  const configuration::HardwareJointConfig &mapping = hardware.joints[target];
  port.Open(hardware);

  // --duration-ms bounds when a new nonzero submission may start, measured
  // from the completed open. The feedback preflight and the enable consume
  // this budget instead of extending it, so a slow start cannot buy a longer
  // window; it does not cap the elapsed time of a synchronous vendor call that
  // has already started. A stop request is honored at the next check after
  // such a call returns. Cleanup is still attempted under the lease; only
  // nonzero load submissions are bounded by the window.
  const auto load_deadline = std::chrono::steady_clock::now() +
                             std::chrono::milliseconds(arguments.duration_ms);

  // Torque is sent only after the selected actuator has usable feedback: a
  // sample that is causal, fresh under the deployment timeout, connected,
  // valid, finite and driver-error-free. The wait bound is the deployment's
  // own feedback timeout, not a new hardware guess, and it can never outlive
  // the load window.
  {
    const auto age_limit = config.timeouts.feedback_us;
    const auto feedback_deadline =
        std::chrono::steady_clock::now() +
        std::chrono::microseconds(
            static_cast<long long>(std::max<std::uint64_t>(age_limit, 1)));
    const auto wait_deadline = std::min(feedback_deadline, load_deadline);
    bool ready = false;
    std::string problem;
    while (!g_stop.load() && std::chrono::steady_clock::now() < wait_deadline) {
      const protocol::FeedbackSnapshot snapshot = port.ReadLatest();
      const std::uint64_t now_us = MonotonicUs();
      problem.clear();
      if (target >= snapshot.count) {
        problem = "no sample for the selected actuator";
      } else if (!IsUsableFeedback(snapshot.joints[target], now_us,
                                   age_limit)) {
        problem =
            "feedback is not causal, fresh, connected, valid and "
            "driver-error-free";
      } else {
        problem = LimitViolation(config, target, snapshot.joints[target]);
      }
      if (problem.empty()) {
        ready = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (!ready) {
      if (g_stop.load()) {
        out << "motor-load-test: stopped before enabling; no torque was "
               "written\n";
      } else {
        out << "motor-load-test: " << problem
            << " before the load test; no enable or torque was written\n";
      }
      port.Close();
      return kExitFailure;
    }
  }

  // Do not start the load phase after the window is already gone or a stop
  // was observed in the last preflight read: an enable followed immediately
  // by a zero and disable would be a write with no useful window.
  if (g_stop.load() || std::chrono::steady_clock::now() >= load_deadline) {
    if (g_stop.load()) {
      out << "motor-load-test: stopped before enabling; no torque was "
             "written\n";
    } else {
      out << "motor-load-test: the load window expired while waiting for "
             "feedback; no enable or torque was written\n";
    }
    port.Close();
    return kExitFailure;
  }

  bool failure = false;
  bool enable_attempted = false;
  auto FinishLoad = [&]() {
    bool clean = true;
    hardware::TorqueOutput zero;
    zero.count = count;
    bool zero_accepted = false;
    std::uint32_t zero_code = 0;
    std::string zero_exception;
    for (int attempt = 1; attempt <= kZeroCleanupAttempts; ++attempt) {
      try {
        const hardware::WriteResult stopped = port.SendTorque(zero);
        if (stopped.accepted) {
          zero_accepted = true;
          out << "motor-load-test: closing zero frame accepted after "
              << attempt << " attempt(s)\n";
          break;
        }
        zero_code = stopped.error_code;
        zero_exception.clear();
      } catch (const std::exception &exception) {
        zero_code = 0;
        zero_exception = exception.what();
      } catch (...) {
        zero_code = 0;
        zero_exception = "unknown exception";
      }
      if (attempt < kZeroCleanupAttempts) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    }
    if (!zero_accepted) {
      clean = false;
      if (zero_exception.empty()) {
        out << "motor-load-test: closing zero frame refused after "
            << kZeroCleanupAttempts << " attempt(s) (0x" << std::hex
            << zero_code << std::dec
            << "); the motor may still be applying the last torque; remove "
               "power from the bench\n";
      } else {
        out << "motor-load-test: closing zero frame threw on the last of "
            << kZeroCleanupAttempts << " attempt(s): " << zero_exception
            << "; the physical state is unconfirmed; remove power from the "
               "bench\n";
      }
    }
    // The disable is attempted even when the zero send failed or threw.
    try {
      const hardware::WriteResult disabled =
          maintenance.Disable(mapping.bus, mapping.motor_id);
      if (disabled.accepted) {
        out << "motor-load-test: disable accepted\n";
      } else {
        clean = false;
        out << "motor-load-test: disable refused (0x" << std::hex
            << disabled.error_code << std::dec
            << "); the motor may still be enabled\n";
      }
    } catch (const std::exception &exception) {
      clean = false;
      out << "motor-load-test: disable threw: " << exception.what()
          << "; the motor may still be enabled\n";
    } catch (...) {
      clean = false;
      out << "motor-load-test: disable threw an unknown exception; the motor "
             "may still be enabled\n";
    }
    return clean;
  };

  try {
    enable_attempted = true;
    const hardware::WriteResult enable =
        port.EnableMotor(mapping.bus, mapping.motor_id);
    if (!enable.accepted) {
      out << "motor-load-test: enable refused for " << mapping.name << " (0x"
          << std::hex << enable.error_code << std::dec
          << "); no torque was written\n";
      port.Close();
      return kExitFailure;
    }
    const auto period = std::chrono::microseconds(
        1'000'000 / std::max<std::uint32_t>(arguments.rate_hz, 1));
    auto next_send = std::chrono::steady_clock::now();
    std::uint64_t sends = 0;
    bool send_refused = false;
    std::string stop_reason;
    while (!g_stop.load() && std::chrono::steady_clock::now() < load_deadline) {
      const protocol::FeedbackSnapshot snapshot = port.ReadLatest();
      if (g_stop.load()) {
        break;
      }
      const std::uint64_t now_us = MonotonicUs();
      if (target >= snapshot.count ||
          !IsUsableFeedback(snapshot.joints[target], now_us,
                            config.timeouts.feedback_us)) {
        stop_reason =
            "feedback was lost, stale or faulted during the load "
            "test";
        failure = true;
        break;
      }
      stop_reason = LimitViolation(config, target, snapshot.joints[target]);
      if (!stop_reason.empty()) {
        failure = true;
        break;
      }
      // The read is a synchronous vendor call and may have blocked. Re-check
      // both conditions immediately before the write: once the deadline or a
      // stop request has been observed, no nonzero submission starts.
      if (g_stop.load() || std::chrono::steady_clock::now() >= load_deadline) {
        break;
      }
      const hardware::WriteResult result = port.SendTorque(output);
      if (!result.accepted) {
        out << "motor-load-test: send refused (0x" << std::hex
            << result.error_code << std::dec
            << "); a partial submission is not accepted by the port contract, "
               "but the physical state is unconfirmed\n";
        send_refused = true;
        failure = true;
        break;
      }
      ++sends;
      // Count the period from the later of the intended and the actual send
      // instant. A delayed iteration is not repaid as a catch-up burst, and
      // the last accepted frame is held until the window expires rather than
      // submitting cleanup as soon as no full period remains.
      const auto sent_at = std::chrono::steady_clock::now();
      next_send = std::max(next_send + period, sent_at + period);
      const auto wait_until = std::min(next_send, load_deadline);
      // The send is synchronous and may have blocked, and the next pace point
      // can be far away. Re-check the stop flag before waiting and bound each
      // sleep slice to the maintenance poll cadence, so a stop that arrived
      // while the send was in flight is not turned into a long sleep. The loop
      // top, not this wait, decides whether another submission starts.
      while (!g_stop.load() && std::chrono::steady_clock::now() < wait_until) {
        const auto slice =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(2);
        std::this_thread::sleep_until(std::min(slice, wait_until));
      }
    }
    if (g_stop.load()) {
      out << "motor-load-test: stopped by signal after " << sends
          << " torque frame(s)\n";
    } else if (!stop_reason.empty()) {
      out << "motor-load-test: " << stop_reason << " after " << sends
          << " torque frame(s)\n";
    }
    out << "motor-load-test: " << sends << " load frame(s) accepted\n";
    // A completed load needs at least one accepted nonzero frame. A window
    // consumed by the preflight or a slow enable is not a successful test;
    // cleanup still runs first. A stop after an accepted frame keeps its
    // existing exit semantics.
    if (sends == 0) {
      failure = true;
      if (!g_stop.load() && stop_reason.empty() && !send_refused) {
        out << "motor-load-test: the load window ended before a load frame "
               "was accepted\n";
      }
    }
    if (!FinishLoad()) {
      failure = true;
    }
  } catch (...) {
    // The lease is still held here: clean up the write path before the
    // dispatch layer closes the port and releases the lease.
    out << "motor-load-test: exception while driving; attempting zero then "
           "disable under the held device lease\n";
    if (enable_attempted) {
      FinishLoad();
    }
    throw;
  }

  port.Close();
  return failure ? kExitFailure : kExitOk;
}

int ZeroReset(const configuration::RuntimeConfig &config,
              const Arguments &arguments, bool single,
              hardware::DriverPort &port, MaintenancePort &maintenance,
              std::ostream &out) {
  const auto &hardware = *config.hardware;
  if (arguments.joints.empty()) {
    out << "motor-zero-reset: --joint is required; the broadcast path is "
           "refused because the controlled set cannot be proven\n";
    return kExitUsage;
  }
  if (single && arguments.joints.size() != 1) {
    out << "motor-zero-reset-single: exactly one --joint is required\n";
    return kExitUsage;
  }
  if (arguments.position_tolerance <= 0.0 ||
      arguments.velocity_tolerance <= 0.0 || arguments.verify_timeout_ms <= 0) {
    out << "motor-zero-reset: --verify-position-tolerance-rad, "
           "--verify-velocity-tolerance-rad-s and --verify-timeout-ms are "
           "required positive values\n";
    return kExitUsage;
  }
  if (arguments.execute) {
    std::string reason;
    if (!CheckIsolatedBench(config, arguments, &reason)) {
      out << "motor-zero-reset: " << reason << "\n";
      return kExitUsage;
    }
  }
  for (const std::string &name : arguments.joints) {
    if (FindJoint(hardware, name) == nullptr) {
      out << "motor-zero-reset: unknown joint " << name << "\n";
      return kExitUsage;
    }
  }
  out << (arguments.execute ? "execute" : "dry-run") << ": reset zero for";
  for (const std::string &name : arguments.joints) {
    out << " " << name;
  }
  out << " after disable; position tolerance " << arguments.position_tolerance
      << " rad, velocity tolerance " << arguments.velocity_tolerance
      << " rad/s, timeout " << arguments.verify_timeout_ms << " ms\n";
  if (arguments.execute) {
    out << "  isolated-bench attestation accepted; the configuration names one "
           "actuator on one bus\n";
  }
  out << "  firmware persistence is not acknowledged by this protocol; a "
         "successful fresh readback is not a reboot verification\n";
  if (!arguments.execute) {
    return kExitOk;
  }

  if (!InstallStopHandlers()) {
    out << "motor-zero-reset: cannot install stop handlers\n";
    return kExitFailure;
  }
  port.Open(hardware);

  const std::string &name = arguments.joints.front();
  const std::size_t index = JointIndex(hardware, name);
  const configuration::HardwareJointConfig &mapping = hardware.joints[index];

  const auto poll_period = std::chrono::milliseconds(2);
  const auto wait_limit =
      std::chrono::milliseconds(arguments.verify_timeout_ms);

  // Pre-reset observation: the motor must be reporting usable, stationary
  // feedback. A silent or moving motor is not calibrated evidence, and a
  // dry-run already returned before a device was opened.
  {
    const auto deadline = std::chrono::steady_clock::now() + wait_limit;
    bool ready = false;
    std::string problem;
    while (!g_stop.load() && std::chrono::steady_clock::now() < deadline) {
      const protocol::FeedbackSnapshot snapshot = port.ReadLatest();
      const std::uint64_t now_us = MonotonicUs();
      problem.clear();
      if (index >= snapshot.count) {
        problem = "no sample for the selected actuator";
      } else if (!IsUsableFeedback(snapshot.joints[index], now_us,
                                   config.timeouts.feedback_us)) {
        problem = "usable causal fresh connected fault-free feedback";
      } else if (!(std::abs(snapshot.joints[index].dq) <=
                   arguments.velocity_tolerance)) {
        problem = "stationary feedback before reset";
      }
      if (problem.empty()) {
        ready = true;
        break;
      }
      std::this_thread::sleep_for(poll_period);
    }
    if (!ready) {
      if (g_stop.load()) {
        out << "motor-zero-reset: stopped before any write; nothing was "
               "written\n";
      } else {
        out << "motor-zero-reset: no " << problem
            << " before reset; nothing was written\n";
      }
      port.Close();
      return kExitFailure;
    }
  }

  bool disable_attempted = false;
  bool disable_accepted = false;
  bool reset_attempted = false;
  bool reset_accepted = false;
  try {
    protocol::FeedbackSnapshot snapshot = port.ReadLatest();
    const std::uint64_t baseline_seq = snapshot.snapshot_seq;
    disable_attempted = true;
    const hardware::WriteResult disabled =
        maintenance.Disable(mapping.bus, mapping.motor_id);
    if (!disabled.accepted) {
      out << "motor-zero-reset: disable refused for " << name << " (0x"
          << std::hex << disabled.error_code << std::dec
          << "); no zero write was attempted; the calibration is unchanged by "
             "this tool\n";
      port.Close();
      return kExitFailure;
    }
    disable_accepted = true;
    // A sample received while the disable was in flight is not evidence of the
    // post-disable state; the boundary is taken after the call returns.
    const std::uint64_t disable_return_us = MonotonicUs();

    // The disable changes the drive state, so the pre-disable sample is not
    // evidence for the reset. Wait for a new stationary sample, still under
    // the accepted disable, before the zero write.
    bool new_sample = false;
    std::string problem;
    {
      const auto deadline = std::chrono::steady_clock::now() + wait_limit;
      while (!g_stop.load() && std::chrono::steady_clock::now() < deadline) {
        const protocol::FeedbackSnapshot latest = port.ReadLatest();
        const std::uint64_t now_us = MonotonicUs();
        problem.clear();
        if (index >= latest.count) {
          problem = "new sample after disable";
        } else if (!IsUsableFeedback(latest.joints[index], now_us,
                                     config.timeouts.feedback_us)) {
          problem =
              "new usable causal fresh connected fault-free feedback "
              "after disable";
        } else if (latest.snapshot_seq <= baseline_seq ||
                   latest.joints[index].rx_stamp_us <= disable_return_us) {
          problem = "a new feedback sample after disable";
        } else if (!(std::abs(latest.joints[index].dq) <=
                     arguments.velocity_tolerance)) {
          problem = "stationary feedback after disable";
        }
        if (problem.empty()) {
          snapshot = latest;
          new_sample = true;
          break;
        }
        std::this_thread::sleep_for(poll_period);
      }
    }
    if (!new_sample) {
      if (g_stop.load()) {
        out << "motor-zero-reset: stopped after the disable was accepted and "
               "before the zero write; no zero write was sent; the calibration "
               "is unchanged by this tool, and the motor may be disabled\n";
      } else {
        out << "motor-zero-reset: disable accepted but no " << problem
            << "; no zero write was sent; the calibration is unchanged by "
               "this tool, and the motor may be disabled\n";
      }
      port.Close();
      return kExitFailure;
    }
    if (g_stop.load()) {
      out << "motor-zero-reset: stopped before the zero write; no zero write "
             "was sent; the calibration is unchanged by this tool, and the "
             "motor may be disabled\n";
      port.Close();
      return kExitFailure;
    }

    reset_attempted = true;
    const hardware::WriteResult reset =
        maintenance.ResetZero(mapping.bus, mapping.motor_id);
    if (!reset.accepted) {
      out << "motor-zero-reset: reset refused for " << name << " (0x"
          << std::hex << reset.error_code << std::dec
          << "); no zero write was accepted; the calibration is unchanged by "
             "this tool; the disable was accepted, but the host result is not "
             "physical proof that the motor is disabled\n";
      port.Close();
      return kExitFailure;
    }
    reset_accepted = true;
    // The reset boundary is taken only after the submit call returns, for both
    // the receive stamp and the coherent snapshot sequence. A frame received
    // while the reset was in flight is not evidence of the new zero.
    const std::uint64_t reset_return_us = MonotonicUs();
    const std::uint64_t post_reset_seq = port.ReadLatest().snapshot_seq;

    bool verified = false;
    bool cancelled = false;
    std::string verify_problem;
    const auto expected = -static_cast<double>(mapping.direction) *
                          mapping.encoder_offset / mapping.reduction_ratio;
    const auto deadline = std::chrono::steady_clock::now() + wait_limit;
    while (std::chrono::steady_clock::now() < deadline) {
      if (g_stop.load()) {
        cancelled = true;
        break;
      }
      const protocol::FeedbackSnapshot latest = port.ReadLatest();
      if (g_stop.load()) {
        cancelled = true;
        break;
      }
      const std::uint64_t now_us = MonotonicUs();
      verify_problem.clear();
      if (index >= latest.count) {
        verify_problem = "no sample after the zero write";
      } else if (!IsUsableFeedback(latest.joints[index], now_us,
                                   config.timeouts.feedback_us)) {
        verify_problem =
            "causal fresh connected fault-free feedback after the zero "
            "write";
      } else if (latest.snapshot_seq <= post_reset_seq ||
                 latest.joints[index].rx_stamp_us <= reset_return_us) {
        verify_problem = "a feedback sample newer than the zero write";
      } else if (std::abs(latest.joints[index].q - expected) >
                 arguments.position_tolerance) {
        verify_problem = "position within the explicit tolerance";
      } else if (std::abs(latest.joints[index].dq) >
                 arguments.velocity_tolerance) {
        verify_problem = "velocity within the explicit tolerance";
      }
      if (verify_problem.empty()) {
        verified = true;
        break;
      }
      std::this_thread::sleep_for(poll_period);
    }

    out << "motor-zero-reset: " << name
        << (verified ? " fresh readback passed" : " fresh readback failed")
        << "\n";
    if (!verified) {
      out << "motor-zero-reset: the zero write was accepted by the host";
      if (cancelled) {
        out << " and the run was cancelled before verification";
      }
      out << "; the calibration may have changed; do not assume the previous "
             "zero";
      if (!verify_problem.empty()) {
        out << " (last verification problem: " << verify_problem << ")";
      }
      out << "\n";
    }
    port.Close();
    return verified ? kExitOk : kExitFailure;
  } catch (...) {
    // The port and lease stay open here so cleanup can use them.
    out << "motor-zero-reset: exception while writing; best-effort cleanup "
           "under the held device lease\n";
    if (disable_attempted) {
      try {
        const hardware::WriteResult again =
            maintenance.Disable(mapping.bus, mapping.motor_id);
        if (again.accepted) {
          out << "motor-zero-reset: cleanup disable accepted\n";
        } else {
          out << "motor-zero-reset: cleanup disable refused (0x" << std::hex
              << again.error_code << std::dec
              << "); the motor may still be enabled\n";
        }
      } catch (const std::exception &exception) {
        out << "motor-zero-reset: cleanup disable threw: " << exception.what()
            << "; the motor may still be enabled\n";
      } catch (...) {
        out << "motor-zero-reset: cleanup disable threw an unknown exception; "
               "the motor may still be enabled\n";
      }
    }
    if (reset_accepted) {
      out << "motor-zero-reset: the zero write was accepted before the "
             "exception; the calibration may have changed\n";
    } else if (reset_attempted) {
      out << "motor-zero-reset: the zero write submission was attempted but "
             "not confirmed; the calibration may have changed\n";
    } else {
      out << "motor-zero-reset: no zero write was attempted; the calibration "
             "is unchanged by this tool\n";
    }
    throw;
  }
}

int Execute(const configuration::RuntimeConfig &config, const Arguments &parsed,
            hardware::DriverPort &port, MaintenancePort &maintenance,
            std::ostream &out) {
  g_stop.store(false);
  if (!config.hardware) {
    out << "irmv_maintenance: the configuration carries no hardware table\n";
    return kExitFailure;
  }

  try {
    if (parsed.command == "heartbeat-decode") {
      return Heartbeat(config, parsed, port, out);
    }
    if (parsed.command == "motor-load-test") {
      return LoadTest(config, parsed, false, port, maintenance, out);
    }
    if (parsed.command == "motor-load-test-can1") {
      return LoadTest(config, parsed, true, port, maintenance, out);
    }
    if (parsed.command == "motor-zero-reset") {
      return ZeroReset(config, parsed, false, port, maintenance, out);
    }
    if (parsed.command == "motor-zero-reset-single") {
      return ZeroReset(config, parsed, true, port, maintenance, out);
    }
  } catch (const std::exception &exception) {
    // Close while the lease is still held, so port cleanup happens before the
    // lease is released.
    port.Close();
    out << "irmv_maintenance: " << exception.what() << "\n";
    return kExitFailure;
  } catch (...) {
    port.Close();
    out << "irmv_maintenance: unknown exception\n";
    return kExitFailure;
  }

  out << "irmv_maintenance: unknown subcommand " << parsed.command << "\n";
  PrintUsage(out);
  return kExitUsage;
}

}  // namespace

hardware::WriteResult DriverPortMaintenancePort::Disable(
    const std::string &bus_name, std::uint32_t motor_id) {
  return port_.SendMotorCommand(bus_name, motor_id,
                                hardware::kDisableMotorCommand);
}

hardware::WriteResult DriverPortMaintenancePort::ResetZero(
    const std::string &bus_name, std::uint32_t motor_id) {
  return port_.SendMotorCommand(bus_name, motor_id, kResetZeroCommand);
}

int RunWithConfig(const configuration::RuntimeConfig &config,
                  const std::vector<std::string> &arguments,
                  hardware::DriverPort &port, MaintenancePort &maintenance,
                  std::ostream &out) {
  Arguments parsed;
  std::string error;
  if (!Parse(arguments, false, &parsed, &error)) {
    out << "irmv_maintenance: " << error << "\n";
    PrintUsage(out);
    return kExitUsage;
  }
  return Execute(config, parsed, port, maintenance, out);
}

int Run(const std::vector<std::string> &arguments, hardware::DriverPort &port,
        MaintenancePort &maintenance, std::ostream &out) {
  for (const std::string &argument : arguments) {
    if (argument == "--help" || argument == "-h") {
      PrintUsage(out);
      return kExitOk;
    }
  }
  Arguments parsed;
  std::string error;
  if (!Parse(arguments, true, &parsed, &error)) {
    out << "irmv_maintenance: " << error << "\n";
    PrintUsage(out);
    return kExitUsage;
  }

  configuration::RuntimeConfig config;
  try {
    config = configuration::LoadConfig(parsed.config_path);
  } catch (const std::exception &exception) {
    out << "irmv_maintenance: configuration error: " << exception.what()
        << "\n";
    return kExitFailure;
  }
  return Execute(config, parsed, port, maintenance, out);
}

}  // namespace irmv::maintenance
