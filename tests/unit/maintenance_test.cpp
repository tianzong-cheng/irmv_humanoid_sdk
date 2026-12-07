#include <sys/stat.h>

#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "irmv/configuration/config.hpp"
#include "irmv/hardware/device_lease.hpp"
#include "irmv/maintenance/commands.hpp"
#include "irmv/maintenance/leased_driver_port.hpp"
#include "support/check.hpp"
#include "support/scripted_driver_port.hpp"

namespace {

using irmv::configuration::BusConfig;
using irmv::configuration::HardwareConfig;
using irmv::configuration::HardwareJointConfig;
using irmv::configuration::RuntimeConfig;
using irmv::hardware::DriverPort;
using irmv::hardware::ScriptedDriverPort;
using irmv::hardware::TorqueOutput;
using irmv::hardware::WriteResult;
using irmv::maintenance::DriverPortMaintenancePort;
using irmv::maintenance::LeasedDriverPort;
using irmv::maintenance::MaintenancePort;
using irmv::maintenance::RunWithConfig;

constexpr std::uint8_t kDisable = irmv::hardware::kDisableMotorCommand;
constexpr std::uint8_t kReset = 0xFF;

std::uint64_t NowUs() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

// Produce a receive stamp a few microseconds after the pre-write instant, so
// a scripted sample is genuinely newer without being in the future.
std::uint64_t FreshStamp() {
  std::this_thread::sleep_for(std::chrono::microseconds(20));
  return NowUs();
}

class RecordingMaintenance final : public MaintenancePort {
 public:
  WriteResult Disable(const std::string &bus_name,
                      std::uint32_t motor_id) override {
    calls.push_back("disable:" + bus_name + ":" + std::to_string(motor_id));
    if (on_disable) {
      on_disable();
    }
    return disable_result;
  }
  WriteResult ResetZero(const std::string &bus_name,
                        std::uint32_t motor_id) override {
    calls.push_back("reset:" + bus_name + ":" + std::to_string(motor_id));
    if (on_reset) {
      on_reset();
    }
    return reset_result;
  }

  WriteResult disable_result{true, 0};
  WriteResult reset_result{true, 0};
  std::vector<std::string> calls;
  std::function<void()> on_disable;
  std::function<void()> on_reset;
};

struct Fixture {
  ScriptedDriverPort port;
  RecordingMaintenance maintenance;
  DriverPortMaintenancePort adapter{port};
  std::ostringstream out;
};

RuntimeConfig MultiAxisConfig() {
  RuntimeConfig config;
  config.schema_version = 1;
  config.joint_names = {"test_left", "test_right"};
  for (std::size_t index = 0; index < 2; ++index) {
    config.position_min[index] = -2.0;
    config.position_max[index] = 2.0;
    config.joint_velocity_limits[index] = 10.0;
    config.torque_limits[index] = 20.0;
  }
  config.timeouts.feedback_us = 20000;

  HardwareConfig hardware;
  hardware.buses.push_back(
      BusConfig{"can0", 41, 0, 0, 1000000, 5000000, true, false});
  hardware.buses.push_back(
      BusConfig{"can1", 41, 0, 1, 1000000, 5000000, true, false});
  HardwareJointConfig left;
  left.name = "test_left";
  left.bus = "can0";
  left.motor_id = 1;
  left.direction = 1;
  left.reduction_ratio = 36.0;
  left.encoder_offset = 0.0;
  left.torque_constant = 0.1;
  hardware.joints.push_back(left);
  HardwareJointConfig right;
  right.name = "test_right";
  right.bus = "can1";
  right.motor_id = 7;
  right.direction = -1;
  right.reduction_ratio = 10.0;
  right.encoder_offset = 0.25;
  right.torque_constant = 0.13;
  hardware.joints.push_back(right);
  config.hardware = hardware;
  return config;
}

int CallWithConfig(Fixture &fixture, const RuntimeConfig &config,
                   std::vector<std::string> arguments) {
  return RunWithConfig(config, arguments, fixture.port, fixture.adapter,
                       fixture.out);
}

int Call(Fixture &fixture, std::vector<std::string> arguments) {
  return CallWithConfig(fixture, MultiAxisConfig(), std::move(arguments));
}

bool Contains(const std::string &text, const std::string &needle) {
  return text.find(needle) != std::string::npos;
}
// Delivers scripted samples only from ReadLatest calls, which happen after the
// corresponding motor command returned. A sample injected inside the command
// callback is deliberately not used: it cannot be newer than the command
// boundary.
// A port whose zero torque submission throws, to exercise load-test cleanup
// ordering: the disable must still be attempted.
class ThrowingZeroPort final : public DriverPort {
 public:
  explicit ThrowingZeroPort(ScriptedDriverPort &inner) : inner_(inner) {}

  void Open(const irmv::configuration::HardwareConfig &hardware) override {
    inner_.Open(hardware);
  }
  irmv::protocol::FeedbackSnapshot ReadLatest() override {
    return inner_.ReadLatest();
  }
  WriteResult SendTorque(const TorqueOutput &output) override {
    if (output.torque[0] == 0.0) {
      throw std::runtime_error("scripted zero send failure");
    }
    return inner_.SendTorque(output);
  }
  WriteResult EnableMotor(const std::string &bus_name,
                          std::uint32_t motor_id) override {
    return inner_.EnableMotor(bus_name, motor_id);
  }
  WriteResult SendMotorCommand(const std::string &bus_name,
                               std::uint32_t motor_id,
                               std::uint8_t command) override {
    return inner_.SendMotorCommand(bus_name, motor_id, command);
  }
  void Close() noexcept override { inner_.Close(); }

 private:
  ScriptedDriverPort &inner_;
};

// A port whose chosen read blocks like an unresolved synchronous vendor call.
// The scripted inner port supplies the sample after the block, so the only
// thing that changed is time: a sample returned after the load deadline must
// not become a nonzero submission, and a late iteration must not be repaid as
// a burst of them.
class DelayedReadPort final : public DriverPort {
 public:
  DelayedReadPort(ScriptedDriverPort &inner, int delayed_read,
                  std::chrono::milliseconds delay)
      : inner_(inner), delayed_read_(delayed_read), delay_(delay) {}

  void Open(const irmv::configuration::HardwareConfig &hardware) override {
    inner_.Open(hardware);
  }
  irmv::protocol::FeedbackSnapshot ReadLatest() override {
    ++read_calls;
    if (read_calls == delayed_read_) {
      std::this_thread::sleep_for(delay_);
    }
    return inner_.ReadLatest();
  }
  WriteResult SendTorque(const TorqueOutput &output) override {
    const auto submitted_at = std::chrono::steady_clock::now();
    const WriteResult result = inner_.SendTorque(output);
    if (output.torque[0] != 0.0) {
      load_submissions.push_back(submitted_at);
    }
    return result;
  }
  WriteResult EnableMotor(const std::string &bus_name,
                          std::uint32_t motor_id) override {
    return inner_.EnableMotor(bus_name, motor_id);
  }
  WriteResult SendMotorCommand(const std::string &bus_name,
                               std::uint32_t motor_id,
                               std::uint8_t command) override {
    return inner_.SendMotorCommand(bus_name, motor_id, command);
  }
  void Close() noexcept override { inner_.Close(); }

  int read_calls{0};
  std::vector<std::chrono::steady_clock::time_point> load_submissions;

 private:
  ScriptedDriverPort &inner_;
  int delayed_read_;
  std::chrono::milliseconds delay_;
};

// A port whose enable blocks like a slow synchronous vendor call, to prove a
// consumed window with no accepted load frame is a failed run, not a silent
// success.
class DelayedEnablePort final : public DriverPort {
 public:
  DelayedEnablePort(ScriptedDriverPort &inner, std::chrono::milliseconds delay)
      : inner_(inner), delay_(delay) {}

  void Open(const irmv::configuration::HardwareConfig &hardware) override {
    inner_.Open(hardware);
  }
  irmv::protocol::FeedbackSnapshot ReadLatest() override {
    return inner_.ReadLatest();
  }
  WriteResult SendTorque(const TorqueOutput &output) override {
    return inner_.SendTorque(output);
  }
  WriteResult EnableMotor(const std::string &bus_name,
                          std::uint32_t motor_id) override {
    std::this_thread::sleep_for(delay_);
    return inner_.EnableMotor(bus_name, motor_id);
  }
  WriteResult SendMotorCommand(const std::string &bus_name,
                               std::uint32_t motor_id,
                               std::uint8_t command) override {
    return inner_.SendMotorCommand(bus_name, motor_id, command);
  }
  void Close() noexcept override { inner_.Close(); }

 private:
  ScriptedDriverPort &inner_;
  std::chrono::milliseconds delay_;
};

// A port that raises the stop signal after an accepted nonzero send returns,
// like a stop that arrived while the synchronous send was in flight.
class StopAfterSendPort final : public DriverPort {
 public:
  explicit StopAfterSendPort(ScriptedDriverPort &inner) : inner_(inner) {}

  void Open(const irmv::configuration::HardwareConfig &hardware) override {
    inner_.Open(hardware);
  }
  irmv::protocol::FeedbackSnapshot ReadLatest() override {
    return inner_.ReadLatest();
  }
  WriteResult SendTorque(const TorqueOutput &output) override {
    const WriteResult result = inner_.SendTorque(output);
    if (output.torque[0] != 0.0) {
      std::raise(SIGTERM);
    }
    return result;
  }
  WriteResult EnableMotor(const std::string &bus_name,
                          std::uint32_t motor_id) override {
    return inner_.EnableMotor(bus_name, motor_id);
  }
  WriteResult SendMotorCommand(const std::string &bus_name,
                               std::uint32_t motor_id,
                               std::uint8_t command) override {
    return inner_.SendMotorCommand(bus_name, motor_id, command);
  }
  void Close() noexcept override { inner_.Close(); }

 private:
  ScriptedDriverPort &inner_;
};

// A maintenance port whose zero-reset submission throws after the disable.
class ThrowingResetMaintenance final : public MaintenancePort {
 public:
  explicit ThrowingResetMaintenance(MaintenancePort &inner) : inner_(inner) {}
  WriteResult Disable(const std::string &bus_name,
                      std::uint32_t motor_id) override {
    return inner_.Disable(bus_name, motor_id);
  }
  WriteResult ResetZero(const std::string &, std::uint32_t) override {
    throw std::runtime_error("scripted reset submission failure");
  }

 private:
  MaintenancePort &inner_;
};

class PostCommandSamples {
 public:
  explicit PostCommandSamples(Fixture &fixture) : fixture_(fixture) {
    fixture_.port.on_command = [this](const ScriptedDriverPort::Command &cmd) {
      if (cmd.command == kDisable) {
        disable_sent_ = true;
      } else if (cmd.command == kReset) {
        reset_sent_ = true;
      }
    };
    fixture_.port.before_read = [this] {
      if (reset_sent_) {
        if (reset_sample) {
          reset_sample();
        }
      } else if (disable_sent_) {
        if (disable_sample) {
          disable_sample();
        }
      }
    };
  }

  void Disable(std::function<void()> sample) {
    disable_sample = std::move(sample);
  }
  void Reset(std::function<void()> sample) { reset_sample = std::move(sample); }

 private:
  Fixture &fixture_;
  bool disable_sent_{false};
  bool reset_sent_{false};
  std::function<void()> disable_sample;
  std::function<void()> reset_sample;
};

// A synthetic isolated configuration: one actuator, one bus, no coupling. The
// fields match what maintenance consumes; the real loader is exercised by the
// multi-axis fixture below.
RuntimeConfig IsolatedConfig(std::uint32_t channel = 0) {
  RuntimeConfig config;
  config.schema_version = 1;
  config.joint_names = {"bench"};
  config.position_min[0] = -2.0;
  config.position_max[0] = 2.0;
  config.joint_velocity_limits[0] = 10.0;
  config.torque_limits[0] = 20.0;
  config.timeouts.feedback_us = 20000;

  HardwareConfig hardware;
  hardware.buses.push_back(
      BusConfig{"bench_can", 41, 0, channel, 1000000, 5000000, true, false});
  HardwareJointConfig joint;
  joint.name = "bench";
  joint.bus = "bench_can";
  joint.motor_id = 1;
  joint.direction = 1;
  joint.reduction_ratio = 1.0;
  joint.encoder_offset = 0.0;
  joint.torque_constant = 0.1;
  hardware.joints.push_back(joint);
  config.hardware = hardware;
  return config;
}

void Prime(Fixture &fixture, double q = 0.0, double dq = 0.0,
           std::uint32_t error = 0, bool connected = true) {
  auto &snapshot = fixture.port.snapshot;
  snapshot.count = 1;
  auto &joint = snapshot.joints[0];
  joint.valid = true;
  joint.connected = connected;
  joint.q = q;
  joint.dq = dq;
  joint.tau_est = 0.0;
  joint.error_code = error;
  joint.rx_stamp_us = NowUs();
}

void SetSample(Fixture &fixture, std::uint64_t stamp, double q = 0.0,
               double dq = 0.0, std::uint32_t error = 0,
               bool connected = true) {
  auto &snapshot = fixture.port.snapshot;
  snapshot.count = 1;
  auto &joint = snapshot.joints[0];
  joint.valid = true;
  joint.connected = connected;
  joint.q = q;
  joint.dq = dq;
  joint.tau_est = 0.0;
  joint.error_code = error;
  joint.rx_stamp_us = stamp;
}

std::vector<std::string> LoadArgs(bool execute = true, bool isolated = true) {
  std::vector<std::string> args{
      "motor-load-test", "--joint", "bench",     "--torque-nm", "-1.5",
      "--duration-ms",   "10",      "--rate-hz", "200"};
  if (isolated) {
    args.push_back("--isolated-bench");
  }
  if (execute) {
    args.push_back("--execute");
  }
  return args;
}

std::vector<std::string> ZeroArgs(bool execute = true, bool isolated = true) {
  std::vector<std::string> args{"motor-zero-reset",
                                "--joint",
                                "bench",
                                "--verify-position-tolerance-rad",
                                "0.01",
                                "--verify-velocity-tolerance-rad-s",
                                "0.1",
                                "--verify-timeout-ms",
                                "50"};
  if (isolated) {
    args.push_back("--isolated-bench");
  }
  if (execute) {
    args.push_back("--execute");
  }
  return args;
}

}  // namespace

class TemporaryLockDirectory {
 public:
  TemporaryLockDirectory() {
    static unsigned int next_id = 0;
    path_ = std::filesystem::temp_directory_path() /
            ("irmv-maintenance-lock-" + std::to_string(next_id++));
    std::filesystem::create_directories(path_);
    ::chmod(path_.c_str(), 0700);
    ::setenv("IRMV_LOCK_DIR", path_.c_str(), 1);
  }
  ~TemporaryLockDirectory() {
    ::unsetenv("IRMV_LOCK_DIR");
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
  }

 private:
  std::filesystem::path path_;
};

int main() {
  const TemporaryLockDirectory locks;

  // --help is a successful, hardware-free invocation: the installer probes the
  // installed binary with it as the service user.
  {
    Fixture fixture;
    std::vector<std::string> help{"--help"};
    CHECK(irmv::maintenance::Run(help, fixture.port, fixture.adapter,
                                 fixture.out) == 0);
    CHECK(Contains(fixture.out.str(), "usage: irmv_maintenance"));
    CHECK(fixture.port.open_calls == 0);
  }
  {
    Fixture fixture;
    std::vector<std::string> help{"-h"};
    CHECK(irmv::maintenance::Run(help, fixture.port, fixture.adapter,
                                 fixture.out) == 0);
    CHECK(Contains(fixture.out.str(), "usage: irmv_maintenance"));
    CHECK(fixture.port.open_calls == 0);
  }

  // Heartbeat output carries the full 32 bit error, the host age and the
  // unsupported measurements, and it opens the port read-only.
  {
    Fixture fixture;
    fixture.port.snapshot.count = 2;
    fixture.port.snapshot.joints[0].valid = true;
    fixture.port.snapshot.joints[0].connected = true;
    fixture.port.snapshot.joints[0].rx_stamp_us = NowUs();
    fixture.port.snapshot.joints[0].error_code = 0x80010000u;
    fixture.port.snapshot.joints[0].freq_hz = 500.0;
    CHECK(Call(fixture, {"heartbeat-decode", "--duration-ms", "2", "--rate-hz",
                         "100"}) == 0);
    CHECK(fixture.port.open_calls == 1);
    CHECK(Contains(fixture.out.str(), "error=0x80010000"));
    CHECK(Contains(fixture.out.str(), "age_us="));
    CHECK(Contains(fixture.out.str(), "temperature=unsupported"));
    CHECK(Contains(fixture.out.str(), "voltage=unsupported"));
    CHECK(fixture.port.enable_calls == 0);
    CHECK(fixture.port.send_calls == 0);
    CHECK(fixture.port.command_calls == 0);
  }

  // A multi-axis dry run stays a plan: no device is opened, nothing is sent.
  {
    Fixture fixture;
    CHECK(Call(fixture, {"motor-load-test", "--joint", "test_left",
                         "--torque-nm", "1", "--duration-ms", "5"}) == 0);
    CHECK(fixture.port.open_calls == 0);
    CHECK(fixture.port.send_calls == 0);
    CHECK(fixture.port.command_calls == 0);
    CHECK(Contains(fixture.out.str(), "dry-run"));
    CHECK(Contains(fixture.out.str(), "test_left torque=1"));
    CHECK(Contains(fixture.out.str(), "test_right torque=0"));
  }

  // A multi-axis zero reset dry run also prints only.
  {
    Fixture fixture;
    CHECK(Call(fixture, {"motor-zero-reset", "--joint", "test_left",
                         "--verify-position-tolerance-rad", "0.01",
                         "--verify-velocity-tolerance-rad-s", "0.1",
                         "--verify-timeout-ms", "10"}) == 0);
    CHECK(fixture.port.open_calls == 0);
    CHECK(fixture.port.commands.empty());
    CHECK(Contains(fixture.out.str(), "dry-run"));
  }

  // The can1 variant is constrained by the configured channel, not by the bus
  // name. An isolated channel-0 bench is refused and a channel-1 bench runs.
  {
    const auto channel_zero = IsolatedConfig(0);
    Fixture fixture;
    Prime(fixture);
    auto args = LoadArgs();
    args[0] = "motor-load-test-can1";
    CHECK(CallWithConfig(fixture, channel_zero, args) == 2);
    CHECK(fixture.port.open_calls == 0);

    const auto channel_one = IsolatedConfig(1);
    Fixture channel_one_fixture;
    Prime(channel_one_fixture);
    channel_one_fixture.port.before_read = [&channel_one_fixture] {
      Prime(channel_one_fixture);
    };
    CHECK(CallWithConfig(channel_one_fixture, channel_one, args) == 0);
    CHECK(channel_one_fixture.port.enable_calls == 1);
    CHECK(channel_one_fixture.port.enabled[0] == "bench_can:1");
    CHECK(channel_one_fixture.port.send_calls >= 2);
  }

  // Unknown joints and out-of-range torque are still refused before Open.
  {
    Fixture unknown;
    CHECK(Call(unknown, {"motor-load-test", "--joint", "missing", "--torque-nm",
                         "1", "--duration-ms", "5"}) == 2);
    CHECK(unknown.port.open_calls == 0);
    const auto config = IsolatedConfig();
    Fixture over_torque;
    CHECK(CallWithConfig(
              over_torque, config,
              {"motor-load-test", "--joint", "bench", "--torque-nm", "100",
               "--duration-ms", "5", "--execute", "--isolated-bench"}) == 2);
    CHECK(over_torque.port.open_calls == 0);
  }

  // Duration, rate and verification tolerances have explicit upper bounds, so
  // a typo cannot turn a bench check into an unbounded experiment.
  {
    const auto config = IsolatedConfig();
    Fixture duration;
    CHECK(CallWithConfig(duration, config,
                         {"motor-load-test", "--joint", "bench", "--torque-nm",
                          "1", "--duration-ms", "60001", "--execute",
                          "--isolated-bench"}) == 2);
    CHECK(duration.port.open_calls == 0);
    Fixture rate;
    CHECK(CallWithConfig(rate, config,
                         {"motor-load-test", "--joint", "bench", "--torque-nm",
                          "1", "--duration-ms", "5", "--rate-hz", "1001",
                          "--execute", "--isolated-bench"}) == 2);
    CHECK(rate.port.open_calls == 0);
    Fixture position;
    CHECK(CallWithConfig(position, config,
                         {"motor-zero-reset", "--joint", "bench",
                          "--verify-position-tolerance-rad", "0.51",
                          "--verify-velocity-tolerance-rad-s", "0.1",
                          "--verify-timeout-ms", "10", "--execute",
                          "--isolated-bench"}) == 2);
    CHECK(position.port.open_calls == 0);
    Fixture velocity;
    CHECK(CallWithConfig(velocity, config,
                         {"motor-zero-reset", "--joint", "bench",
                          "--verify-position-tolerance-rad", "0.01",
                          "--verify-velocity-tolerance-rad-s", "5.1",
                          "--verify-timeout-ms", "10", "--execute",
                          "--isolated-bench"}) == 2);
    CHECK(velocity.port.open_calls == 0);
    Fixture timeout;
    CHECK(CallWithConfig(timeout, config,
                         {"motor-zero-reset", "--joint", "bench",
                          "--verify-position-tolerance-rad", "0.01",
                          "--verify-velocity-tolerance-rad-s", "0.1",
                          "--verify-timeout-ms", "60001", "--execute",
                          "--isolated-bench"}) == 2);
    CHECK(timeout.port.open_calls == 0);
  }

  // Executed writes are refused before Open on a multi-actuator configuration,
  // both with and without the isolated-bench attestation.
  {
    Fixture fixture;
    CHECK(Call(fixture,
               {"motor-load-test", "--joint", "test_left", "--torque-nm", "1",
                "--duration-ms", "5", "--execute", "--isolated-bench"}) == 2);
    CHECK(fixture.port.open_calls == 0);
    CHECK(fixture.port.send_calls == 0);
    Fixture no_flag;
    CHECK(
        Call(no_flag, {"motor-load-test", "--joint", "test_left", "--torque-nm",
                       "1", "--duration-ms", "5", "--execute"}) == 2);
    CHECK(no_flag.port.open_calls == 0);
    CHECK(Contains(no_flag.out.str(), "--isolated-bench"));
  }

  // The same refusal applies to the zero-reset write path.
  {
    Fixture fixture;
    CHECK(Call(fixture, {"motor-zero-reset", "--joint", "test_left",
                         "--verify-position-tolerance-rad", "0.01",
                         "--verify-velocity-tolerance-rad-s", "0.1",
                         "--verify-timeout-ms", "10", "--execute",
                         "--isolated-bench"}) == 2);
    CHECK(fixture.port.open_calls == 0);
    CHECK(fixture.port.commands.empty());
  }

  // An executed write on an isolated configuration still needs
  // --isolated-bench.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    CHECK(CallWithConfig(fixture, config, LoadArgs(true, false)) == 2);
    CHECK(fixture.port.open_calls == 0);
    CHECK(fixture.port.send_calls == 0);
    CHECK(Contains(fixture.out.str(), "attest"));
  }

  // A coupled mechanism is refused even with the attestation.
  {
    auto config = IsolatedConfig();
    config.hardware->parallel_ankles.push_back({});
    Fixture fixture;
    Prime(fixture);
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 2);
    CHECK(fixture.port.open_calls == 0);
    CHECK(fixture.port.send_calls == 0);
    CHECK(Contains(fixture.out.str(), "coupled"));
  }

  // Exactly one actuator on exactly one bus: a second bus is refused.
  {
    auto config = IsolatedConfig();
    config.hardware->buses.push_back(
        BusConfig{"bench_can_2", 41, 0, 1, 1000000, 5000000, true, false});
    Fixture fixture;
    Prime(fixture);
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 2);
    CHECK(fixture.port.open_calls == 0);
    CHECK(Contains(fixture.out.str(), "exactly one bus"));
  }

  // A successful load test drives only the selected actuator, then sends zero
  // and disables it, all under the same open port.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    std::size_t sends_at_disable = 0;
    fixture.maintenance.on_disable = [&fixture, &sends_at_disable] {
      sends_at_disable = static_cast<std::size_t>(fixture.port.send_calls);
    };
    CHECK(RunWithConfig(config, LoadArgs(), fixture.port, fixture.maintenance,
                        fixture.out) == 0);
    CHECK(fixture.port.open_calls == 1);
    CHECK(fixture.port.close_calls == 1);
    CHECK(fixture.port.enable_calls == 1);
    CHECK(fixture.port.enabled.size() == 1);
    CHECK(fixture.port.enabled[0] == "bench_can:1");
    CHECK(fixture.port.send_calls >= 2);
    CHECK(fixture.port.sends.front().output.count == 1);
    CHECK(fixture.port.sends.front().output.torque[0] == -1.5);
    CHECK(fixture.port.sends.back().output.torque[0] == 0.0);
    CHECK(fixture.port.command_calls == 0);
    CHECK(fixture.maintenance.calls.size() == 1);
    CHECK(fixture.maintenance.calls.front() == "disable:bench_can:1");
    CHECK(sends_at_disable ==
          static_cast<std::size_t>(fixture.port.send_calls));
    CHECK(Contains(fixture.out.str(), "isolated-bench attestation accepted"));
  }

  // A preflight read that returns only after the load window cannot still
  // start a load phase: the window is fixed from the open, so no enable and
  // no write are issued.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    DelayedReadPort port(fixture.port, 1, std::chrono::milliseconds(30));
    std::ostringstream out;
    CHECK(RunWithConfig(config, LoadArgs(), port, fixture.maintenance, out) ==
          1);
    CHECK(fixture.port.enable_calls == 0);
    CHECK(fixture.port.send_calls == 0);
    CHECK(fixture.port.command_calls == 0);
    CHECK(Contains(out.str(), "load window expired"));
    CHECK(Contains(out.str(), "no enable or torque was written"));
  }

  // A load read that blocks past the deadline after the enable does not turn
  // its fresh sample into a torque submission; zero then disable cleanup still
  // runs in that order, and the run is a failure because no load was accepted.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    std::size_t sends_at_disable = 0;
    fixture.port.on_command = [&fixture, &sends_at_disable](
                                  const ScriptedDriverPort::Command &command) {
      if (command.command == kDisable) {
        sends_at_disable = static_cast<std::size_t>(fixture.port.send_calls);
      }
    };
    DelayedReadPort port(fixture.port, 2, std::chrono::milliseconds(50));
    std::ostringstream out;
    CHECK(RunWithConfig(config, LoadArgs(), port, fixture.adapter, out) == 1);
    CHECK(fixture.port.enable_calls == 1);
    CHECK(fixture.port.send_calls == 1);
    CHECK(fixture.port.sends.size() == 1);
    CHECK(fixture.port.sends.front().output.torque[0] == 0.0);
    CHECK(fixture.port.commands.size() == 1);
    CHECK(fixture.port.commands.front().command == kDisable);
    CHECK(sends_at_disable == 1);
    CHECK(Contains(out.str(), "0 load frame(s) accepted"));
    CHECK(Contains(out.str(), "closing zero frame accepted after 1 attempt"));
    CHECK(Contains(out.str(),
                   "load window ended before a load frame was accepted"));
  }

  // A delayed read is not repaid as a catch-up burst: consecutive nonzero
  // submissions stay at least one rate period apart.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    DelayedReadPort port(fixture.port, 4, std::chrono::milliseconds(50));
    std::ostringstream out;
    CHECK(RunWithConfig(config,
                        {"motor-load-test", "--joint", "bench", "--torque-nm",
                         "-1.5", "--duration-ms", "120", "--rate-hz", "100",
                         "--execute", "--isolated-bench"},
                        port, fixture.maintenance, out) == 0);
    CHECK(port.load_submissions.size() >= 3);
    for (std::size_t index = 1; index < port.load_submissions.size(); ++index) {
      const auto gap =
          port.load_submissions[index] - port.load_submissions[index - 1];
      CHECK(gap >= std::chrono::milliseconds(5));
    }
    CHECK(fixture.maintenance.calls.size() == 1);
    CHECK(fixture.maintenance.calls.front().rfind("disable:", 0) == 0);
    CHECK(Contains(out.str(), "load frame(s) accepted"));
  }

  // A window shorter than one rate period still holds the accepted frame
  // until the deadline instead of submitting cleanup immediately.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    const auto started = std::chrono::steady_clock::now();
    CHECK(RunWithConfig(config,
                        {"motor-load-test", "--joint", "bench", "--torque-nm",
                         "-1.5", "--duration-ms", "10", "--rate-hz", "20",
                         "--execute", "--isolated-bench"},
                        fixture.port, fixture.maintenance, fixture.out) == 0);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    CHECK(elapsed >= std::chrono::milliseconds(5));
    CHECK(fixture.port.sends.size() >= 2);
    CHECK(fixture.port.sends.front().output.torque[0] == -1.5);
    CHECK(fixture.port.sends.back().output.torque[0] == 0.0);
  }

  // An enable that consumes the whole window leaves no accepted load frame:
  // the command still cleans up with zero then disable and exits non-zero.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    DelayedEnablePort port(fixture.port, std::chrono::milliseconds(30));
    std::ostringstream out;
    CHECK(RunWithConfig(config, LoadArgs(), port, fixture.adapter, out) == 1);
    CHECK(fixture.port.enable_calls == 1);
    CHECK(fixture.port.send_calls == 1);
    CHECK(fixture.port.sends.size() == 1);
    CHECK(fixture.port.sends.front().output.torque[0] == 0.0);
    CHECK(fixture.port.commands.size() == 1);
    CHECK(fixture.port.commands.front().command == kDisable);
    CHECK(Contains(out.str(), "0 load frame(s) accepted"));
    CHECK(Contains(out.str(),
                   "load window ended before a load frame was accepted"));
  }

  // A stop that arrives while an accepted synchronous send is in flight is
  // honored before the pacing wait: no second load frame, no long sleep, and
  // the usual zero then disable cleanup.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    StopAfterSendPort port(fixture.port);
    const auto started = std::chrono::steady_clock::now();
    CHECK(RunWithConfig(config,
                        {"motor-load-test", "--joint", "bench", "--torque-nm",
                         "-1.5", "--duration-ms", "1500", "--rate-hz", "1",
                         "--execute", "--isolated-bench"},
                        port, fixture.adapter, fixture.out) == 0);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    CHECK(elapsed < std::chrono::milliseconds(500));
    CHECK(fixture.port.enable_calls == 1);
    CHECK(fixture.port.sends.size() == 2);
    CHECK(fixture.port.sends.front().output.torque[0] == -1.5);
    CHECK(fixture.port.sends.back().output.torque[0] == 0.0);
    CHECK(fixture.port.commands.size() == 1);
    CHECK(fixture.port.commands.front().command == kDisable);
    CHECK(Contains(fixture.out.str(), "stopped by signal after 1 torque"));
  }

  // No enable and no torque are written when the pre-torque sample is stale.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.snapshot.joints[0].rx_stamp_us = NowUs() - 25000;
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.open_calls == 1);
    CHECK(fixture.port.enable_calls == 0);
    CHECK(fixture.port.send_calls == 0);
    CHECK(fixture.port.command_calls == 0);
    CHECK(Contains(fixture.out.str(), "no enable or torque was written"));
  }

  // Driver errors block torque before enable.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture, 0.0, 0.0, 0x80000001u);
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.enable_calls == 0);
    CHECK(fixture.port.send_calls == 0);
  }

  // A disconnected sample is not usable feedback.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture, 0.0, 0.0, 0, false);
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.enable_calls == 0);
    CHECK(fixture.port.send_calls == 0);
  }

  // A future receive stamp is not causal and must never count as success.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.snapshot.joints[0].rx_stamp_us = NowUs() + 1000000;
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.enable_calls == 0);
    CHECK(fixture.port.send_calls == 0);
  }

  // Loss of feedback during output stops the load and still attempts zero and
  // disable.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] {
      if (fixture.port.read_calls >= 3) {
        fixture.port.snapshot.joints[0].valid = false;
        fixture.port.snapshot.joints[0].connected = false;
      }
    };
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.enable_calls == 1);
    CHECK(fixture.port.send_calls == 2);
    CHECK(fixture.port.sends[0].output.torque[0] == -1.5);
    CHECK(fixture.port.sends[1].output.torque[0] == 0.0);
    CHECK(fixture.port.command_calls == 1);
    CHECK(fixture.port.commands.front().command == kDisable);
    CHECK(Contains(fixture.out.str(), "feedback was lost"));
  }

  // A configured limit exceeded during output stops before the next torque
  // frame, then cleans up.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] {
      if (fixture.port.read_calls >= 3) {
        Prime(fixture, 0.0, 11.0);
      }
    };
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.enable_calls == 1);
    CHECK(fixture.port.send_calls == 2);
    CHECK(fixture.port.sends[0].output.torque[0] == -1.5);
    CHECK(fixture.port.sends[1].output.torque[0] == 0.0);
    CHECK(fixture.port.command_calls == 1);
    CHECK(Contains(fixture.out.str(), "velocity limit exceeded"));
  }

  // A refused torque send stops the loop; the closing zero is also refused and
  // both the uncertainty and the cleanup failure are reported.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    fixture.port.next_result = WriteResult{false, 0x80000003u};
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.send_calls == 4);
    CHECK(fixture.port.command_calls == 1);
    CHECK(Contains(fixture.out.str(), "send refused"));
    CHECK(Contains(fixture.out.str(), "closing zero frame refused"));
    CHECK(Contains(fixture.out.str(), "physical state is unconfirmed"));
    CHECK(Contains(fixture.out.str(), "remove power"));
  }

  // A refused closing zero frame is retried; one accepted retry keeps the run
  // clean and the disable still follows it.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    fixture.port.zero_refusals_remaining = 1;
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 0);
    CHECK(fixture.port.send_calls >= 3);
    CHECK(fixture.port.sends.back().result.accepted);
    CHECK(fixture.port.sends.back().output.torque[0] == 0.0);
    CHECK(fixture.port.command_calls == 1);
    CHECK(Contains(fixture.out.str(),
                   "closing zero frame accepted after 2 attempt"));
  }

  // A refused cleanup disable is visible and makes the run fail.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    fixture.port.next_command_result = WriteResult{false, 0x80000004u};
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.send_calls >= 2);
    CHECK(fixture.port.command_calls == 1);
    CHECK(Contains(fixture.out.str(), "disable refused"));
    CHECK(Contains(fixture.out.str(), "may still be enabled"));
  }

  // A refused enable stops before any torque or disable traffic.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.next_enable_result = WriteResult{false, 0x80000003u};
    CHECK(CallWithConfig(fixture, config, LoadArgs()) == 1);
    CHECK(fixture.port.send_calls == 0);
    CHECK(fixture.port.command_calls == 0);
    CHECK(Contains(fixture.out.str(), "enable refused"));
  }

  // Zero reset is a dry run by default and refuses a missing verification
  // contract before a device opens.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    CHECK(CallWithConfig(fixture, config, ZeroArgs(false)) == 0);
    CHECK(fixture.port.open_calls == 0);
    CHECK(fixture.port.commands.empty());
    Fixture missing;
    CHECK(CallWithConfig(missing, config,
                         {"motor-zero-reset", "--joint", "bench", "--execute",
                          "--isolated-bench"}) == 2);
    CHECK(missing.port.open_calls == 0);
  }

  // A broadcast without an explicit controlled set is refused.
  {
    Fixture fixture;
    CHECK(Call(fixture, {"motor-zero-reset", "--execute", "--isolated-bench",
                         "--verify-position-tolerance-rad", "0.01",
                         "--verify-velocity-tolerance-rad-s", "0.1",
                         "--verify-timeout-ms", "10"}) == 2);
    CHECK(fixture.port.commands.empty());
  }

  // Success requires a stationary pre-reset sample, disable, a new stationary
  // sample arriving on a read after the disable returned, then a reset and a
  // sample newer than the reset boundary.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    PostCommandSamples samples(fixture);
    samples.Disable([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
    });
    samples.Reset([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
    });
    CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 0);
    CHECK(fixture.port.command_calls == 2);
    CHECK(fixture.port.commands[0].command == kDisable);
    CHECK(fixture.port.commands[1].command == kReset);
    CHECK(fixture.port.commands[0].bus_name == "bench_can");
    CHECK(fixture.port.commands[0].motor_id == 1);
    CHECK(Contains(fixture.out.str(), "fresh readback passed"));
    CHECK(Contains(fixture.out.str(), "not a reboot verification"));
  }

  // A delayed first heartbeat is not a calibration failure: the preflight
  // waits within the explicit verification deadline.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    fixture.port.snapshot.count = 1;
    fixture.port.before_read = [&fixture] {
      if (fixture.port.read_calls >= 5) {
        ++fixture.port.snapshot.snapshot_seq;
        Prime(fixture);
      }
    };
    CHECK(CallWithConfig(fixture, config,
                         {"motor-zero-reset", "--joint", "bench",
                          "--verify-position-tolerance-rad", "0.01",
                          "--verify-velocity-tolerance-rad-s", "0.1",
                          "--verify-timeout-ms", "200", "--execute",
                          "--isolated-bench"}) == 0);
    CHECK(fixture.port.read_calls > 5);
    CHECK(fixture.port.commands.size() == 2);
    CHECK(Contains(fixture.out.str(), "fresh readback passed"));
  }

  // Permanent silence is bounded by the verification deadline and writes
  // nothing.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    fixture.port.snapshot.count = 1;
    CHECK(CallWithConfig(fixture, config,
                         {"motor-zero-reset", "--joint", "bench",
                          "--verify-position-tolerance-rad", "0.01",
                          "--verify-velocity-tolerance-rad-s", "0.1",
                          "--verify-timeout-ms", "25", "--execute",
                          "--isolated-bench"}) == 1);
    CHECK(fixture.port.commands.empty());
    CHECK(Contains(fixture.out.str(), "nothing was written"));
  }

  // A refused disable writes no zero reset and leaves the calibration alone.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.maintenance.disable_result = WriteResult{false, 0x80000001u};
    CHECK(RunWithConfig(config, ZeroArgs(), fixture.port, fixture.maintenance,
                        fixture.out) == 1);
    CHECK(fixture.maintenance.calls.size() == 1);
    CHECK(Contains(fixture.out.str(), "disable refused"));
    CHECK(Contains(fixture.out.str(), "no zero write was attempted"));
  }

  // A refused reset writes nothing and does not claim a changed calibration.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    bool disable_done = false;
    fixture.maintenance.on_disable = [&disable_done] { disable_done = true; };
    fixture.port.before_read = [&fixture, &disable_done] {
      if (disable_done) {
        ++fixture.port.snapshot.snapshot_seq;
        SetSample(fixture, FreshStamp(), 0.0, 0.0);
      }
    };
    fixture.maintenance.reset_result = WriteResult{false, 0x80000002u};
    CHECK(RunWithConfig(config, ZeroArgs(), fixture.port, fixture.maintenance,
                        fixture.out) == 1);
    CHECK(fixture.maintenance.calls.size() == 2);
    CHECK(fixture.maintenance.calls[0].rfind("disable:", 0) == 0);
    CHECK(fixture.maintenance.calls[1].rfind("reset:", 0) == 0);
    CHECK(Contains(fixture.out.str(), "reset refused"));
    CHECK(Contains(fixture.out.str(), "calibration is unchanged"));
  }

  // Stale, faulty, disconnected and future pre-reset samples write nothing.
  {
    const std::uint64_t stale = NowUs() - 25000;
    for (int variant = 0; variant < 5; ++variant) {
      const auto config = IsolatedConfig();
      Fixture fixture;
      Prime(fixture);
      auto &joint = fixture.port.snapshot.joints[0];
      if (variant == 0) {
        joint.rx_stamp_us = stale;
      } else if (variant == 1) {
        joint.error_code = 0x80000001u;
      } else if (variant == 2) {
        joint.connected = false;
      } else if (variant == 3) {
        joint.rx_stamp_us = NowUs() + 1000000;
      } else {
        joint.valid = false;
      }
      CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
      CHECK(fixture.port.commands.empty());
      CHECK(Contains(fixture.out.str(), "nothing was written"));
    }
  }

  // Moving pre-reset feedback is not calibration evidence.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture, 0.0, 1.0);
    fixture.port.before_read = [&fixture] { Prime(fixture, 0.0, 1.0); };
    CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
    CHECK(fixture.port.commands.empty());
    CHECK(Contains(fixture.out.str(), "stationary feedback before reset"));
    CHECK(Contains(fixture.out.str(), "nothing was written"));
  }

  // A sample that arrived while the disable was being written is not a new
  // post-disable sample: no zero write follows.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
    CHECK(fixture.port.commands.size() == 1);
    CHECK(fixture.port.commands.front().command == kDisable);
    CHECK(Contains(fixture.out.str(), "no zero write was sent"));
    CHECK(Contains(fixture.out.str(), "calibration is unchanged"));
  }

  // Moving feedback after the accepted disable also blocks the zero write.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    PostCommandSamples samples(fixture);
    samples.Disable([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 1.0);
    });
    CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
    CHECK(fixture.port.commands.size() == 1);
    CHECK(Contains(fixture.out.str(), "no zero write was sent"));
    CHECK(Contains(fixture.out.str(), "stationary feedback after disable"));
  }

  // Post-write verification rejects a future timestamp as new evidence.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    PostCommandSamples samples(fixture);
    samples.Disable([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
    });
    samples.Reset([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, NowUs() + 1000000, 0.0, 0.0);
    });
    CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
    CHECK(fixture.port.commands.size() == 2);
    CHECK(Contains(fixture.out.str(), "fresh readback failed"));
    CHECK(Contains(fixture.out.str(), "calibration may have changed"));
    CHECK(Contains(fixture.out.str(), "causal"));
  }

  // Post-write verification requires a sample newer than the write: a fresh
  // but not-newer sample is rejected.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    PostCommandSamples samples(fixture);
    samples.Disable([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
    });
    samples.Reset([&fixture] {
      // A fresh sample but no new snapshot sequence: not newer than the write.
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
    });
    CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
    CHECK(fixture.port.commands.size() == 2);
    CHECK(Contains(fixture.out.str(), "fresh readback failed"));
    CHECK(Contains(fixture.out.str(), "newer than the zero write"));
    CHECK(Contains(fixture.out.str(), "calibration may have changed"));
  }

  // Post-write stale, faulty and moving samples all fail verification without
  // claiming a new zero.
  {
    for (int variant = 0; variant < 3; ++variant) {
      const auto config = IsolatedConfig();
      Fixture fixture;
      Prime(fixture);
      PostCommandSamples samples(fixture);
      samples.Disable([&fixture] {
        ++fixture.port.snapshot.snapshot_seq;
        SetSample(fixture, FreshStamp(), 0.0, 0.0);
      });
      samples.Reset([&fixture, variant] {
        ++fixture.port.snapshot.snapshot_seq;
        if (variant == 0) {
          SetSample(fixture, NowUs() - 25000, 0.0, 0.0);
        } else if (variant == 1) {
          SetSample(fixture, FreshStamp(), 0.0, 0.0, 0x80000002u);
        } else {
          SetSample(fixture, FreshStamp(), 0.0, 1.0);
        }
      });
      CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
      CHECK(fixture.port.commands.size() == 2);
      CHECK(Contains(fixture.out.str(), "fresh readback failed"));
      CHECK(Contains(fixture.out.str(), "calibration may have changed"));
      CHECK(!Contains(fixture.out.str(), "fresh readback passed"));
    }
  }

  // A cancellation after the reset was accepted is reported as uncertain, not
  // as a verified zero.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    int reads_after_reset = 0;
    PostCommandSamples samples(fixture);
    samples.Disable([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
    });
    samples.Reset([&fixture, &reads_after_reset] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
      // The boundary read succeeds; the first verification read is cancelled.
      if (++reads_after_reset >= 2) {
        std::raise(SIGTERM);
      }
    });
    CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
    CHECK(fixture.port.commands.size() == 2);
    CHECK(Contains(fixture.out.str(), "fresh readback failed"));
    CHECK(Contains(fixture.out.str(), "cancelled before verification"));
    CHECK(Contains(fixture.out.str(), "calibration may have changed"));
  }

  // A zero cleanup send that throws does not skip the disable, and both the
  // unconfirmed physical state and the successful disable are reported.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    fixture.port.before_read = [&fixture] { Prime(fixture); };
    ThrowingZeroPort port(fixture.port);
    CHECK(RunWithConfig(config, LoadArgs(), port, fixture.maintenance,
                        fixture.out) == 1);
    CHECK(fixture.port.send_calls >= 1);
    for (const auto &send : fixture.port.sends) {
      CHECK(send.output.torque[0] == -1.5);
    }
    CHECK(fixture.maintenance.calls.size() == 1);
    CHECK(fixture.maintenance.calls.front() == "disable:bench_can:1");
    CHECK(Contains(fixture.out.str(), "closing zero frame threw"));
    CHECK(Contains(fixture.out.str(), "physical state is unconfirmed"));
    CHECK(Contains(fixture.out.str(), "disable accepted"));
  }

  // A reset submission that throws is reported as attempted but unconfirmed,
  // not as an unchanged calibration; the cleanup disable is still attempted.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    PostCommandSamples samples(fixture);
    samples.Disable([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
    });
    ThrowingResetMaintenance maintenance(fixture.adapter);
    CHECK(RunWithConfig(config, ZeroArgs(), fixture.port, maintenance,
                        fixture.out) == 1);
    CHECK(fixture.port.commands.size() == 2);
    CHECK(fixture.port.commands[0].command == kDisable);
    CHECK(fixture.port.commands[1].command == kDisable);
    CHECK(Contains(fixture.out.str(),
                   "submission was attempted but not "
                   "confirmed"));
    CHECK(Contains(fixture.out.str(), "calibration may have changed"));
    CHECK(!Contains(fixture.out.str(), "calibration is unchanged"));
    CHECK(Contains(fixture.out.str(), "scripted reset submission failure"));
  }

  // The production wrapper forwards the explicit per-motor enable and holds
  // the lease until the port closes.
  {
    const auto config = IsolatedConfig();
    ScriptedDriverPort inner;
    inner.snapshot.count = 1;
    inner.snapshot.joints[0].valid = true;
    inner.snapshot.joints[0].connected = true;
    inner.snapshot.joints[0].rx_stamp_us = NowUs();
    inner.before_read = [&inner] {
      inner.snapshot.joints[0].rx_stamp_us = NowUs();
    };
    LeasedDriverPort leased(inner);
    DriverPortMaintenancePort adapter(leased);
    std::ostringstream out;
    const int code = RunWithConfig(config, LoadArgs(), leased, adapter, out);
    CHECK(code == 0);
    CHECK(inner.enable_calls == 1);
    CHECK(inner.enabled.size() == 1);
    CHECK(inner.enabled[0] == "bench_can:1");
    CHECK(inner.send_calls >= 2);
    CHECK(inner.command_calls == 1);
    CHECK(inner.close_calls == 1);
    irmv::hardware::DeviceLease lease =
        irmv::hardware::DeviceLease::Acquire(*MultiAxisConfig().hardware);
    CHECK(lease.held());
  }

  // A refusal is forwarded too, and no torque frame is submitted.
  {
    const auto config = IsolatedConfig();
    ScriptedDriverPort inner;
    inner.snapshot.count = 1;
    inner.snapshot.joints[0].valid = true;
    inner.snapshot.joints[0].connected = true;
    inner.snapshot.joints[0].rx_stamp_us = NowUs();
    inner.next_enable_result = WriteResult{false, 0x80000004u};
    LeasedDriverPort leased(inner);
    DriverPortMaintenancePort adapter(leased);
    std::ostringstream out;
    const int code = RunWithConfig(config, LoadArgs(), leased, adapter, out);
    CHECK(code == 1);
    CHECK(inner.enable_calls == 1);
    CHECK(inner.send_calls == 0);
    CHECK(Contains(out.str(), "enable refused"));
  }

  // Read-only use through the same wrapper sends nothing.
  {
    const auto config = IsolatedConfig();
    ScriptedDriverPort inner;
    inner.snapshot.count = 1;
    inner.snapshot.joints[0].valid = true;
    inner.snapshot.joints[0].connected = true;
    inner.snapshot.joints[0].rx_stamp_us = NowUs();
    LeasedDriverPort leased(inner);
    DriverPortMaintenancePort adapter(leased);
    std::ostringstream out;
    CHECK(RunWithConfig(
              config,
              {"heartbeat-decode", "--duration-ms", "1", "--rate-hz", "100"},
              leased, adapter, out) == 0);
    CHECK(inner.enable_calls == 0);
    CHECK(inner.send_calls == 0);
    CHECK(inner.command_calls == 0);
  }

  // An exception while reading is cleaned up while the lease is still held:
  // the dispatch layer closes the port and only then releases the lock.
  {
    const auto config = IsolatedConfig();
    ScriptedDriverPort inner;
    inner.before_read = [] {
      throw std::runtime_error("scripted read failure");
    };
    LeasedDriverPort leased(inner);
    DriverPortMaintenancePort adapter(leased);
    std::ostringstream out;
    CHECK(RunWithConfig(config, LoadArgs(), leased, adapter, out) == 1);
    CHECK(inner.close_calls >= 1);
    CHECK(Contains(out.str(), "scripted read failure"));
    irmv::hardware::DeviceLease lease =
        irmv::hardware::DeviceLease::Acquire(*MultiAxisConfig().hardware);
    CHECK(lease.held());
  }

  // A failed open releases the lease only after closing the inner port.
  {
    const auto config = IsolatedConfig();
    ScriptedDriverPort inner;
    inner.open_error = true;
    LeasedDriverPort leased(inner);
    DriverPortMaintenancePort adapter(leased);
    std::ostringstream out;
    CHECK(RunWithConfig(config, LoadArgs(), leased, adapter, out) == 1);
    CHECK(inner.close_calls >= 1);
    CHECK(Contains(out.str(), "scripted open failure"));
    irmv::hardware::DeviceLease lease =
        irmv::hardware::DeviceLease::Acquire(*MultiAxisConfig().hardware);
    CHECK(lease.held());
  }

  // An exception after enable still attempts zero and disable before the port
  // is closed.
  {
    const auto config = IsolatedConfig();
    ScriptedDriverPort inner;
    inner.snapshot.count = 1;
    inner.snapshot.joints[0].valid = true;
    inner.snapshot.joints[0].connected = true;
    inner.snapshot.joints[0].rx_stamp_us = NowUs();
    inner.before_read = [&inner] {
      if (inner.read_calls >= 2) {
        throw std::runtime_error("scripted mid-load failure");
      }
      inner.snapshot.joints[0].rx_stamp_us = NowUs();
    };
    LeasedDriverPort leased(inner);
    DriverPortMaintenancePort adapter(leased);
    std::ostringstream out;
    CHECK(RunWithConfig(config, LoadArgs(), leased, adapter, out) == 1);
    CHECK(inner.send_calls == 1);
    CHECK(inner.sends.front().output.torque[0] == 0.0);
    CHECK(inner.command_calls == 1);
    CHECK(inner.commands.front().command == kDisable);
    CHECK(inner.close_calls == 1);
    irmv::hardware::DeviceLease lease =
        irmv::hardware::DeviceLease::Acquire(*MultiAxisConfig().hardware);
    CHECK(lease.held());
  }

  // An exception after the reset was accepted still attempts a best-effort
  // disable under the held lease and reports the calibration uncertainty.
  {
    const auto config = IsolatedConfig();
    Fixture fixture;
    Prime(fixture);
    PostCommandSamples samples(fixture);
    samples.Disable([&fixture] {
      ++fixture.port.snapshot.snapshot_seq;
      SetSample(fixture, FreshStamp(), 0.0, 0.0);
    });
    samples.Reset(
        [] { throw std::runtime_error("scripted verification failure"); });
    CHECK(CallWithConfig(fixture, config, ZeroArgs()) == 1);
    CHECK(fixture.port.commands.size() == 3);
    CHECK(fixture.port.commands[0].command == kDisable);
    CHECK(fixture.port.commands[1].command == kReset);
    CHECK(fixture.port.commands[2].command == kDisable);
    CHECK(Contains(fixture.out.str(), "exception while writing"));
    CHECK(Contains(fixture.out.str(),
                   "zero write was accepted before the "
                   "exception"));
    CHECK(Contains(fixture.out.str(), "calibration may have changed"));
    CHECK(Contains(fixture.out.str(), "scripted verification failure"));
  }

  return 0;
}
