#include "irmv/hardware/real_backend.hpp"

#include <sys/stat.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#ifdef IRMV_HAS_REAL_BACKEND
#include "hardware/runtime_io.h"
#endif
#include "irmv/hardware/device_lease.hpp"
#include "irmv/hardware/joint_conversion.hpp"
#include "support/check.hpp"
#include "support/scripted_driver_port.hpp"

namespace {

using irmv::configuration::BusConfig;
using irmv::configuration::HardwareConfig;
using irmv::configuration::HardwareJointConfig;
using irmv::configuration::RuntimeConfig;
using irmv::hardware::DeviceLease;
using irmv::hardware::RealBackend;
using irmv::hardware::ScriptedDriverPort;
using irmv::hardware::TorqueOutput;
using irmv::hardware::WriteResult;

class TemporaryLockDirectory {
 public:
  TemporaryLockDirectory() {
    static unsigned int next_id = 0;
    path_ = std::filesystem::temp_directory_path() /
            ("irmv-real-backend-test-" + std::to_string(next_id++));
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

RuntimeConfig TwoJointConfig() {
  RuntimeConfig config;
  config.deployment = "real";
  config.backend = "real";
  config.joint_names = {"test_left", "test_right"};
  HardwareConfig hardware;
  BusConfig bus;
  bus.name = "can0";
  bus.device_type = 41;
  bus.device_index = 0;
  bus.channel = 0;
  bus.arbitration_bps = 1000000;
  bus.data_bps = 5000000;
  hardware.buses.push_back(bus);
  for (const auto &[name, motor_id] :
       {std::pair<const char *, std::uint32_t>{"test_left", 1},
        std::pair<const char *, std::uint32_t>{"test_right", 7}}) {
    HardwareJointConfig joint;
    joint.name = name;
    joint.bus = "can0";
    joint.motor_id = motor_id;
    joint.direction = 1;
    joint.reduction_ratio = 1.0;
    joint.encoder_offset = 0.0;
    joint.torque_constant = 1.0;
    hardware.joints.push_back(joint);
  }
  config.hardware = hardware;
  return config;
}

// The same mechanism shape as parallel_ankle_test: a neutral pose with a known
// non-diagonal Jacobian, so a transposed mapping is visible.
irmv::kinematics::TwoRodAnkleGeometry TestGeometry() {
  irmv::kinematics::TwoRodAnkleGeometry geometry;
  geometry.rods = {{{{0.03, -0.02, 0.15},
                     {0.01, 0, 0},
                     {0, 0, 0.01},
                     {0.04, -0.02, 0},
                     0.15,
                     1},
                    {{0.03, 0.02, 0.15},
                     {0.01, 0, 0},
                     {0, 0, 0.01},
                     {0.04, 0.02, 0},
                     0.15,
                     1}}};
  geometry.minimum = {-0.4, -0.3};
  geometry.maximum = {0.4, 0.3};
  return geometry;
}

irmv::configuration::ParallelBindingConfig TestPair(bool logical) {
  irmv::configuration::ParallelBindingConfig pair;
  pair.name = "ankle";
  pair.actuator_names = {"test_left", "test_right"};
  pair.logical_joint_names = {"test_left", "test_right"};
  pair.active_slots = {0, 1};
  pair.control_space =
      logical ? irmv::configuration::ParallelControlSpace::LogicalJoint
              : irmv::configuration::ParallelControlSpace::DirectMotor;
  pair.geometry = TestGeometry();
  pair.seed = {0.0, 0.0};
  pair.actuator_min = {-0.6, -0.6};
  pair.actuator_max = {0.6, 0.6};
  pair.actuator_velocity_limit = {10.0, 10.0};
  pair.actuator_torque_limit = {5.0, 5.0};
  pair.max_feedback_skew_us = 100;
  return pair;
}

RuntimeConfig PairConfig(bool logical) {
  RuntimeConfig config = TwoJointConfig();
  config.timeouts.feedback_us = 20'000;
  config.parallel_bindings.push_back(TestPair(logical));
  return config;
}

RuntimeConfig ThreeJointPairConfig(bool logical) {
  RuntimeConfig config = PairConfig(logical);
  config.joint_names.push_back("test_extra");
  HardwareJointConfig joint;
  joint.name = "test_extra";
  joint.bus = "can0";
  joint.motor_id = 9;
  joint.direction = 1;
  joint.reduction_ratio = 1.0;
  joint.encoder_offset = 0.0;
  joint.torque_constant = 1.0;
  config.hardware->joints.push_back(joint);
  return config;
}

void SetObserved(irmv::protocol::FeedbackSnapshot *snapshot, std::size_t index,
                 double q, double dq, double tau,
                 irmv::protocol::TimeUs rx_stamp_us, double freq_hz = 1000.0) {
  irmv::protocol::JointFeedback &joint = snapshot->joints[index];
  joint.valid = true;
  joint.connected = true;
  joint.q = q;
  joint.dq = dq;
  joint.tau_est = tau;
  joint.rx_stamp_us = rx_stamp_us;
  joint.freq_hz = freq_hz;
  joint.error_code = 0;
}

// Expected conversions, written independently of the backend internals.
irmv::kinematics::AxisPair ExpectedDqPr(
    const irmv::kinematics::Jacobian &j,
    const irmv::kinematics::AxisPair &dq_ab) {
  const double det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
  return {(j[1][1] * dq_ab[0] - j[0][1] * dq_ab[1]) / det,
          (j[0][0] * dq_ab[1] - j[1][0] * dq_ab[0]) / det};
}

irmv::kinematics::AxisPair ExpectedTauPr(
    const irmv::kinematics::Jacobian &j,
    const irmv::kinematics::AxisPair &tau_ab) {
  return {j[0][0] * tau_ab[0] + j[1][0] * tau_ab[1],
          j[0][1] * tau_ab[0] + j[1][1] * tau_ab[1]};
}

irmv::kinematics::AxisPair ExpectedTauAb(
    const irmv::kinematics::Jacobian &j,
    const irmv::kinematics::AxisPair &tau_pr) {
  const double det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
  return {(j[1][1] * tau_pr[0] - j[1][0] * tau_pr[1]) / det,
          (j[0][0] * tau_pr[1] - j[0][1] * tau_pr[0]) / det};
}

bool InitializeThrows(RealBackend &backend, std::string_view expected) {
  try {
    backend.Initialize();
    backend.Arm();
  } catch (const std::exception &error) {
    return std::string_view(error.what()).find(expected) !=
           std::string_view::npos;
  }
  return false;
}

bool InitializeFails(RealBackend &backend, std::string *message) {
  try {
    backend.Initialize();
    backend.Arm();
  } catch (const std::exception &error) {
    *message = error.what();
    return true;
  }
  return false;
}

// Records lifecycle calls in one ordered stream and scripts a failure at a
// chosen submission. It is local to this test: the shared ScriptedDriverPort
// cannot script a later enable or the second zero frame.
class ArmingScriptPort final : public irmv::hardware::DriverPort {
 public:
  struct Event {
    std::string name;
    std::uint8_t command{0};
  };

  void Open(const irmv::configuration::HardwareConfig &hardware) override {
    opened_hardware = hardware;
    events.push_back(Event{"open", 0});
  }

  irmv::protocol::FeedbackSnapshot ReadLatest() override { return {}; }

  WriteResult SendTorque(const TorqueOutput &output) override {
    ++send_calls;
    events.push_back(Event{"torque", 0});
    sends.push_back(output);
    if (refuse_torque_call != 0 && send_calls == refuse_torque_call) {
      return WriteResult{false, 0x80000002u};
    }
    return WriteResult{true, 0};
  }

  WriteResult EnableMotor(const std::string &bus_name,
                          std::uint32_t motor_id) override {
    ++enable_calls;
    events.push_back(
        Event{"enable:" + bus_name + ":" + std::to_string(motor_id), 0});
    if (fail_enable_call != 0 && enable_calls == fail_enable_call) {
      return WriteResult{false, 0x80000003u};
    }
    if (throw_enable_call != 0 && enable_calls == throw_enable_call) {
      throw std::runtime_error("scripted enable exception");
    }
    return WriteResult{true, 0};
  }

  WriteResult SendMotorCommand(const std::string &bus_name,
                               std::uint32_t motor_id,
                               std::uint8_t command) override {
    ++command_calls;
    events.push_back(Event{"command:" + bus_name + ":" +
                               std::to_string(motor_id) + ":" +
                               std::to_string(command),
                           command});
    if (refuse_disable_motor == motor_id) {
      return WriteResult{false, 0x80000004u};
    }
    if (throw_disable_motor == motor_id) {
      throw std::runtime_error("scripted disable exception");
    }
    return WriteResult{true, 0};
  }

  void Close() noexcept override { events.push_back(Event{"close", 0}); }

  std::vector<Event> events;
  std::vector<TorqueOutput> sends;
  irmv::configuration::HardwareConfig opened_hardware;
  int send_calls{0};
  int enable_calls{0};
  int command_calls{0};
  int refuse_torque_call{0};
  int fail_enable_call{0};
  int throw_enable_call{0};
  std::uint32_t refuse_disable_motor{0};
  std::uint32_t throw_disable_motor{0};
};

std::vector<std::string> EventNames(const ArmingScriptPort &port) {
  std::vector<std::string> names;
  names.reserve(port.events.size());
  for (const ArmingScriptPort::Event &event : port.events) {
    names.push_back(event.name);
  }
  return names;
}

bool Contains(const std::string &text, std::string_view needle) {
  return text.find(needle) != std::string::npos;
}

}  // namespace

int main() {
  // RuntimeIo uses a 20 V/V reference for both directions. At 40 V/V
  // a given physical current takes twice the counts on the same shunt.
  {
    const irmv::hardware::DriverCurrentScale original{20.0};
    const irmv::hardware::DriverCurrentScale high{40.0};
    CHECK(original.DriverTorqueConstant(2.2) == 2.2);
    CHECK(original.PhysicalAmps(-10.0) == -10.0);
    CHECK(high.DriverTorqueConstant(0.45) == 0.225);
    CHECK(high.PhysicalAmps(-10.0) == -5.0);
    for (const double torque : {-4.5, 0.0, 4.5}) {
      const double driver_amps = torque / high.DriverTorqueConstant(0.45);
      CHECK(high.PhysicalAmps(driver_amps) * 0.45 == torque);
    }
  }

#ifdef IRMV_HAS_REAL_BACKEND
  // Pin the actual codec assumption. A future change upstream must not
  // silently apply this compensation a second time.
  {
    using irmv_control::runtime_io::DecodeCurrent;
    using irmv_control::runtime_io::EncodeTorque;
    const irmv::hardware::DriverCurrentScale low{20.0}, high{40.0};
    const double low_kt = low.DriverTorqueConstant(2.2);
    const double high_kt = high.DriverTorqueConstant(0.45);
    // 10 A with a 3.3 V reference, 2 mOhm shunt and 16-bit counts.
    CHECK(EncodeTorque(22.0, low_kt) == 7943);
    CHECK(EncodeTorque(4.902, low.DriverTorqueConstant(0.4902)) == 7943);
    CHECK(EncodeTorque(-4.5, high_kt) == -15887);
    CHECK(EncodeTorque(0.0, high_kt) == 0);
    CHECK(EncodeTorque(10.0, high_kt) == 32767);
    CHECK(EncodeTorque(-10.0, high_kt) == -32768);
    CHECK(std::abs(low.PhysicalAmps(DecodeCurrent(7943)) - 10.0) < 0.002);
    CHECK(std::abs(high.PhysicalAmps(DecodeCurrent(-15887)) + 10.0) < 0.001);
  }
#endif

  // The conversion is applied once, with the expected signs and ratios.
  {
    const irmv::hardware::JointConversion conversion{-1, 10.0, 0.25, 0.13};
    CHECK(std::abs(conversion.ToJointPosition(0.0) - 0.025) < 1e-12);
    CHECK(std::abs(conversion.ToJointVelocity(-20.0) - 2.0) < 1e-12);
    CHECK(std::abs(conversion.ToJointTorque(1.0) + 1.3) < 1e-12);
    CHECK(std::abs(conversion.ToMotorTorque(2.0) + 0.2) < 1e-12);
  }

  // An untouched upstream sample stays untouched after conversion, even with a
  // non-zero encoder offset: converting its zeros would fabricate a position
  // the safety layer would read as an observation and fault on at startup.
  {
    const irmv::hardware::JointConversion conversion{-1, 10.0, 0.25, 0.13};
    const irmv::hardware::RotorJointSample untouched;
    const irmv::protocol::JointFeedback absent =
        irmv::hardware::ToProtocolFeedback(conversion, untouched);
    CHECK(!absent.valid);
    CHECK(!absent.connected);
    CHECK(absent.q == 0.0);
    CHECK(absent.dq == 0.0);
    CHECK(absent.tau_est == 0.0);
    CHECK(absent.rx_stamp_us == 0);
    CHECK(absent.freq_hz == 0.0);
    CHECK(absent.error_code == 0);

    // Evidence of an observation - here a receive stamp with otherwise zero
    // data - is never suppressed: it is converted and then judged, including
    // the offset the conversion applies.
    irmv::hardware::RotorJointSample observed = untouched;
    observed.rx_stamp_us = 12345;
    const irmv::protocol::JointFeedback evidence =
        irmv::hardware::ToProtocolFeedback(conversion, observed);
    CHECK(evidence.rx_stamp_us == 12345);
    CHECK(std::abs(evidence.q - 0.025) < 1e-12);

    // A malformed value is evidence too, not an absent sample.
    irmv::hardware::RotorJointSample malformed = untouched;
    malformed.position_rad = std::numeric_limits<double>::quiet_NaN();
    CHECK(!irmv::hardware::IsUntouchedRotorSample(malformed));
    CHECK(!std::isfinite(
        irmv::hardware::ToProtocolFeedback(conversion, malformed).q));
  }
  const TemporaryLockDirectory locks;
  const RuntimeConfig config = TwoJointConfig();

  // Nothing observed yet: the documented empty shape, and a write that does not
  // reach the port.
  {
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(config, std::move(port));
    const auto before = backend.Read(1000);
    CHECK(before.count == 2);
    CHECK(!before.joints[0].valid);
    CHECK(before.stamp_us == 0);
    const TorqueOutput output{2, {1.0, 2.0}};
    const WriteResult result = backend.Write(1000, output);
    CHECK(!result.accepted);
    CHECK(script->send_calls == 0);
  }

  // Opening and closing without activation must never submit any commands.
  {
    auto port = std::make_unique<ArmingScriptPort>();
    auto *script = port.get();
    RealBackend backend(config, std::move(port));
    backend.Initialize();
    CHECK(backend.ReceiveOnly());
    CHECK(!backend.Write(1000, TorqueOutput{2, {}}).accepted);
    CHECK(!backend.BeginBench(1000).latched);
    backend.Close();
    CHECK(EventNames(*script) == std::vector<std::string>({"open", "close"}));
  }

  // Startup opens the port once; read does not rewrite a received stamp.
  {
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->snapshot.count = 2;
    script->snapshot.stamp_us = 1234;
    script->snapshot.joints[0].valid = true;
    script->snapshot.joints[0].connected = true;
    script->snapshot.joints[0].q = 0.5;
    script->snapshot.joints[0].rx_stamp_us = 1200;
    script->snapshot.joints[0].error_code = 0x80010000u;
    script->snapshot.joints[1].valid = true;
    script->snapshot.joints[1].rx_stamp_us = 1210;
    script->snapshot.imu.valid = true;
    script->snapshot.imu.rx_stamp_us = 1220;
    script->snapshot.imu.orientation_rpy[2] = 0.25;

    RealBackend backend(config, std::move(port));
    backend.Initialize();
    backend.Arm();
    CHECK(script->open_calls == 1);
    CHECK(script->opened_hardware.buses.size() == 1);
    CHECK(script->enable_calls == 2);
    CHECK(script->enabled[0] == "can0:1");
    CHECK(script->enabled[1] == "can0:7");
    // Arming submits zero before the enables and zero again after them.
    CHECK(script->sends.size() == 2);
    for (const auto &send : script->sends) {
      CHECK(send.output.count == 2);
      CHECK(send.output.torque[0] == 0.0);
      CHECK(send.output.torque[1] == 0.0);
    }
    for (const irmv::protocol::TimeUs now : {1u, 50u, 5000u}) {
      const auto snapshot = backend.Read(now);
      CHECK(snapshot.joints[0].rx_stamp_us == 1200);
      CHECK(snapshot.joints[1].rx_stamp_us == 1210);
      CHECK(snapshot.imu.rx_stamp_us == 1220);
      CHECK(snapshot.joints[0].error_code == 0x80010000u);
      CHECK(snapshot.joints[0].q == 0.5);
      CHECK(snapshot.imu.orientation_rpy[2] == 0.25);
    }
    CHECK(script->read_calls == 3);
    backend.Close();
    CHECK(script->close_calls == 1);
    backend.Close();
    CHECK(script->close_calls == 1);
  }

  // Canonical order and refusal: a short or non-finite request never reaches
  // the port, so no partial non-zero command can be submitted.
  {
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;

    TorqueOutput output{2, {1.5, -0.5}};
    script->next_result = WriteResult{true, 0};
    CHECK(backend.Write(10, output).accepted);
    CHECK(script->sends.size() == 1);
    CHECK(script->sends[0].output.count == 2);
    CHECK(script->sends[0].output.torque[0] == 1.5);
    CHECK(script->sends[0].output.torque[1] == -0.5);

    const int sends = script->send_calls;
    CHECK(!backend.Write(20, TorqueOutput{1, {1.0}}).accepted);
    TorqueOutput not_finite{2, {1.0, std::numeric_limits<double>::quiet_NaN()}};
    CHECK(!backend.Write(20, not_finite).accepted);
    CHECK(script->send_calls == sends);

    script->next_result = WriteResult{false, 0x80000001u};
    const WriteResult refused = backend.Write(30, output);
    CHECK(!refused.accepted);
    CHECK(refused.error_code == 0x80000001u);
    backend.Close();
  }

  // Tracking ramps from the last accepted physical frame, even across
  // producer switches. Safety outputs bypass the ramp and update its origin.
  {
    auto limited = TwoJointConfig();
    limited.control_period_us = 2000;
    limited.hardware->joints[0].torque_slew_rate_nm_s = 200;
    limited.hardware->joints[1].torque_slew_rate_nm_s = 100;
    auto port = std::make_unique<ScriptedDriverPort>();
    auto *script = port.get();
    RealBackend backend(limited, std::move(port));
    backend.Initialize();
    backend.Arm();
    const auto matches = [&](double left, double right) {
      const auto &sent = script->sends.back().output.torque;
      return std::abs(sent[0] - left) < 1e-10 &&
             std::abs(sent[1] - right) < 1e-10;
    };
    const TorqueOutput target{2, {20, -10}, true};
    for (int tick = 1; tick <= 50; ++tick) {
      CHECK(backend.Write(tick * 2000, target).accepted);
      CHECK(matches(0.4 * tick, -0.2 * tick));
    }
    const TorqueOutput reverse{2, {-20, 10}, true};
    CHECK(backend.Write(101000, reverse).accepted);
    CHECK(matches(19.8, -9.9));
    CHECK(backend.Write(101000, reverse).accepted);
    CHECK(matches(19.8, -9.9));
    script->next_result = {false, 1};
    CHECK(!backend.Write(103000, reverse).accepted);
    script->next_result = {true, 0};
    CHECK(backend.Write(200000, reverse).accepted);
    CHECK(matches(19.4, -9.7));
    CHECK(backend.Write(202000, TorqueOutput{2, {}, true}).accepted);
    CHECK(matches(19, -9.5));
    CHECK(backend.Write(202000, TorqueOutput{2, {}}).accepted);
    CHECK(matches(0, 0));
    CHECK(backend.Write(204000, TorqueOutput{2, {-2, 3}}).accepted);
    CHECK(matches(-2, 3));
    CHECK(backend.Write(206000, target).accepted);
    CHECK(matches(-1.6, 2.8));
    backend.Close();
    backend.Initialize();
    backend.Arm();
    CHECK(backend.Write(208000, target).accepted);
    CHECK(matches(0.4, -0.2));
  }

  // Both ankle motors share the smaller allowed fraction after mapping.
  for (bool logical : {false, true}) {
    auto pair = PairConfig(logical);
    pair.control_period_us = 2000;
    pair.hardware->joints[0].torque_slew_rate_nm_s = 100;
    pair.hardware->joints[1].torque_slew_rate_nm_s = 100;
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    auto *script = port.get();
    script->snapshot.count = 2;
    for (int i = 0; i < 2; ++i) {
      SetObserved(&script->snapshot, i, pose->actuators[i], 0, 0, 900);
    }
    RealBackend backend(pair, std::move(port));
    backend.Initialize();
    backend.Arm();
    backend.Read(1000);
    const auto request = logical ? ExpectedTauPr(pose->jacobian, {2, -1})
                                 : irmv::kinematics::AxisPair{2, -1};
    CHECK(backend.Write(1000, TorqueOutput{2, {request[0], request[1]}, true})
              .accepted);
    const auto &sent = script->sends.back().output.torque;
    CHECK(std::abs(sent[0] - 0.2) < 1e-8);
    CHECK(std::abs(sent[1] + 0.1) < 1e-8);
    CHECK(backend.Write(3000, TorqueOutput{2, {request[0], request[1]}, true})
              .accepted);
    CHECK(!backend.Write(50000, TorqueOutput{2, {}, true}).accepted);
    CHECK(backend.Write(50000, TorqueOutput{2, {}}).accepted);
    CHECK(script->sends.back().output.torque[0] == 0);
  }

  // A failed Open closes what it opened and releases the lease.
  {
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->open_error = true;
    RealBackend backend(config, std::move(port));
    CHECK(InitializeThrows(backend, "scripted open failure"));
    CHECK(script->open_calls == 1);
    CHECK(script->close_calls == 1);
    DeviceLease lease = DeviceLease::Acquire(*config.hardware);
    CHECK(lease.held());
  }

  // A refused initial zero frame aborts the start and closes the port.
  {
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->next_result = WriteResult{false, 0x80000002u};
    RealBackend backend(config, std::move(port));
    CHECK(InitializeThrows(backend, "initial zero"));
    CHECK(script->close_calls >= 1);
  }

  // Arming order: open, an all-zero frame, every enable in configuration
  // order, then zero again. An accepted host submission proves no physical
  // state.
  {
    auto port = std::make_unique<ArmingScriptPort>();
    ArmingScriptPort *script = port.get();
    RealBackend backend(config, std::move(port));
    backend.Initialize();
    backend.Arm();
    const std::vector<std::string> expected = {
        "open", "torque", "enable:can0:1", "enable:can0:7", "torque"};
    CHECK(EventNames(*script) == expected);
    CHECK(script->command_calls == 0);
    CHECK(script->sends.size() == 2);
    backend.Close();
    CHECK(EventNames(*script).back() == "close");
  }

  // A later enable that is refused still submits zero and disables every
  // attempted motor, the refused one included, while the lease is held.
  {
    auto port = std::make_unique<ArmingScriptPort>();
    ArmingScriptPort *script = port.get();
    script->fail_enable_call = 2;
    RealBackend backend(config, std::move(port));
    std::string message;
    CHECK(InitializeFails(backend, &message));
    CHECK(Contains(message, "could not enable motor 7"));
    CHECK(Contains(message, "cleanup under lease"));
    CHECK(Contains(message, "zero accepted"));
    CHECK(Contains(message, "can0:1 disable accepted"));
    CHECK(Contains(message, "can0:7 disable accepted"));
    CHECK(Contains(message, "physical state unconfirmed"));
    const std::vector<std::string> expected = {
        "open",   "torque",           "enable:can0:1",    "enable:can0:7",
        "torque", "command:can0:1:0", "command:can0:7:0", "close"};
    CHECK(EventNames(*script) == expected);
    for (const ArmingScriptPort::Event &event : script->events) {
      if (event.name.rfind("command:", 0) == 0) {
        CHECK(event.command == irmv::hardware::kDisableMotorCommand);
      }
    }
    DeviceLease lease = DeviceLease::Acquire(*config.hardware);
    CHECK(lease.held());
  }

  // An enable that throws is uncertain and still disabled; later motors that
  // were never attempted are not named.
  {
    auto port = std::make_unique<ArmingScriptPort>();
    ArmingScriptPort *script = port.get();
    script->throw_enable_call = 1;
    RealBackend backend(config, std::move(port));
    std::string message;
    CHECK(InitializeFails(backend, &message));
    CHECK(Contains(message, "scripted enable exception"));
    CHECK(Contains(message, "can0:1 disable accepted"));
    CHECK(!Contains(message, "can0:7"));
    const std::vector<std::string> expected = {
        "open",   "torque",           "enable:can0:1",
        "torque", "command:can0:1:0", "close"};
    CHECK(EventNames(*script) == expected);
  }

  // A refused zero after the enables rolls back with zero and per-motor
  // disable for every enabled axis.
  {
    auto port = std::make_unique<ArmingScriptPort>();
    ArmingScriptPort *script = port.get();
    script->refuse_torque_call = 2;
    RealBackend backend(config, std::move(port));
    std::string message;
    CHECK(InitializeFails(backend, &message));
    CHECK(Contains(message, "zero frame after enabling"));
    CHECK(Contains(message, "can0:1 disable accepted"));
    CHECK(Contains(message, "can0:7 disable accepted"));
    const std::vector<std::string> expected = {
        "open",   "torque", "enable:can0:1",    "enable:can0:7",
        "torque", "torque", "command:can0:1:0", "command:can0:7:0",
        "close"};
    CHECK(EventNames(*script) == expected);
    CHECK(script->sends.size() == 3);
  }

  // Every cleanup refusal or exception is visible and never stops the other
  // axes from getting their own cleanup attempt.
  {
    auto port = std::make_unique<ArmingScriptPort>();
    ArmingScriptPort *script = port.get();
    script->fail_enable_call = 2;
    script->refuse_torque_call = 2;
    script->refuse_disable_motor = 1;
    script->throw_disable_motor = 7;
    RealBackend backend(config, std::move(port));
    std::string message;
    CHECK(InitializeFails(backend, &message));
    CHECK(Contains(message, "zero refused (code"));
    CHECK(Contains(message, "can0:1 disable refused (code"));
    CHECK(
        Contains(message, "can0:7 disable threw: scripted disable exception"));
    CHECK(script->command_calls == 2);
  }

  // A stop requested before arming opens nothing; a stop observed between
  // enables finishes cleanup for the motors already attempted.
  {
    auto port = std::make_unique<ArmingScriptPort>();
    ArmingScriptPort *script = port.get();
    RealBackend backend(config, std::move(port));
    backend.SetStopRequested([] { return true; });
    std::string message;
    CHECK(InitializeFails(backend, &message));
    CHECK(Contains(message, "cancelled before opening the device"));
    CHECK(script->events.empty());
  }
  {
    auto port = std::make_unique<ArmingScriptPort>();
    ArmingScriptPort *script = port.get();
    int consultations = 0;
    RealBackend backend(config, std::move(port));
    backend.SetStopRequested([&consultations] { return ++consultations == 4; });
    std::string message;
    CHECK(InitializeFails(backend, &message));
    CHECK(Contains(message, "cancelled before enabling every motor"));
    CHECK(Contains(message, "can0:1 disable accepted"));
    CHECK(!Contains(message, "can0:7"));
    const std::vector<std::string> expected = {
        "open",   "torque",           "enable:can0:1",
        "torque", "command:can0:1:0", "close"};
    CHECK(EventNames(*script) == expected);
  }

  // Another owner blocks the start before the port is opened.
  {
    DeviceLease owner = DeviceLease::Acquire(*config.hardware);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(config, std::move(port));
    CHECK(InitializeThrows(backend, "can-41-0"));
    CHECK(script->open_calls == 0);
    CHECK(script->close_calls == 0);
  }

  // No hardware table is refused rather than turned into an empty device.
  {
    RuntimeConfig without_hardware = config;
    without_hardware.hardware.reset();
    auto port = std::make_unique<ScriptedDriverPort>();
    RealBackend backend(without_hardware, std::move(port));
    CHECK(InitializeThrows(backend, "hardware table"));
  }
  // Parallel ankle, AB mode: actuator feedback passes through unchanged but the
  // pair must close inside the mechanism workspace, and torque stays in AB.
  {
    const RuntimeConfig pair_config = PairConfig(false);
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->snapshot.count = 2;
    SetObserved(&script->snapshot, 0, pose->actuators[0], 0.2, 0.3, 900, 800);
    SetObserved(&script->snapshot, 1, pose->actuators[1], -0.1, 0.4, 950, 1000);
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;

    const auto feedback = backend.Read(1000);
    CHECK(feedback.count == 2);
    CHECK(feedback.joints[0].valid);
    CHECK(feedback.joints[1].valid);
    CHECK(feedback.joints[0].connected);
    CHECK(feedback.joints[1].connected);
    CHECK(std::abs(feedback.joints[0].q - pose->actuators[0]) < 1e-12);
    CHECK(std::abs(feedback.joints[1].q - pose->actuators[1]) < 1e-12);
    CHECK(feedback.joints[0].dq == 0.2);
    CHECK(feedback.joints[1].dq == -0.1);
    CHECK(feedback.joints[0].tau_est == 0.3);
    CHECK(feedback.joints[1].tau_est == 0.4);
    CHECK(feedback.joints[0].rx_stamp_us == 900);
    CHECK(feedback.joints[1].rx_stamp_us == 950);
    CHECK(feedback.joints[0].freq_hz == 800);
    CHECK(feedback.joints[1].freq_hz == 800);

    const WriteResult direct =
        backend.Write(1000, TorqueOutput{2, {1.5, -2.5}});
    CHECK(direct.accepted);
    CHECK(script->sends.size() == 1);
    CHECK(script->sends[0].output.torque[0] == 1.5);
    CHECK(script->sends[0].output.torque[1] == -2.5);

    // AB keeps its coordinate but direct Backend calls still respect the
    // physical pair cap with one common factor.
    const WriteResult capped = backend.Write(1000, TorqueOutput{2, {6.0, 1.0}});
    CHECK(capped.accepted);
    CHECK(script->sends.size() == 2);
    CHECK(std::abs(script->sends[1].output.torque[0] - 5.0) < 1e-12);
    CHECK(std::abs(script->sends[1].output.torque[1] - 5.0 / 6.0) < 1e-12);
    backend.Close();

    // An AB pair that cannot close is not a usable observation, so a non-zero
    // request is refused while exact zero still reaches the port.
    RuntimeConfig wide = pair_config;
    wide.parallel_bindings[0].actuator_min = {-2.0, -2.0};
    wide.parallel_bindings[0].actuator_max = {2.0, 2.0};
    auto broken_port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *broken = broken_port.get();
    broken->snapshot.count = 2;
    SetObserved(&broken->snapshot, 0, 1.0, 0.0, 0.0, 900);
    SetObserved(&broken->snapshot, 1, -1.0, 0.0, 0.0, 900);
    RealBackend broken_backend(wide, std::move(broken_port));
    broken_backend.Initialize();
    broken_backend.Arm();
    broken->sends.clear();
    broken->send_calls = 0;
    const auto closed = broken_backend.Read(1000);
    CHECK(!closed.joints[0].valid);
    CHECK(!closed.joints[1].valid);
    const auto failures = broken_backend.FeedbackFaults();
    CHECK(failures.size == 1);
    if (failures.size == 1) {
      CHECK(failures.data[0].source == irmv::hardware::FaultSource::Binding);
      CHECK(failures.data[0].detail.message.View() ==
            "parallel feedback closure failed");
    }
    const int broken_sends = broken->send_calls;
    const WriteResult refused =
        broken_backend.Write(1000, TorqueOutput{2, {1.0, 1.0}});
    CHECK(!refused.accepted);
    CHECK(refused.error_code ==
          irmv::hardware::kParallelFeedbackUnavailableError);
    CHECK(broken->send_calls == broken_sends);
    const WriteResult zero =
        broken_backend.Write(1000, TorqueOutput{2, {0.0, 0.0}});
    CHECK(zero.accepted);
    CHECK(broken->send_calls == broken_sends + 1);
    CHECK(broken->sends.back().output.torque[0] == 0.0);
    CHECK(broken->sends.back().output.torque[1] == 0.0);
  }

  // Both control spaces report the same four observations from one read. A
  // valid first motor with a missing or delayed partner keeps its own motor
  // observation while the derived logical side gaps and a nonzero write is
  // still refused; exact zero remains available.
  {
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    for (const bool logical : {false, true}) {
      const RuntimeConfig pair_config = PairConfig(logical);
      auto port = std::make_unique<ScriptedDriverPort>();
      ScriptedDriverPort *script = port.get();
      script->snapshot.count = 2;
      SetObserved(&script->snapshot, 0, pose->actuators[0], 0.5, 0.1, 900, 800);
      SetObserved(&script->snapshot, 1, pose->actuators[1], -0.25, 0.2, 950,
                  1000);
      RealBackend backend(pair_config, std::move(port));
      backend.Initialize();
      backend.Arm();
      backend.Read(1000);

      const auto *feedback = backend.ParallelFeedbackLatest();
      CHECK(feedback != nullptr);
      CHECK(feedback->count == 1);
      const auto &group = feedback->bindings[0];
      CHECK(group.pair_valid);
      for (std::size_t side = 0; side < 2; ++side) {
        CHECK(group.actuators[side].position_valid);
        CHECK(group.actuators[side].position == pose->actuators[side]);
        CHECK(group.actuators[side].velocity_valid);
        CHECK(group.actuators[side].source ==
              irmv::hardware::ParallelFeedbackSource::RealMeasured);
        CHECK(group.logical_joints[side].position_valid);
        CHECK(group.logical_joints[side].source ==
              irmv::hardware::ParallelFeedbackSource::SharedSolverDerived);
      }
      CHECK(std::abs(group.logical_joints[0].position - 0.06) < 1e-8);
      CHECK(std::abs(group.logical_joints[1].position + 0.03) < 1e-8);
      CHECK(group.motor_stamps_valid);
      CHECK(group.motor_rx_stamp_us[0] == 900);
      CHECK(group.motor_rx_stamp_us[1] == 950);
      CHECK(group.motor_skew_us == 50);
      CHECK(!group.rotor[0].available);

      // A missing partner leaves the first motor observable.
      script->snapshot.joints[1].valid = false;
      backend.Read(1200);
      const auto *missing = backend.ParallelFeedbackLatest();
      CHECK(missing != nullptr);
      CHECK(!missing->bindings[0].pair_valid);
      CHECK(missing->bindings[0].actuators[0].position_valid);
      CHECK(missing->bindings[0].actuators[0].position == pose->actuators[0]);
      CHECK(!missing->bindings[0].actuators[1].position_valid);
      CHECK(!missing->bindings[0].logical_joints[0].position_valid);
      CHECK(missing->bindings[0].logical_joints[0].source ==
            irmv::hardware::ParallelFeedbackSource::Unavailable);
      script->sends.clear();
      script->send_calls = 0;
      const WriteResult refused =
          backend.Write(1200, TorqueOutput{2, {1.0, 0.0}});
      CHECK(!refused.accepted);
      CHECK(refused.error_code ==
            irmv::hardware::kParallelFeedbackUnavailableError);
      CHECK(script->send_calls == 0);
      const WriteResult zero = backend.Write(1200, TorqueOutput{2, {0.0, 0.0}});
      CHECK(zero.accepted);

      // A partner delayed beyond the configured skew is the same gap.
      script->snapshot = irmv::protocol::FeedbackSnapshot{};
      script->snapshot.count = 2;
      SetObserved(&script->snapshot, 0, pose->actuators[0], 0.5, 0.1, 900);
      SetObserved(&script->snapshot, 1, pose->actuators[1], -0.25, 0.2, 1200);
      backend.Read(1200);
      const auto *delayed = backend.ParallelFeedbackLatest();
      CHECK(delayed != nullptr);
      CHECK(!delayed->bindings[0].pair_valid);
      CHECK(delayed->bindings[0].actuators[0].position_valid);
      CHECK(delayed->bindings[0].motor_skew_us == 300);
      CHECK(!delayed->bindings[0].logical_joints[1].position_valid);
      const auto failures = backend.FeedbackFaults();
      CHECK(failures.size == 1);
      if (failures.size == 1) {
        CHECK(failures.data[0].source == irmv::hardware::FaultSource::Binding);
        CHECK(failures.data[0].detail.observed_value == 300);
        CHECK(failures.data[0].detail.limit == 100);
      }

      SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 1200);
      SetObserved(&script->snapshot, 1, 0.75, 0.0, 0.0, 1200);
      const auto rejected = backend.Read(1200);
      CHECK(!rejected.joints[1].valid);
      const auto limit_faults = backend.FeedbackFaults();
      CHECK(limit_faults.size == 1);
      if (limit_faults.size == 1) {
        const auto &fault = limit_faults.data[0];
        CHECK(fault.source == irmv::hardware::FaultSource::Actuator);
        CHECK(fault.detail.joint_index == 1);
        CHECK(fault.detail.condition ==
              irmv::protocol::FaultCondition::JointPositionExceeded);
        CHECK(fault.detail.observed_value == 0.75);
        CHECK(fault.detail.limit == 0.6);
      }
    }
  }

  // A calibrated motor observation expires on the run's own feedback timeout,
  // independent of its partner. A short driver snapshot still exposes every
  // motor it delivered, even though no logical solve is possible.
  {
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    // Both stamps are older than the run timeout even though the driver still
    // reports the samples as valid.
    {
      const RuntimeConfig pair_config = PairConfig(true);
      auto port = std::make_unique<ScriptedDriverPort>();
      ScriptedDriverPort *script = port.get();
      script->snapshot.count = 2;
      SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 900);
      SetObserved(&script->snapshot, 1, pose->actuators[1], 0.0, 0.0, 950);
      RealBackend backend(pair_config, std::move(port));
      backend.Initialize();
      backend.Arm();
      backend.Read(100'000);
      const auto &group = backend.ParallelFeedbackLatest()->bindings[0];
      CHECK(!group.pair_valid);
      CHECK(!group.actuators[0].position_valid);
      CHECK(!group.actuators[1].position_valid);
      CHECK(group.actuators[0].source ==
            irmv::hardware::ParallelFeedbackSource::Unavailable);
    }
    // One fresh motor stays observable while its stale partner gaps.
    {
      const RuntimeConfig pair_config = PairConfig(true);
      auto port = std::make_unique<ScriptedDriverPort>();
      ScriptedDriverPort *script = port.get();
      script->snapshot.count = 2;
      SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 900);
      SetObserved(&script->snapshot, 1, pose->actuators[1], 0.0, 0.0, 100'000);
      RealBackend backend(pair_config, std::move(port));
      backend.Initialize();
      backend.Arm();
      backend.Read(100'000);
      const auto &group = backend.ParallelFeedbackLatest()->bindings[0];
      CHECK(!group.pair_valid);
      CHECK(!group.actuators[0].position_valid);
      CHECK(group.actuators[1].position_valid);
      CHECK(!group.logical_joints[0].position_valid);
    }
    // The driver omits the second slot entirely: the delivered first motor is
    // still captured before the pair requires both slots for a solve.
    {
      const RuntimeConfig pair_config = PairConfig(true);
      auto port = std::make_unique<ScriptedDriverPort>();
      ScriptedDriverPort *script = port.get();
      script->snapshot.count = 1;
      SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 100'000);
      RealBackend backend(pair_config, std::move(port));
      backend.Initialize();
      backend.Arm();
      backend.Read(100'000);
      const auto &group = backend.ParallelFeedbackLatest()->bindings[0];
      CHECK(!group.pair_valid);
      CHECK(group.actuators[0].position_valid);
      CHECK(group.actuators[0].position == pose->actuators[0]);
      CHECK(!group.actuators[1].position_valid);
      CHECK(!group.logical_joints[0].position_valid);
      script->sends.clear();
      script->send_calls = 0;
      const WriteResult refused =
          backend.Write(100'000, TorqueOutput{2, {1.0, 0.0}});
      CHECK(!refused.accepted);
      CHECK(refused.error_code ==
            irmv::hardware::kParallelFeedbackUnavailableError);
      CHECK(script->send_calls == 0);
      CHECK(backend.Write(100'000, TorqueOutput{2, {0.0, 0.0}}).accepted);
    }
  }

  // A logical observation projection that overflows must not invalidate valid
  // direct-motor control: the position closure already succeeded and both
  // motor samples are usable. Logical-joint control keeps the old behavior.
  {
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    const double maximum = std::numeric_limits<double>::max();
    CHECK(!irmv::kinematics::LogicalTorqueFromActuator(pose->jacobian,
                                                       {maximum, maximum}));
    {
      const RuntimeConfig pair_config = PairConfig(false);
      auto port = std::make_unique<ScriptedDriverPort>();
      ScriptedDriverPort *script = port.get();
      script->snapshot.count = 2;
      SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, maximum, 900);
      SetObserved(&script->snapshot, 1, pose->actuators[1], 0.0, maximum, 950);
      RealBackend backend(pair_config, std::move(port));
      backend.Initialize();
      backend.Arm();
      script->sends.clear();
      script->send_calls = 0;
      const auto active = backend.Read(1000);
      const auto &group = backend.ParallelFeedbackLatest()->bindings[0];
      CHECK(group.pair_valid);
      for (std::size_t side = 0; side < 2; ++side) {
        CHECK(group.actuators[side].position_valid);
        CHECK(group.actuators[side].position == pose->actuators[side]);
        CHECK(group.actuators[side].velocity_valid);
        CHECK(group.actuators[side].feedback_torque_valid);
        CHECK(group.actuators[side].source ==
              irmv::hardware::ParallelFeedbackSource::RealMeasured);
        CHECK(group.logical_joints[side].position_valid);
        CHECK(group.logical_joints[side].velocity_valid);
        CHECK(!group.logical_joints[side].feedback_torque_valid);
        CHECK(group.logical_joints[side].source ==
              irmv::hardware::ParallelFeedbackSource::SharedSolverDerived);
      }
      // Direct-motor control keeps the valid motors in the active read.
      CHECK(active.joints[0].valid);
      CHECK(active.joints[0].q == pose->actuators[0]);
      const WriteResult written =
          backend.Write(1000, TorqueOutput{2, {1.0, 0.0}});
      CHECK(written.accepted);
      CHECK(script->sends.size() == 1);
    }
    {
      const RuntimeConfig pair_config = PairConfig(true);
      auto port = std::make_unique<ScriptedDriverPort>();
      ScriptedDriverPort *script = port.get();
      script->snapshot.count = 2;
      SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, maximum, 900);
      SetObserved(&script->snapshot, 1, pose->actuators[1], 0.0, maximum, 950);
      RealBackend backend(pair_config, std::move(port));
      backend.Initialize();
      backend.Arm();
      script->sends.clear();
      script->send_calls = 0;
      const auto active = backend.Read(1000);
      const auto &group = backend.ParallelFeedbackLatest()->bindings[0];
      // The same read-only observation as direct-motor mode.
      CHECK(group.pair_valid);
      for (std::size_t side = 0; side < 2; ++side) {
        CHECK(group.actuators[side].position_valid);
        CHECK(group.actuators[side].position == pose->actuators[side]);
        CHECK(group.actuators[side].velocity_valid);
        CHECK(group.actuators[side].feedback_torque_valid);
        CHECK(group.actuators[side].source ==
              irmv::hardware::ParallelFeedbackSource::RealMeasured);
        CHECK(group.logical_joints[side].position_valid);
        CHECK(group.logical_joints[side].velocity_valid);
        CHECK(!group.logical_joints[side].feedback_torque_valid);
        CHECK(group.logical_joints[side].source ==
              irmv::hardware::ParallelFeedbackSource::SharedSolverDerived);
      }
      // Logical-joint control still invalidates the active feedback and
      // refuses a nonzero write.
      CHECK(!active.joints[0].valid);
      CHECK(active.joints[0].q == 0.0);
      const WriteResult refused =
          backend.Write(1000, TorqueOutput{2, {1.0, 0.0}});
      CHECK(!refused.accepted);
      CHECK(refused.error_code ==
            irmv::hardware::kParallelFeedbackUnavailableError);
    }
  }

  // Parallel ankle, logical-joint mode: feedback is forward-solved, velocity
  // goes through J^-1 and torque through J^T; the pair timestamp and frequency
  // are the conservative ones.
  {
    const RuntimeConfig pair_config = PairConfig(true);
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->snapshot.count = 2;
    SetObserved(&script->snapshot, 0, pose->actuators[0], 0.5, 0.1, 900, 800);
    SetObserved(&script->snapshot, 1, pose->actuators[1], -0.25, 0.2, 950,
                1000);
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;

    const auto feedback = backend.Read(1000);
    CHECK(feedback.joints[0].valid);
    CHECK(feedback.joints[1].valid);
    CHECK(std::abs(feedback.joints[0].q - 0.06) < 1e-8);
    CHECK(std::abs(feedback.joints[1].q + 0.03) < 1e-8);
    const auto expected_dq = ExpectedDqPr(pose->jacobian, {0.5, -0.25});
    const auto expected_tau = ExpectedTauPr(pose->jacobian, {0.1, 0.2});
    CHECK(std::abs(feedback.joints[0].dq - expected_dq[0]) < 1e-8);
    CHECK(std::abs(feedback.joints[1].dq - expected_dq[1]) < 1e-8);
    CHECK(std::abs(feedback.joints[0].tau_est - expected_tau[0]) < 1e-8);
    CHECK(std::abs(feedback.joints[1].tau_est - expected_tau[1]) < 1e-8);
    CHECK(feedback.joints[0].rx_stamp_us == 900);
    CHECK(feedback.joints[1].rx_stamp_us == 950);
    CHECK(feedback.joints[0].freq_hz == 800);
    CHECK(feedback.joints[1].freq_hz == 800);
    CHECK(feedback.joints[0].error_code == 0);
    CHECK(feedback.joints[1].error_code == 0);

    const WriteResult written =
        backend.Write(1000, TorqueOutput{2, {1.0, 0.5}});
    CHECK(written.accepted);
    const auto expected_ab = ExpectedTauAb(pose->jacobian, {1.0, 0.5});
    CHECK(script->sends.size() == 1);
    CHECK(std::abs(script->sends[0].output.torque[0] - expected_ab[0]) < 1e-8);
    CHECK(std::abs(script->sends[0].output.torque[1] - expected_ab[1]) < 1e-8);
    // The transposed solve really reproduces the requested PR torque.
    const auto round_trip = ExpectedTauPr(
        pose->jacobian,
        {script->sends[0].output.torque[0], script->sends[0].output.torque[1]});
    CHECK(std::abs(round_trip[0] - 1.0) < 1e-8);
    CHECK(std::abs(round_trip[1] - 0.5) < 1e-8);
  }

  // Asymmetric actuator torque limits scale the pair by one common factor,
  // keeping the requested PR direction instead of clipping one actuator.
  {
    RuntimeConfig pair_config = PairConfig(true);
    pair_config.parallel_bindings[0].actuator_torque_limit = {0.1, 0.05};
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->snapshot.count = 2;
    SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 900);
    SetObserved(&script->snapshot, 1, pose->actuators[1], 0.0, 0.0, 900);
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;
    backend.Read(1000);

    const auto unscaled = ExpectedTauAb(pose->jacobian, {1.0, 0.0});
    double scale = 1.0;
    const double limits[2] = {0.1, 0.05};
    for (int index = 0; index < 2; ++index) {
      const double magnitude = std::abs(unscaled[index]);
      if (magnitude > limits[index]) {
        scale = std::min(scale, limits[index] / magnitude);
      }
    }
    CHECK(scale < 1.0);
    const WriteResult written =
        backend.Write(1000, TorqueOutput{2, {1.0, 0.0}});
    CHECK(written.accepted);
    CHECK(script->sends.size() == 1);
    CHECK(std::abs(script->sends[0].output.torque[0] - unscaled[0] * scale) <
          1e-10);
    CHECK(std::abs(script->sends[0].output.torque[1] - unscaled[1] * scale) <
          1e-10);
    CHECK(std::abs(script->sends[0].output.torque[0]) <= 0.1);
    CHECK(std::abs(script->sends[0].output.torque[1]) <= 0.05);
  }

  // Every way a pair can stop being usable rejects both slots: stale,
  // reordered, missing, out of physical bounds and all-default absence. A
  // driver error survives projection without invalidating the pair.
  {
    const RuntimeConfig pair_config = PairConfig(true);
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();

    auto observed = [&] {
      irmv::protocol::FeedbackSnapshot snapshot;
      snapshot.count = 2;
      SetObserved(&snapshot, 0, pose->actuators[0], 0.5, 0.1, 900, 800);
      SetObserved(&snapshot, 1, pose->actuators[1], -0.25, 0.2, 950, 1000);
      return snapshot;
    };

    // In passive Boot a previously seen partner may drop out, go stale
    // or fall out of sync. An unsafe remaining actuator still faults.
    script->snapshot = observed();
    backend.Read(1000);
    CHECK(backend.ParallelFeedbackLatest()->bindings[0].pair_valid);
    backend.Read(50'000);
    CHECK(backend.ParallelFeedbackLatest()->bindings[0].awaiting_partner);
    CHECK(backend.FeedbackFaults().size == 0);
    script->snapshot.joints[1].rx_stamp_us = 1200;
    backend.Read(1200);
    CHECK(backend.ParallelFeedbackLatest()->bindings[0].awaiting_partner);
    CHECK(backend.FeedbackFaults().size == 0);
    script->snapshot.joints[1].connected = false;
    script->snapshot.joints[1].valid = false;
    backend.Read(1200);
    CHECK(backend.ParallelFeedbackLatest()->bindings[0].awaiting_partner);
    script->snapshot.joints[0].dq = 20;
    backend.Read(1200);
    CHECK(!backend.ParallelFeedbackLatest()->bindings[0].awaiting_partner);
    CHECK(backend.FeedbackFaults().size == 1);
    script->snapshot = observed();
    backend.Read(1000);
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;

    irmv::protocol::FeedbackSnapshot snapshot = observed();
    snapshot.joints[0].error_code = 0x80010000u;
    script->snapshot = snapshot;
    auto feedback = backend.Read(1000);
    CHECK(feedback.joints[0].valid);
    CHECK(feedback.joints[1].valid);
    CHECK(feedback.joints[0].error_code == 0x80010000u);
    CHECK(feedback.joints[1].error_code == 0);
    CHECK(std::abs(feedback.joints[0].q - 0.06) < 1e-8);
    CHECK(std::abs(feedback.joints[1].q + 0.03) < 1e-8);
    CHECK(backend.FeedbackFaults().size == 0);
    CHECK(backend.Write(1000, TorqueOutput{2, {1.0, 0.5}}).accepted);

    // Stale against the deployment feedback timeout.
    script->snapshot = observed();
    feedback = backend.Read(50'000);
    CHECK(!feedback.joints[0].valid);
    CHECK(!feedback.joints[1].valid);
    CHECK(feedback.joints[0].q == 0.0);

    // Reordered by more than the configured pair skew.
    script->snapshot = observed();
    script->snapshot.joints[0].rx_stamp_us = 900;
    script->snapshot.joints[1].rx_stamp_us = 1200;
    feedback = backend.Read(1200);
    CHECK(!feedback.joints[0].valid);
    CHECK(!feedback.joints[1].valid);

    // One actuator missing.
    script->snapshot = observed();
    script->snapshot.joints[1].valid = false;
    feedback = backend.Read(1000);
    CHECK(!feedback.joints[0].valid);
    CHECK(!feedback.joints[1].valid);
    CHECK(feedback.joints[0].q == 0.0);

    // Outside the physical actuator bound even though the closure might solve.
    script->snapshot = observed();
    script->snapshot.joints[0].q = 0.7;
    feedback = backend.Read(1000);
    CHECK(!feedback.joints[0].valid);
    CHECK(!feedback.joints[1].valid);

    // Velocity beyond the configured actuator limit.
    script->snapshot = observed();
    script->snapshot.joints[1].dq = 20.0;
    feedback = backend.Read(1000);
    CHECK(!feedback.joints[0].valid);
    CHECK(!feedback.joints[1].valid);

    // Non-finite evidence is never converted into a valid pose.
    script->snapshot = observed();
    script->snapshot.joints[0].dq = std::numeric_limits<double>::quiet_NaN();
    feedback = backend.Read(1000);
    CHECK(!feedback.joints[0].valid);
    CHECK(!feedback.joints[1].valid);

    // One actuator observed and one never observed must not collapse into the
    // all-default absence shape: the observed slot keeps its evidence.
    script->snapshot = irmv::protocol::FeedbackSnapshot{};
    script->snapshot.count = 2;
    SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 900);
    feedback = backend.Read(1000);
    CHECK(!feedback.joints[0].valid);
    CHECK(feedback.joints[0].connected);
    CHECK(feedback.joints[0].rx_stamp_us == 900);
    CHECK(feedback.joints[1].rx_stamp_us == 0);
    CHECK(!feedback.joints[1].valid);

    CHECK(backend.ParallelFeedbackLatest()->bindings[0].awaiting_partner);
    script->snapshot.joints[0].error_code = 1;
    backend.Read(1000);
    CHECK(backend.ParallelFeedbackLatest()->bindings[0].awaiting_partner);

    // Never observed at all: the documented all-default shape survives.
    script->snapshot = irmv::protocol::FeedbackSnapshot{};
    script->snapshot.count = 2;
    feedback = backend.Read(1000);
    CHECK(!feedback.joints[0].valid);
    CHECK(!feedback.joints[0].connected);
    CHECK(feedback.joints[0].rx_stamp_us == 0);
    CHECK(feedback.joints[0].q == 0.0);
    CHECK(feedback.joints[0].dq == 0.0);
    CHECK(feedback.joints[0].tau_est == 0.0);
    CHECK(feedback.joints[0].freq_hz == 0.0);
    CHECK(feedback.joints[0].error_code == 0);
    CHECK(!feedback.joints[1].valid);
    CHECK(feedback.joints[1].q == 0.0);
  }

  // Write gating: exact zero works before any read and after a failed sample;
  // non-zero needs the current read's pair, and never reuses an older one.
  {
    const RuntimeConfig pair_config = PairConfig(true);
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;

    const WriteResult zero_before =
        backend.Write(1000, TorqueOutput{2, {0.0, 0.0}});
    CHECK(zero_before.accepted);
    CHECK(script->sends.size() == 1);
    const WriteResult nonzero_before =
        backend.Write(1000, TorqueOutput{2, {1.0, 1.0}});
    CHECK(!nonzero_before.accepted);
    CHECK(nonzero_before.error_code ==
          irmv::hardware::kParallelFeedbackUnavailableError);
    CHECK(script->sends.size() == 1);

    script->snapshot = irmv::protocol::FeedbackSnapshot{};
    script->snapshot.count = 2;
    SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 900);
    SetObserved(&script->snapshot, 1, pose->actuators[1], 0.0, 0.0, 950);
    backend.Read(1000);
    CHECK(backend.Write(1000, TorqueOutput{2, {1.0, 0.0}}).accepted);
    const int sent_after_valid = script->send_calls;

    // A failed read clears the transform: the next non-zero write is refused
    // even though a valid read happened just before it.
    script->snapshot.joints[1].rx_stamp_us = 0;
    backend.Read(1500);
    const WriteResult after_failure =
        backend.Write(1500, TorqueOutput{2, {1.0, 0.0}});
    CHECK(!after_failure.accepted);
    CHECK(after_failure.error_code ==
          irmv::hardware::kParallelFeedbackUnavailableError);
    CHECK(script->send_calls == sent_after_valid);
    const WriteResult zero_fallback =
        backend.Write(1500, TorqueOutput{2, {0.0, 0.0}});
    CHECK(zero_fallback.accepted);
    CHECK(script->send_calls == sent_after_valid + 1);
    CHECK(script->sends.back().output.torque[0] == 0.0);
    CHECK(script->sends.back().output.torque[1] == 0.0);

    // Age is rechecked at write time: the current read may not be arbitrarily
    // old by the time the command is submitted.
    script->snapshot.joints[0].rx_stamp_us = 2000;
    script->snapshot.joints[1].rx_stamp_us = 2050;
    const auto refreshed = backend.Read(2050);
    CHECK(refreshed.joints[0].valid && refreshed.joints[1].valid);
    const auto deadline = 2000 + pair_config.timeouts.feedback_us;
    CHECK(backend.Write(deadline, TorqueOutput{2, {1.0, 0.0}}).accepted);
    const WriteResult too_late =
        backend.Write(deadline + 1, TorqueOutput{2, {1.0, 0.0}});
    CHECK(!too_late.accepted);
    CHECK(too_late.error_code ==
          irmv::hardware::kParallelFeedbackUnavailableError);
  }

  // A mapping failure is explicit and is reported before any frame is sent.
  {
    RuntimeConfig pair_config = PairConfig(true);
    pair_config.parallel_bindings[0].actuator_torque_limit[0] =
        std::numeric_limits<double>::quiet_NaN();
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->snapshot.count = 2;
    SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 900);
    SetObserved(&script->snapshot, 1, pose->actuators[1], 0.0, 0.0, 950);
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;
    backend.Read(1000);
    const WriteResult refused =
        backend.Write(1000, TorqueOutput{2, {1.0, 0.0}});
    CHECK(!refused.accepted);
    CHECK(refused.error_code == irmv::hardware::kParallelMappingError);
    CHECK(script->send_calls == 0);
  }

  // Read receives the instant the read started. A frame that arrived while the
  // snapshot was being copied is newer than that instant but still legitimate;
  // Write later compares it against the submission instant.
  {
    const RuntimeConfig pair_config = PairConfig(true);
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->snapshot.count = 2;
    SetObserved(&script->snapshot, 0, pose->actuators[0], 0.0, 0.0, 950);
    SetObserved(&script->snapshot, 1, pose->actuators[1], 0.0, 0.0, 1050);
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;
    const auto feedback = backend.Read(1000);
    CHECK(feedback.joints[0].valid);
    CHECK(feedback.joints[1].valid);
    CHECK(feedback.joints[0].rx_stamp_us == 950);
    CHECK(feedback.joints[1].rx_stamp_us == 1050);
    // The newest stamp is still ahead of this submission instant: refuse.
    const WriteResult early = backend.Write(1000, TorqueOutput{2, {1.0, 0.0}});
    CHECK(!early.accepted);
    CHECK(early.error_code ==
          irmv::hardware::kParallelFeedbackUnavailableError);
    CHECK(script->send_calls == 0);
    CHECK(backend.Write(1100, TorqueOutput{2, {1.0, 0.0}}).accepted);
    CHECK(script->send_calls == 1);
  }

  // An invalid routing table is refused before the port is opened or enabled.
  {
    RuntimeConfig bad = PairConfig(false);
    bad.parallel_bindings[0].active_slots = {0, 2};
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(bad, std::move(port));
    CHECK(InitializeThrows(backend, "slot"));
    CHECK(script->open_calls == 0);
    CHECK(script->enable_calls == 0);
    CHECK(script->close_calls == 0);
  }
  {
    RuntimeConfig overlap = PairConfig(false);
    overlap.parallel_bindings.push_back(overlap.parallel_bindings[0]);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(overlap, std::move(port));
    CHECK(InitializeThrows(backend, "more than one"));
    CHECK(script->open_calls == 0);
  }

  // A joint outside the pair is untouched by AB/PR routing in both directions.
  {
    const RuntimeConfig pair_config = ThreeJointPairConfig(true);
    const auto pose =
        irmv::kinematics::SolveActuators(TestGeometry(), {0.06, -0.03});
    CHECK(pose);
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->snapshot.count = 3;
    SetObserved(&script->snapshot, 0, pose->actuators[0], 0.5, 0.1, 900, 800);
    SetObserved(&script->snapshot, 1, pose->actuators[1], -0.25, 0.2, 950,
                1000);
    SetObserved(&script->snapshot, 2, 0.25, -0.4, 0.7, 925, 900);
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->sends.clear();
    script->send_calls = 0;

    const auto feedback = backend.Read(1000);
    CHECK(std::abs(feedback.joints[0].q - 0.06) < 1e-8);
    CHECK(feedback.joints[2].valid);
    CHECK(feedback.joints[2].q == 0.25);
    CHECK(feedback.joints[2].dq == -0.4);
    CHECK(feedback.joints[2].tau_est == 0.7);
    CHECK(feedback.joints[2].rx_stamp_us == 925);

    const WriteResult written =
        backend.Write(1000, TorqueOutput{3, {1.0, 0.5, 7.0}});
    CHECK(written.accepted);
    CHECK(script->sends.size() == 1);
    CHECK(script->sends[0].output.torque[2] == 7.0);
    const auto expected_ab = ExpectedTauAb(pose->jacobian, {1.0, 0.5});
    CHECK(std::abs(script->sends[0].output.torque[0] - expected_ab[0]) < 1e-8);
    CHECK(std::abs(script->sends[0].output.torque[1] - expected_ab[1]) < 1e-8);
  }

  // Bench: one disable per configured physical axis survives a refusal, and no
  // torque frame can leave afterwards.
  {
    RuntimeConfig bench_config = TwoJointConfig();
    bench_config.timeouts.feedback_us = 2000;
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(bench_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->on_command = [script](const ScriptedDriverPort::Command &command) {
      script->next_command_result =
          command.motor_id == 7 ? WriteResult{false, 9} : WriteResult{true, 0};
    };
    const irmv::hardware::BenchBeginResult begin = backend.BeginBench(2000);
    CHECK(begin.latched);
    CHECK(begin.attempted == 2);
    CHECK(begin.accepted == 1);
    CHECK(begin.refused == 1);
    CHECK(begin.threw == 0);
    CHECK(script->command_calls == 2);
    CHECK(script->commands[0].command == irmv::hardware::kDisableMotorCommand);
    CHECK(script->commands[1].command == irmv::hardware::kDisableMotorCommand);
    CHECK(script->commands[0].motor_id == 1);
    CHECK(script->commands[1].motor_id == 7);

    const int sends_before = script->send_calls;
    const WriteResult refused =
        backend.Write(2000, TorqueOutput{2, {1.0, 2.0}});
    CHECK(!refused.accepted);
    CHECK(refused.error_code == irmv::hardware::kBenchLatchedError);
    CHECK(script->send_calls == sends_before);

    // A second latch attempt never re-submits a disable.
    const irmv::hardware::BenchBeginResult again = backend.BeginBench(2010);
    CHECK(again.latched);
    CHECK(again.attempted == 2);
    CHECK(again.accepted == 1);
    CHECK(script->command_calls == 2);

    // Close sends nothing after the latch.
    backend.Close();
    CHECK(script->send_calls == sends_before);
  }

  // A throwing disable is counted and the remaining axis is still attempted.
  {
    RuntimeConfig bench_config = TwoJointConfig();
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(bench_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    script->on_command = [](const ScriptedDriverPort::Command &command) {
      if (command.motor_id == 1) {
        throw std::runtime_error("scripted disable exception");
      }
    };
    const irmv::hardware::BenchBeginResult begin = backend.BeginBench(2000);
    CHECK(begin.latched);
    CHECK(begin.attempted == 2);
    CHECK(begin.accepted == 1);
    CHECK(begin.threw == 1);
    CHECK(script->command_calls == 2);
  }

  // Readiness needs a fresh Mode=0 heartbeat after each accepted disable.
  {
    RuntimeConfig bench_config = TwoJointConfig();
    bench_config.timeouts.feedback_us = 2000;
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(bench_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    // The submission stamp is taken after each send; this deterministic clock
    // keeps the evidence window at the same instant the test models.
    backend.SetBenchClock([] { return 1000; });
    CHECK(backend.BeginBench(1000).latched);

    // Heartbeats received before the submission are not evidence.
    script->heartbeats[0] = {true, 0, 900};
    script->heartbeats[1] = {true, 0, 900};
    backend.Read(1000);
    CHECK(!backend.BenchEvidence(1000).ready);

    // Fresh Mode=0 after both submissions is evidence.
    script->heartbeats[0] = {true, 0, 1200};
    script->heartbeats[1] = {true, 0, 1300};
    backend.Read(1400);
    irmv::hardware::BenchStatus status = backend.BenchEvidence(1400);
    CHECK(status.latched);
    CHECK(status.ready);
    CHECK(status.axis_count == 2);
    CHECK(status.accepted_count == 2);
    CHECK(status.ready_count == 2);

    // A stale heartbeat loses readiness without forgetting the accepted
    // disable submission.
    status = backend.BenchEvidence(4001);
    CHECK(!status.ready);
    CHECK(status.accepted_count == 2);
    CHECK(status.ready_count == 0);

    // A non-standby Mode after the submission loses readiness; a later fresh
    // Mode=0 qualifies again because the drive may not have processed the
    // disable yet when the crossing frame was sampled.
    script->heartbeats[0] = {true, 1, 1500};
    script->heartbeats[1] = {true, 0, 1500};
    backend.Read(1500);
    CHECK(!backend.BenchEvidence(1500).ready);
    script->heartbeats[0] = {true, 0, 1600};
    backend.Read(1600);
    status = backend.BenchEvidence(1600);
    CHECK(status.ready);
    CHECK(status.axes[0].last_mode_observed);
    CHECK(status.axes[0].last_mode == 0);
  }

  // Each axis opens its evidence window after its own send returns: a heartbeat
  // after the tick instant but before that axis's submission is not evidence.
  {
    RuntimeConfig bench_config = TwoJointConfig();
    bench_config.timeouts.feedback_us = 2000;
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(bench_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    std::size_t clock_calls = 0;
    backend.SetBenchClock([&clock_calls] {
      // First axis submits at 1050, second at 1250; both after the tick 1000.
      return clock_calls++ == 0 ? 1050 : 1250;
    });
    CHECK(backend.BeginBench(1000).latched);
    script->heartbeats[0] = {true, 0, 1100};
    script->heartbeats[1] = {true, 0, 1200};
    backend.Read(1300);
    irmv::hardware::BenchStatus status = backend.BenchEvidence(1300);
    CHECK(status.axes[0].disable_accepted);
    CHECK(status.axes[1].disable_accepted);
    CHECK(status.axes[1].submit_us == 1250);
    CHECK(!status.ready);
    CHECK(status.ready_count == 1);
    script->heartbeats[1] = {true, 0, 1260};
    backend.Read(1300);
    CHECK(backend.BenchEvidence(1300).ready);
  }

  // A failed submission clock never substitutes the earlier tick time.
  {
    RuntimeConfig bench_config = TwoJointConfig();
    bench_config.timeouts.feedback_us = 2000;
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(bench_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    backend.SetBenchClock([]() -> irmv::protocol::TimeUs {
      throw std::runtime_error("scripted clock failure");
    });
    CHECK(backend.BeginBench(1000).accepted == 2);
    script->heartbeats[0] = {true, 0, 1100};
    script->heartbeats[1] = {true, 0, 1100};
    backend.Read(1200);
    CHECK(!backend.BenchEvidence(1200).ready);
  }

  // The AB visualization uses the PR value already solved before Bench.
  {
    RuntimeConfig pair_config = PairConfig(false);
    pair_config.timeouts.feedback_us = 20000;
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    script->snapshot.count = 2;
    SetObserved(&script->snapshot, 0, 0.02, 0.0, 0.0, 900);
    SetObserved(&script->snapshot, 1, -0.01, 0.0, 0.0, 900);
    RealBackend backend(pair_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    const auto feedback = backend.Read(1100);
    CHECK(feedback.joints[0].valid);
    const irmv::hardware::BenchPose pose = backend.BenchPoseLatest();
    CHECK(pose.available);
    CHECK(pose.joint_count == 2);
    CHECK(pose.joint_valid[0]);
    CHECK(pose.joint_valid[1]);
    const auto expected = irmv::kinematics::SolveLogicalJoints(
        pair_config.parallel_bindings[0].geometry, {0.02, -0.01},
        pair_config.parallel_bindings[0].seed);
    CHECK(expected.has_value());
    CHECK(std::abs(pose.measured_q[0] - expected->logical_joints[0]) < 1e-8);
    CHECK(std::abs(pose.measured_q[1] - expected->logical_joints[1]) < 1e-8);

    // Losing one axis invalidates both displayed PR coordinates.
    script->snapshot.joints[1] = {};
    backend.Read(1200);
    const auto lost = backend.BenchPoseLatest();
    CHECK(lost.available);
    CHECK(!lost.joint_valid[0]);
    CHECK(!lost.joint_valid[1]);
  }

  // Re-enabling after the latch is refused before any device call.
  {
    RuntimeConfig bench_config = TwoJointConfig();
    auto port = std::make_unique<ScriptedDriverPort>();
    ScriptedDriverPort *script = port.get();
    RealBackend backend(bench_config, std::move(port));
    backend.Initialize();
    backend.Arm();
    CHECK(backend.BeginBench(2000).latched);
    const int opens_before = script->open_calls;
    const int enables_before = script->enable_calls;
    CHECK(InitializeThrows(backend, "bench latch"));
    CHECK(script->open_calls == opens_before);
    CHECK(script->enable_calls == enables_before);
  }

  return 0;
}
