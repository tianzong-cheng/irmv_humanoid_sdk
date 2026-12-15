#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <utility>

#include "irmv/configuration/config.hpp"
#include "irmv/configuration/fault_location.hpp"
#include "support/check.hpp"
#include "support/config_layers.hpp"

namespace {

using irmv::configuration::ConfigError;
using irmv::configuration::LoadConfig;
using irmv::test::TemporaryLayers;
using Json = nlohmann::json;

Json Model() {
  return {
      {"schema_version", 1},
      {"model_id", "synthetic-two-joint"},
      {"revision", "1"},
      {"units", {{"position", "rad"}, {"velocity", "rad_s"}, {"torque", "Nm"}}},
      {"joints",
       {{{"name", "test_left"},
         {"position_min", -2},
         {"position_max", 2},
         {"velocity_limit", 10},
         {"torque_limit", 20}},
        {{"name", "test_right"},
         {"position_min", -2},
         {"position_max", 2},
         {"velocity_limit", 10},
         {"torque_limit", 20}}}}};
}

// The wiring and calibration facts belong to the model; the instance carries
// only the per-unit bindings (device index/channel and encoder offsets).
Json HardwareModel() {
  Json model = Model();
  model["buses"] = {{{"name", "can0"},
                     {"device_type", 41},
                     {"arbitration_bps", 1000000},
                     {"data_bps", 5000000},
                     {"iso_mode", true},
                     {"resistance_enabled", false}},
                    {{"name", "can1"},
                     {"device_type", 41},
                     {"arbitration_bps", 1000000},
                     {"data_bps", 5000000},
                     {"iso_mode", true},
                     {"resistance_enabled", false}}};
  model["actuators"] = {{"test_left",
                         {{"bus", "can0"},
                          {"motor_id", 1},
                          {"direction", 1},
                          {"reduction_ratio", 36.0},
                          {"torque_constant", 0.1}}},
                        {"test_right",
                         {{"bus", "can1"},
                          {"motor_id", 7},
                          {"direction", -1},
                          {"reduction_ratio", 10.0},
                          {"torque_constant", 0.13}}}};
  return model;
}

Json Deployment() {
  return {
      {"schema_version", 1},
      {"robot_instance", "instance.json"},
      {"runtime",
       {{"control_hz", 500},
        {"damping", {{"kd", {{"test_left", 2}, {"test_right", 2}}}}},
        {"safety",
         {{"joint_velocity_limits", {{"test_left", 10}, {"test_right", 10}}},
          {"torque_limits", {{"test_left", 20}, {"test_right", 20}}},
          {"target_velocity_limits", {{"test_left", 10}, {"test_right", 10}}},
          {"command_limits",
           {{"kp", {{"test_left", 100}, {"test_right", 100}}},
            {"kd", {{"test_left", 10}, {"test_right", 10}}},
            {"tau_ff", {{"test_left", 20}, {"test_right", 20}}}}},
          {"timeouts",
           {{"command_us", 100000},
            {"source_state_us", 150000},
            {"feedback_us", 20000},
            {"imu_us", 20000},
            {"supervisor_us", 300000}}}}},
        {"boot",
         {{"frequency_grace_us", 1000000},
          {"healthy_window_us", 100000},
          {"deadline_us", 2000000},
          {"minimum_frequency_hz", 400}}},
        {"recovery",
         {{"healthy_window_us", 100000}, {"minimum_frequency_hz", 400}}},
        {"imu_required", false},
        {"continuity",
         {{"position_delta", {{"test_left", 0.1}, {"test_right", 0.1}}},
          {"velocity_delta", {{"test_left", 0.5}, {"test_right", 0.5}}},
          {"torque_delta", {{"test_left", 5}, {"test_right", 5}}}}},
        {"state_window_capacity", 1024}}},
      {"telemetry",
       {{"level", "INFO"},
        {"directory", "logs"},
        {"rotate_bytes", 1048576},
        {"retained_files", 3},
        {"queue_capacity", 1024}}},
      {"dds", {{"domain", 1}, {"interface", "lo"}}}};
}

Json FakeInstance() {
  return {{"schema_version", 1},
          {"robot_model", "model.json"},
          {"backend", "fake"}};
}

Json RealInstance() {
  Json instance = {{"schema_version", 1},
                   {"robot_model", "model.json"},
                   {"backend", "real"}};
  instance["buses"] = {{"can0", {{"device_index", 0}, {"channel", 0}}},
                       {"can1", {{"device_index", 0}, {"channel", 1}}}};
  instance["actuators"] = {{"test_left", {{"encoder_offset", 0.0}}},
                           {"test_right", {{"encoder_offset", 0.25}}}};
  return instance;
}

bool ThrowsAt(const Json &deployment, const Json &instance, const Json &model,
              std::string_view field_path) {
  const TemporaryLayers file(deployment, instance, model);
  try {
    static_cast<void>(LoadConfig(file.path()));
  } catch (const ConfigError &error) {
    return error.field_path() == field_path &&
           std::string_view(error.what()).find(field_path) !=
               std::string_view::npos;
  }
  return false;
}

bool Rejected(const Json &deployment, const Json &instance, const Json &model) {
  const TemporaryLayers file(deployment, instance, model);
  try {
    static_cast<void>(LoadConfig(file.path()));
  } catch (const ConfigError &) {
    return true;
  }
  return false;
}

}  // namespace

int main() {
  // The shipped fake layers carry no hardware table and keep working.
  const auto fake = LoadConfig("config/fake/run.json");
  CHECK(!fake.hardware.has_value());
  CHECK(fake.backend == "fake");
  CHECK(fake.deployment == "fake_only");

  const TemporaryLayers real_file(Deployment(), RealInstance(),
                                  HardwareModel());
  const auto real = LoadConfig(real_file.path());
  CHECK(real.deployment == "real");
  CHECK(real.backend == "real");
  CHECK(real.hardware.has_value());
  CHECK(real.hardware->buses.size() == 2);
  CHECK(real.hardware->buses[0].device_index == 0);
  CHECK(real.hardware->buses[0].channel == 0);
  CHECK(real.hardware->buses[1].channel == 1);
  CHECK(real.hardware->joints.size() == 2);
  CHECK(real.hardware->joints[0].name == "test_left");
  CHECK(real.hardware->joints[0].bus == "can0");
  CHECK(real.hardware->joints[0].motor_id == 1);
  CHECK(real.hardware->joints[0].direction == 1);
  CHECK(real.hardware->joints[0].reduction_ratio == 36.0);
  CHECK(real.hardware->joints[1].name == "test_right");
  CHECK(real.hardware->joints[1].motor_id == 7);
  CHECK(real.hardware->joints[1].direction == -1);
  CHECK(real.hardware->joints[1].encoder_offset == 0.25);

  {
    using irmv::configuration::FaultCoordinate;
    using irmv::configuration::ResolveFaultLocation;
    auto config = real;
    config.joint_names[0] = "waist_yaw_joint";
    config.hardware->joints[0].name = "waist_yaw_motor";
    CHECK(std::string(ResolveFaultLocation(config, 0).Format().data()) ==
          " joint=waist_yaw_joint motor=waist_yaw_motor bus=can0 motor_id=1");
    CHECK(ResolveFaultLocation(config, irmv::protocol::kNoJointIndex)
              .Format()[0] == '\0');
    CHECK(!ResolveFaultLocation(fake, 0).motors[0]);

    auto &pair = config.parallel_bindings.emplace_back();
    pair.name = "pair";
    pair.active_slots = {1, 0};
    const auto logical = ResolveFaultLocation(config, 0);
    CHECK(logical.motors[0] == &config.hardware->joints[1]);
    CHECK(logical.motors[1] == &config.hardware->joints[0]);
    const auto group = ResolveFaultLocation(config, 0, FaultCoordinate::Binding);
    CHECK(group.motors == logical.motors);
    CHECK(!group.joint);
    const auto physical =
        ResolveFaultLocation(config, 0, FaultCoordinate::Actuator);
    CHECK(physical.motors[0] == &config.hardware->joints[0]);
    CHECK(!physical.motors[1]);
    CHECK(!physical.joint);
  }

  // Reordering the model axes and buses is not a redefinition: the mapping is
  // still found by physical actuator name, and the referenced bus by its name.
  {
    Json model = HardwareModel();
    std::swap(model["joints"][0], model["joints"][1]);
    std::swap(model["buses"][0], model["buses"][1]);
    Json instance = RealInstance();
    const TemporaryLayers file(Deployment(), instance, model);
    const auto config = LoadConfig(file.path());
    CHECK(config.joint_names[0] == "test_right");
    CHECK(config.hardware->joints[0].name == "test_right");
    CHECK(config.hardware->joints[0].bus == "can1");
    CHECK(config.hardware->joints[1].name == "test_left");
    CHECK(config.hardware->joints[1].bus == "can0");
  }

  // A calibration change is part of the configuration identity, on either
  // side of the split.
  {
    Json model = HardwareModel();
    model["actuators"]["test_left"]["reduction_ratio"] = 35.0;
    const TemporaryLayers file(Deployment(), RealInstance(), model);
    CHECK(LoadConfig(file.path()).config_id != real.config_id);
  }
  {
    Json instance = RealInstance();
    instance["actuators"]["test_left"]["encoder_offset"] = 0.5;
    const TemporaryLayers file(Deployment(), instance, HardwareModel());
    CHECK(LoadConfig(file.path()).config_id != real.config_id);
  }

  // Omitted gains preserve legacy units. Gain follows the physical motor.
  CHECK(real.hardware->joints[0].current_sense_gain == 20.0);
  {
    Json model = HardwareModel();
    auto &gain = model["actuators"]["test_left"]["current_sense_gain"];
    gain = 20;
    const TemporaryLayers legacy(Deployment(), RealInstance(), model);
    CHECK(LoadConfig(legacy.path()).config_id == real.config_id);
    gain = 40;
    const TemporaryLayers mixed(Deployment(), RealInstance(), model);
    const auto config = LoadConfig(mixed.path());
    CHECK(config.config_id != real.config_id);
    CHECK(config.hardware->joints[0].current_sense_gain == 40.0);
    CHECK(config.hardware->joints[1].current_sense_gain == 20.0);
    for (const auto bad : {0.0, 20.5, 80.0}) {
      gain = bad;
      CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                     "robot_model.actuators.test_left.current_sense_gain"));
    }
  }

  // Profiles resolve before hashing. Overrides stay local to one motor.
  {
    Json model = HardwareModel();
    auto &profile = model["motor_profiles"]["test"];
    profile = {{"torque_constant", 0.1}, {"current_sense_gain", 40},
               {"torque_slew_rate_nm_s", 100}};
    auto &left = model["actuators"]["test_left"];
    left.erase("torque_constant");
    left["motor_profile"] = "test";
    auto &right = model["actuators"]["test_right"];
    right["motor_profile"] = "test";
    right["torque_slew_rate_nm_s"] = 200;
    const TemporaryLayers file(Deployment(), RealInstance(), model);
    const auto config = LoadConfig(file.path());
    const auto &motors = config.hardware->joints;
    CHECK(motors[0].torque_constant == 0.1);
    CHECK(motors[1].torque_constant == 0.13);
    CHECK(motors[0].current_sense_gain == 40);
    CHECK(motors[0].torque_slew_rate_nm_s == 100);
    CHECK(motors[1].torque_slew_rate_nm_s == 200);
    Json flat = HardwareModel();
    for (auto &[name, motor] : flat["actuators"].items()) {
      motor["current_sense_gain"] = 40;
      motor["torque_slew_rate_nm_s"] = name == "test_left" ? 100 : 200;
    }
    const TemporaryLayers inline_file(Deployment(), RealInstance(), flat);
    CHECK(LoadConfig(inline_file.path()).config_id == config.config_id);
    profile["torque_slew_rate_nm_s"] = 150;
    const TemporaryLayers changed(Deployment(), RealInstance(), model);
    CHECK(LoadConfig(changed.path()).config_id != config.config_id);
    profile["torque_slew_rate_nm_s"] = 0;
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.motor_profiles.test.torque_slew_rate_nm_s"));
    profile["torque_slew_rate_nm_s"] = 100;
    left["motor_profile"] = "unknown";
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.motor_profile"));
    left["motor_profile"] = "test";
    left["torque_slew_rate_nm_s"] = -1;
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.torque_slew_rate_nm_s"));
  }

  // Conditionally required fields and cross-field facts.
  {
    Json model = HardwareModel();
    model["actuators"]["test_left"].erase("bus");
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.bus"));
  }
  {
    Json model = HardwareModel();
    model["actuators"]["test_left"].erase("torque_constant");
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.torque_constant"));
  }
  {
    Json model = HardwareModel();
    model.erase("buses");
    CHECK(ThrowsAt(Deployment(), RealInstance(), model, "robot_model.buses"));
  }
  {
    Json instance = RealInstance();
    instance.erase("buses");
    CHECK(ThrowsAt(Deployment(), instance, HardwareModel(),
                   "robot_instance.buses"));
  }
  {
    Json model = HardwareModel();
    model["actuators"]["test_right"]["motor_id"] = 1;
    model["actuators"]["test_right"]["bus"] = "can0";
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_right.motor_id"));
  }
  {
    Json model = HardwareModel();
    model["actuators"]["test_left"]["bus"] = "can9";
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.bus"));
  }
  {
    Json model = HardwareModel();
    model["actuators"]["test_left"]["direction"] = 0;
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.direction"));
  }
  {
    Json model = HardwareModel();
    model["actuators"]["test_left"]["reduction_ratio"] = 0.0;
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.reduction_ratio"));
  }
  {
    Json model = HardwareModel();
    model["actuators"]["test_left"]["reduction_ratio"] = -36.0;
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.reduction_ratio"));
  }
  {
    Json model = HardwareModel();
    model["actuators"]["test_left"]["torque_constant"] = 0.0;
    CHECK(ThrowsAt(Deployment(), RealInstance(), model,
                   "robot_model.actuators.test_left.torque_constant"));
  }
  {
    Json instance = RealInstance();
    instance["actuators"]["test_left"]["encoder_offset"] =
        std::numeric_limits<double>::quiet_NaN();
    CHECK(ThrowsAt(Deployment(), instance, HardwareModel(),
                   "robot_instance.actuators.test_left.encoder_offset"));
  }
  {
    Json instance = RealInstance();
    instance["buses"]["can0"]["channel"] = 2;
    CHECK(ThrowsAt(Deployment(), instance, HardwareModel(),
                   "robot_instance.buses.can0.channel"));
  }
  {
    Json instance = RealInstance();
    instance["buses"]["can1"]["channel"] = 0;
    CHECK(Rejected(Deployment(), instance, HardwareModel()));
  }
  {
    // Wiring and calibration are meaningless outside the Real backend.
    CHECK(Rejected(Deployment(), FakeInstance(), HardwareModel()));
  }
  {
    Json instance = FakeInstance();
    instance["actuators"] = {{"test_left", {{"encoder_offset", 0.0}}},
                             {"test_right", {{"encoder_offset", 0.25}}}};
    CHECK(Rejected(Deployment(), instance, HardwareModel()));
  }
  {
    Json instance = RealInstance();
    instance["backend"] = "other";
    CHECK(ThrowsAt(Deployment(), instance, HardwareModel(),
                   "robot_instance.backend"));
  }
  {
    Json instance = RealInstance();
    instance["backend"] = "fake";
    CHECK(Rejected(Deployment(), instance, HardwareModel()));
  }
  {
    Json imu = Deployment();
    imu["runtime"]["imu_required"] = true;
    CHECK(Rejected(imu, RealInstance(), HardwareModel()));
  }
  {
    Json imu = Deployment();
    imu["runtime"]["imu_required"] = true;
    Json model = HardwareModel();
    model["imu"] = {{"baudrate", 921600}};
    Json instance = RealInstance();
    instance["imu"] = {
        {"hardware_id", "USB VID:PID=0483:5740 SNR=399037573137"}};
    const TemporaryLayers imu_file(imu, instance, model);
    const auto config = LoadConfig(imu_file.path());
    CHECK(config.hardware->imu.has_value());
    CHECK(config.hardware->imu->baudrate == 921600);
    CHECK(config.hardware->imu->hardware_id ==
          "USB VID:PID=0483:5740 SNR=399037573137");
  }
  {
    // Only the full Linux USB selector syntax is accepted. Device selection
    // itself still depends on the pinned driver's matching behavior.
    Json imu = Deployment();
    imu["runtime"]["imu_required"] = true;
    Json model = HardwareModel();
    model["imu"] = {{"baudrate", 921600}};
    Json instance = RealInstance();
    for (const char *selector : {
             "yis-0",
             "VID:PID=0483:5740 SNR=399037573137",
             "USB VID:PID=xyz SNR=399037573137",
             "USB VID:PID=0483:5740 SNR=",
             "USB VID:PID=0483:5740 SNR=399037573137 SNR=other",
             "USB VID:PID=0483:5740 SNR=\t399037573137",
         }) {
      instance["imu"] = {{"hardware_id", selector}};
      CHECK(ThrowsAt(imu, instance, model, "robot_instance.imu.hardware_id"));
    }
  }
  {
    Json model = HardwareModel();
    model["imu"] = {{"baudrate", 921600}};
    CHECK(ThrowsAt(Deployment(), RealInstance(), model, "robot_instance.imu"));
  }
  {
    Json instance = RealInstance();
    instance["imu"] = {
        {"hardware_id", "USB VID:PID=0483:5740 SNR=399037573137"}};
    CHECK(ThrowsAt(Deployment(), instance, HardwareModel(), "robot_model.imu"));
  }

  // The model owns the physical bounds; a deployment may only tighten them.
  {
    Json deployment = Deployment();
    deployment["joint_position_limits"] = {
        {"test_left", {{"min", -1}, {"max", 1}}}};
    const TemporaryLayers file(deployment, FakeInstance(), Model());
    const auto config = LoadConfig(file.path());
    CHECK(config.position_min[0] == -1.0);
    CHECK(config.position_max[0] == 1.0);
    CHECK(config.position_min[1] == -2.0);
    CHECK(config.position_max[1] == 2.0);
  }
  {
    Json deployment = Deployment();
    deployment["joint_position_limits"] = {
        {"test_left", {{"min", -2}, {"max", 3}}}};
    CHECK(ThrowsAt(deployment, FakeInstance(), Model(),
                   "joint_position_limits.test_left"));
  }
  {
    Json deployment = Deployment();
    deployment["runtime"]["safety"]["joint_velocity_limits"]["test_left"] = 11;
    CHECK(ThrowsAt(deployment, FakeInstance(), Model(),
                   "runtime.safety.joint_velocity_limits.test_left"));
  }
  {
    Json deployment = Deployment();
    deployment["runtime"]["safety"]["torque_limits"]["test_right"] = 21;
    CHECK(ThrowsAt(deployment, FakeInstance(), Model(),
                   "runtime.safety.torque_limits.test_right"));
  }
  // A model change is part of the configuration identity even when the run and
  // the instance are untouched.
  {
    const TemporaryLayers baseline(Deployment(), FakeInstance(), Model());
    const auto baseline_id = LoadConfig(baseline.path()).config_id;
    Json model = Model();
    model["joints"][0]["torque_limit"] = 26;
    const TemporaryLayers file(Deployment(), FakeInstance(), model);
    CHECK(LoadConfig(file.path()).config_id != baseline_id);
  }
  {
    Json model = Model();
    model["joints"][0]["name"] = "duplicate";
    model["joints"][1]["name"] = "duplicate";
    CHECK(ThrowsAt(Deployment(), FakeInstance(), model, "robot_model.joints"));
  }
  {
    Json model = Model();
    model["joints"][0]["position_min"] = 3;
    CHECK(ThrowsAt(Deployment(), FakeInstance(), model, "robot_model.joints"));
  }
  // The old single-file shape is refused rather than silently ignored.
  {
    Json deployment = Deployment();
    deployment["robot"] = {{"joints", Json::array()}};
    CHECK(ThrowsAt(deployment, FakeInstance(), Model(), "robot"));
  }
  return 0;
}
