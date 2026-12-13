#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "irmv/configuration/config.hpp"
#include "support/check.hpp"

using irmv::configuration::ConfigError;
using irmv::configuration::LoadConfig;
using irmv::configuration::ParallelControlSpace;
using Json = nlohmann::json;
namespace fs = std::filesystem;

namespace {

Json JointMap(const std::vector<std::string> &names, double value) {
  Json mapping = Json::object();
  for (const std::string &name : names) mapping[name] = value;
  return mapping;
}

Json JointRecord(const std::string &name, double minimum, double maximum,
                 double velocity, double torque) {
  return {{"name", name},
          {"position_min", minimum},
          {"position_max", maximum},
          {"velocity_limit", velocity},
          {"torque_limit", torque}};
}

Json ActuatorRecord(const std::string &bus, std::uint32_t motor_id) {
  return {
      {"bus", bus},           {"motor_id", motor_id}, {"direction", 1},
      {"reduction_ratio", 1}, {"torque_constant", 1}, {"position_min", -0.6},
      {"position_max", 0.6},  {"velocity_limit", 10}, {"torque_limit", 20}};
}

Json Rods() {
  Json rods = Json::array();
  for (const auto y : {-0.02, 0.02}) {
    rods.push_back({{"pivot", {0.03, y, 0.15}},
                    {"crank_cos", {0.01, 0, 0}},
                    {"crank_sin", {0, 0, 0.01}},
                    {"foot_attachment", {0.04, y, 0}},
                    {"length", 0.15},
                    {"branch", 1}});
  }
  return rods;
}

Json Binding(const std::string &name, const Json &actuators,
             const Json &logical) {
  return {{"name", name},
          {"actuators", actuators},
          {"logical_joints", logical},
          {"mechanism", "two_rod_ankle"},
          {"geometry",
           {{"rods", Rods()}, {"roll_origin", {0, 0, 0}}, {"seed", {0, 0}}}}};
}

Json RunFor(const std::vector<std::string> &active, double gain = 2.0,
            double torque = 20.0) {
  return {{"schema_version", 1},
          {"robot_instance", "instance.json"},
          {"runtime",
           {{"control_hz", 500},
            {"damping", {{"kd", JointMap(active, gain)}}},
            {"safety",
             {{"joint_velocity_limits", JointMap(active, 10.0)},
              {"torque_limits", JointMap(active, torque)},
              {"target_velocity_limits", JointMap(active, 10.0)},
              {"command_limits",
               {{"kp", JointMap(active, 10.0)},
                {"kd", JointMap(active, 10.0)},
                {"tau_ff", JointMap(active, 5.0)}}},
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
              {"minimum_frequency_hz", 400.0}}},
            {"recovery",
             {{"healthy_window_us", 100000}, {"minimum_frequency_hz", 400.0}}},
            {"imu_required", false},
            {"continuity",
             {{"position_delta", JointMap(active, 0.1)},
              {"velocity_delta", JointMap(active, 0.5)},
              {"torque_delta", JointMap(active, 5.0)}}},
            {"state_window_capacity", 1024}}},
          {"telemetry",
           {{"level", "INFO"},
            {"directory", "logs"},
            {"rotate_bytes", 1048576},
            {"retained_files", 3},
            {"queue_capacity", 1024}}},
          {"dds", {{"domain", 1}, {"interface", "lo"}}}};
}

}  // namespace

int main() {
  char directory[] = "/tmp/irmv-robot-layers-XXXXXX";
  CHECK(::mkdtemp(directory));
  const fs::path root(directory);
  struct Cleanup {
    fs::path path;
    ~Cleanup() { fs::remove_all(path); }
  } cleanup{root};
  const auto write = [&](const char *file, const Json &value) {
    std::ofstream out(root / file);
    out << value;
    if (!out) throw std::runtime_error("could not write test fixture");
  };
  const auto rejects = [&] {
    try {
      (void)LoadConfig(root / "run.json");
      return false;
    } catch (const ConfigError &) {
      return true;
    }
  };

  // An ordinary Fake deployment keeps its old identity and narrowing behavior:
  // no parallel key, no rewritten model, no digest churn from a renamed or
  // moved layer.
  Json instance = {{"schema_version", 1},
                   {"robot_model", "model.json"},
                   {"backend", "fake"}};
  Json model = {
      {"schema_version", 1},
      {"model_id", "test"},
      {"revision", "1"},
      {"units", {{"position", "rad"}, {"velocity", "rad_s"}, {"torque", "Nm"}}},
      {"joints", Json::array()}};
  for (const auto *name : {"test_left", "test_right"}) {
    model["joints"].push_back(JointRecord(name, -3, 3, 12, 25));
  }
  std::vector<std::string> ordinary = {"test_left", "test_right"};
  Json run = RunFor(ordinary);
  run["joint_position_limits"] = {{"test_left", {{"min", -1}, {"max", 1}}}};
  write("instance.json", instance);
  write("model.json", model);
  write("run.json", run);
  const auto config = LoadConfig(root / "run.json");
  CHECK(config.position_min[0] == -1);
  CHECK(config.position_min[1] == -3);
  CHECK(config.parallel_bindings.empty());
  CHECK(config.logical_joint_names == ordinary);
  fs::rename(root / "model.json", root / "moved.json");
  instance["robot_model"] = "moved.json";
  write("instance.json", instance);
  CHECK(LoadConfig(root / "run.json").config_id == config.config_id);
  model["joints"][0]["position_min"] = -3.0;
  write("moved.json", model);
  CHECK(LoadConfig(root / "run.json").config_id == config.config_id);
  fs::create_directory(root / "link");
  fs::create_symlink("../instance.json", root / "link/unit.json");
  fs::create_symlink("../run.json", root / "link/profile.json");
  run["robot_instance"] = "link/unit.json";
  write("run.json", run);
  CHECK(LoadConfig(root / "link/profile.json").config_id == config.config_id);
  model["joints"][0]["torque_limit"] = 26;
  write("moved.json", model);
  CHECK(LoadConfig(root / "run.json").config_id != config.config_id);
  run["joint_position_limits"]["test_left"]["max"] = 4;
  write("run.json", run);
  CHECK(rejects());
  run.erase("joint_position_limits");
  run["robot"] = Json::object();
  write("run.json", run);
  CHECK(rejects());

  // A Real unit with two named bindings. The model's logical order interleaves
  // the bindings, each binding names its sides in the opposite order, and the
  // motors sit on buses in reverse order. The active layout must follow the
  // named binding sides, never array adjacency.
  run.erase("robot");
  Json real_model = {
      {"schema_version", 1},
      {"model_id", "parallel-demo"},
      {"revision", "1"},
      {"units", {{"position", "rad"}, {"velocity", "rad_s"}, {"torque", "Nm"}}},
      {"joints", Json::array({JointRecord("hip_pitch", -1, 1, 10, 20),
                              JointRecord("ankle_pitch", -0.4, 0.4, 10, 20),
                              JointRecord("hip_yaw", -1, 1, 10, 20),
                              JointRecord("ankle_roll", -0.3, 0.3, 10, 20)})},
      {"buses", Json::array({{{"name", "can0"},
                              {"device_type", 41},
                              {"arbitration_bps", 1000000},
                              {"data_bps", 5000000},
                              {"iso_mode", true},
                              {"resistance_enabled", false}},
                             {{"name", "can1"},
                              {"device_type", 41},
                              {"arbitration_bps", 1000000},
                              {"data_bps", 5000000},
                              {"iso_mode", false},
                              {"resistance_enabled", false}}})},
      {"actuators",
       {{"motor_a", ActuatorRecord("can1", 7)},
        {"motor_b", ActuatorRecord("can0", 1)},
        {"motor_c", ActuatorRecord("can1", 8)},
        {"motor_d", ActuatorRecord("can0", 2)}}},
      {"parallel_bindings",
       Json::array({Binding("ankle", {"motor_a", "motor_b"},
                            {"ankle_roll", "ankle_pitch"}),
                    Binding("hip", {"motor_c", "motor_d"},
                            {"hip_yaw", "hip_pitch"})})}};
  Json real_instance = {{"schema_version", 1},
                        {"robot_model", "model.json"},
                        {"backend", "real"},
                        {"buses",
                         {{"can0", {{"device_index", 0}, {"channel", 0}}},
                          {"can1", {{"device_index", 1}, {"channel", 1}}}}},
                        {"actuators",
                         {{"motor_a", {{"encoder_offset", 0.0}}},
                          {"motor_b", {{"encoder_offset", 0.1}}},
                          {"motor_c", {{"encoder_offset", 0.2}}},
                          {"motor_d", {{"encoder_offset", 0.3}}}}}};
  // Active names, model order: hip_pitch, ankle_pitch, hip_yaw, ankle_roll.
  // The ankle is direct motor and the hip stays logical.
  const std::vector<std::string> mixed = {"hip_pitch", "motor_b", "hip_yaw",
                                          "motor_a"};
  Json mixed_run = RunFor(mixed);
  mixed_run["parallel_control_space"] = {{"ankle", "direct_motor"},
                                         {"hip", "logical_joint"}};
  mixed_run["parallel_feedback_skew_us"] = {{"ankle", 1000}, {"hip", 1000}};
  write("instance.json", real_instance);
  write("model.json", real_model);
  write("run.json", mixed_run);
  const auto binding_config = LoadConfig(root / "run.json");
  CHECK(
      binding_config.joint_names ==
      std::vector<std::string>({"hip_pitch", "motor_b", "hip_yaw", "motor_a"}));
  // The model's own logical layout stays available independently of the
  // active names.
  CHECK(binding_config.logical_joint_names ==
        std::vector<std::string>(
            {"hip_pitch", "ankle_pitch", "hip_yaw", "ankle_roll"}));
  CHECK(binding_config.parallel_bindings.size() == 2);
  const auto &ankle = binding_config.parallel_bindings[0];
  const auto &hip = binding_config.parallel_bindings[1];
  CHECK(ankle.name == "ankle");
  CHECK(ankle.control_space == ParallelControlSpace::DirectMotor);
  CHECK(ankle.active_slots[0] == 3);
  CHECK(ankle.active_slots[1] == 1);
  CHECK(ankle.actuator_names[0] == "motor_a");
  CHECK(ankle.logical_joint_names[1] == "ankle_pitch");
  CHECK(hip.control_space == ParallelControlSpace::LogicalJoint);
  CHECK(hip.active_slots[0] == 2);
  CHECK(hip.active_slots[1] == 0);
  // Direct motor slots carry the motor's own limits; the logical slot a
  // joint's.
  CHECK(binding_config.position_min[1] == -0.6);
  CHECK(binding_config.position_max[3] == 0.6);
  CHECK(binding_config.position_min[0] == -1.0);
  // The driver sees the motors in active slot order.
  CHECK(binding_config.hardware->joints[0].name == "motor_d");
  CHECK(binding_config.hardware->joints[1].name == "motor_b");
  CHECK(binding_config.hardware->joints[2].name == "motor_c");
  CHECK(binding_config.hardware->joints[3].name == "motor_a");
  CHECK(binding_config.hardware->joints[1].encoder_offset == 0.1);

  const auto logical_run = [&] {
    Json candidate =
        RunFor({"hip_pitch", "ankle_pitch", "hip_yaw", "ankle_roll"});
    candidate["parallel_control_space"] = {{"ankle", "logical_joint"},
                                           {"hip", "logical_joint"}};
    candidate["parallel_feedback_skew_us"] = {{"ankle", 1000}, {"hip", 1000}};
    return candidate;
  };
  run = logical_run();
  write("run.json", run);
  const auto logical_config = LoadConfig(root / "run.json");
  CHECK(logical_config.joint_names ==
        std::vector<std::string>(
            {"hip_pitch", "ankle_pitch", "hip_yaw", "ankle_roll"}));
  CHECK(logical_config.logical_joint_names == logical_config.joint_names);
  CHECK(logical_config.parallel_bindings[0].control_space ==
        ParallelControlSpace::LogicalJoint);
  CHECK(logical_config.parallel_bindings[0].active_slots[0] == 3);
  CHECK(logical_config.parallel_bindings[0].active_slots[1] == 1);
  CHECK(logical_config.config_id != binding_config.config_id);
  CHECK(logical_config.layout_id != binding_config.layout_id);

  // Timing is part of the effective identity; an unused or reordered profile is
  // not. The exact selection map, not array order, finds the profile.
  run = logical_run();
  run["parallel_feedback_skew_us"]["ankle"] = 2000;
  write("run.json", run);
  CHECK(LoadConfig(root / "run.json").config_id != logical_config.config_id);
  run = logical_run();
  Json profiles = Json::array();
  const Json direct_selection = {{"hip", "logical_joint"},
                                 {"ankle", "direct_motor"}};
  const Json direct_runtime = {
      {"damping", {{"kd", JointMap(mixed, 7.0)}}},
      {"safety",
       {{"joint_velocity_limits", JointMap(mixed, 10.0)},
        {"torque_limits", JointMap(mixed, 20.0)},
        {"target_velocity_limits", JointMap(mixed, 10.0)},
        {"command_limits",
         {{"kp", JointMap(mixed, 10.0)},
          {"kd", JointMap(mixed, 10.0)},
          {"tau_ff", JointMap(mixed, 5.0)}}},
        {"timeouts",
         {{"command_us", 100000},
          {"source_state_us", 150000},
          {"feedback_us", 20000},
          {"imu_us", 20000},
          {"supervisor_us", 300000}}}}},
      {"continuity",
       {{"position_delta", JointMap(mixed, 0.1)},
        {"velocity_delta", JointMap(mixed, 0.5)},
        {"torque_delta", JointMap(mixed, 5.0)}}}};
  const Json direct_overrides = {
      {"joint_position_limits", {{"motor_a", {{"min", -0.5}, {"max", 0.5}}}}},
      {"runtime", direct_runtime}};
  profiles.push_back(
      {{"selection", direct_selection}, {"overrides", direct_overrides}});
  // A never-selected profile must not change the effective identity.
  const Json unused_selection = {{"hip", "direct_motor"},
                                 {"ankle", "direct_motor"}};
  const Json unused_overrides = {
      {"runtime", {{"damping", {{"kd", JointMap(mixed, 99.0)}}}}}};
  profiles.push_back(
      {{"selection", unused_selection}, {"overrides", unused_overrides}});
  run["parallel_control_space"] = {{"ankle", "direct_motor"},
                                   {"hip", "logical_joint"}};
  run["parallel_control_profiles"] = profiles;
  write("run.json", run);
  const auto profiled = LoadConfig(root / "run.json");
  // The profile's narrower motor bound is part of the effective identity.
  CHECK(profiled.config_id != binding_config.config_id);
  CHECK(profiled.damping_kd[0] == 7.0);
  CHECK(profiled.position_min[3] == -0.5);
  // Reordering the same unused profile cannot change the digest: the matching
  // profile is still found by its selection map, not its array position.
  std::swap(profiles[0], profiles[1]);
  run["parallel_control_profiles"] = profiles;
  write("run.json", run);
  CHECK(LoadConfig(root / "run.json").config_id == profiled.config_id);

  // A direct selection with no matching profile is refused; so is a duplicated
  // selection map.
  run = mixed_run;
  run["parallel_control_profiles"] = Json::array(
      {{{"selection", {{"ankle", "logical_joint"}, {"hip", "logical_joint"}}},
        {"overrides", Json::object()}}});
  write("run.json", run);
  CHECK(rejects());
  Json duplicate = profiles;
  duplicate.push_back(duplicate[0]);
  run = mixed_run;
  run["parallel_control_profiles"] = duplicate;
  write("run.json", run);
  CHECK(rejects());

  // Every declared profile's selection must name exactly the model's bindings,
  // even when that profile can never be selected.
  const Json matching_profile = {
      {"selection", {{"ankle", "direct_motor"}, {"hip", "logical_joint"}}},
      {"overrides", Json::object()}};
  run = mixed_run;
  run["parallel_control_profiles"] = Json::array(
      {matching_profile,
       {{"selection", {{"ankle", "direct_motor"}, {"typo", "logical_joint"}}},
        {"overrides", Json::object()}}});
  write("run.json", run);
  CHECK(rejects());
  run = mixed_run;
  run["parallel_control_profiles"] =
      Json::array({matching_profile,
                   {{"selection", {{"ankle", "direct_motor"}}},
                    {"overrides", Json::object()}}});
  write("run.json", run);
  CHECK(rejects());

  // Ownership and calibration are exact.
  Json broken = real_model;
  broken["parallel_bindings"][1]["actuators"][0] = "motor_a";
  write("model.json", broken);
  write("run.json", mixed_run);
  CHECK(rejects());
  write("model.json", real_model);
  Json missing_offset = real_instance;
  missing_offset["actuators"].erase("motor_c");
  write("instance.json", missing_offset);
  CHECK(rejects());
  write("instance.json", real_instance);
  Json no_skew = mixed_run;
  no_skew.erase("parallel_feedback_skew_us");
  write("run.json", no_skew);
  CHECK(rejects());
  Json extra_skew = mixed_run;
  extra_skew["parallel_feedback_skew_us"]["extra"] = 1000;
  write("run.json", extra_skew);
  CHECK(rejects());
  Json missing_selection = mixed_run;
  missing_selection.erase("parallel_control_space");
  write("run.json", missing_selection);
  CHECK(rejects());

  // Fake has no engine-side model facts; a timing map without bindings is
  // illegal for every non-Real backend.
  write("model.json", real_model);
  Json fake_instance = {{"schema_version", 1},
                        {"robot_model", "model.json"},
                        {"backend", "fake"}};
  write("instance.json", fake_instance);
  write("run.json", mixed_run);
  CHECK(rejects());
  Json fake_model = model;
  fake_model.erase("parallel_bindings");
  fake_model.erase("buses");
  fake_model.erase("actuators");
  write("model.json", fake_model);
  write("instance.json", instance);
  Json fake_skew = RunFor(ordinary);
  fake_skew["parallel_feedback_skew_us"] = {{"ankle", 1000}};
  write("run.json", fake_skew);
  try {
    static_cast<void>(LoadConfig(root / "run.json"));
    CHECK(false);
  } catch (const ConfigError &error) {
    CHECK(error.field_path() == "parallel_feedback_skew_us");
  }
  // An explicit empty skew map is still a Real-only setting on a non-Real run.
  Json empty_skew = RunFor(ordinary);
  empty_skew["parallel_feedback_skew_us"] = Json::object();
  write("run.json", empty_skew);
  try {
    static_cast<void>(LoadConfig(root / "run.json"));
    CHECK(false);
  } catch (const ConfigError &error) {
    CHECK(error.field_path() == "parallel_feedback_skew_us");
  }
  // An empty control-space map stays legal when the model has no bindings.
  Json empty_space = RunFor(ordinary);
  empty_space["parallel_control_space"] = Json::object();
  write("run.json", empty_space);
  CHECK(LoadConfig(root / "run.json").logical_joint_names == ordinary);

  // Sim shares the model's logical bindings and motor records without Real
  // device/offset calibration. The engine mapping and spawn stance stay in
  // native logical order while the policy layout exposes motor names.
  Json sim_instance = {{"schema_version", 1},
                       {"robot_model", "model.json"},
                       {"backend", "sim"},
                       {"simulation", "simulation.json"}};
  Json sim_run = mixed_run;
  sim_run.erase("parallel_feedback_skew_us");
  Json sim_document = {
      {"schema_version", 1},
      {"socket_directory", (root / "run").string()},
      {"engine", "mujoco_warp"},
      {"engine_sha256", std::string(64, 'e')},
      {"model_path", "robot.xml"},
      {"asset_sha256", std::string(64, 'a')},
      {"physics_dt_us", 1000},
      {"base_body", "base"},
      {"imu_site", "imu"},
      {"weld_name", "support"},
      {"initial_base_position", {0, 0, 1}},
      {"initial_base_quaternion", {1, 0, 0, 0}},
      {"initial_joint_position",
       {{"hip_pitch", 0.0},
        {"ankle_pitch", 0.1},
        {"hip_yaw", 0.0},
        {"ankle_roll", -0.1}}},
      // The converter names each MJCF actuator after its logical joint; the
      // physical motor name is a model-layer fact, not an engine name.
      {"joint_mapping",
       {{"hip_pitch", {{"joint", "hip_pitch"}, {"actuator", "hip_pitch"}}},
        {"ankle_pitch",
         {{"joint", "ankle_pitch"}, {"actuator", "ankle_pitch"}}},
        {"hip_yaw", {{"joint", "hip_yaw"}, {"actuator", "hip_yaw"}}},
        {"ankle_roll", {{"joint", "ankle_roll"}, {"actuator", "ankle_roll"}}}}},
      {"parallel_channels",
       {{"ankle",
         {{"feedback", {"logical_joint"}}, {"torque", "logical_joint"}}},
        {"hip",
         {{"feedback", {"logical_joint"}}, {"torque", "logical_joint"}}}}}};
  write("model.json", real_model);
  write("instance.json", sim_instance);
  write("run.json", sim_run);
  write("simulation.json", sim_document);
  const auto sim_config = LoadConfig(root / "run.json");
  {
    Json unit = real_instance;
    unit.erase("backend");
    write("instance.json", unit);
    write("run.json", mixed_run);
    CHECK(LoadConfig(root / "run.json").backend == "real");
    irmv::configuration::ConfigOverrides opts;
    opts.simulation_path = root / "simulation.json";
    const auto simulated = LoadConfig(root / "run.json", opts);
    CHECK(simulated.backend == "sim");
    CHECK(simulated.config_id == sim_config.config_id);
    unit["buses"] = false;
    unit["imu"] = "unavailable";
    unit["actuators"] = nullptr;
    unit["future_hardware"] = 42;
    write("instance.json", unit);
    CHECK(LoadConfig(root / "run.json", opts).config_id == simulated.config_id);
    write("instance.json", sim_instance);
    write("run.json", sim_run);
  }
  CHECK(
      sim_config.joint_names ==
      std::vector<std::string>({"hip_pitch", "motor_b", "hip_yaw", "motor_a"}));
  CHECK(sim_config.logical_joint_names ==
        std::vector<std::string>(
            {"hip_pitch", "ankle_pitch", "hip_yaw", "ankle_roll"}));
  CHECK(sim_config.parallel_bindings.size() == 2);
  CHECK(sim_config.simulation.has_value());
  CHECK(sim_config.simulation->joint_mapping.size() == 4);
  CHECK(sim_config.simulation->joint_mapping[0].joint == "hip_pitch");
  CHECK(sim_config.simulation->joint_mapping[1].joint == "ankle_pitch");
  CHECK(sim_config.simulation->joint_mapping[3].joint == "ankle_roll");
  CHECK(sim_config.simulation->parallel_channels.size() == 2);
  CHECK((sim_config.simulation->parallel_channels[0].logical_feedback_slots ==
         std::optional<std::array<std::size_t, 2>>({3, 1})));
  CHECK((sim_config.simulation->parallel_channels[0].torque_slots ==
         std::array<std::size_t, 2>({3, 1})));
  CHECK((sim_config.parallel_bindings[0].logical_torque_limit ==
         std::array<double, 2>({20.0, 20.0})));
  // Native stance remains logical even when the active layout is motors.
  CHECK(sim_config.simulation->initial_joint_position[1] == 0.1);
  // A mapping keyed by the active motor names is refused: engine layout is
  // logical, not policy layout.
  Json motor_keyed = sim_document;
  motor_keyed["joint_mapping"] = {
      {"hip_pitch", {{"joint", "hip_pitch"}, {"actuator", "motor_d"}}},
      {"motor_b", {{"joint", "ankle_pitch"}, {"actuator", "motor_b"}}},
      {"hip_yaw", {{"joint", "hip_yaw"}, {"actuator", "motor_c"}}},
      {"motor_a", {{"joint", "ankle_roll"}, {"actuator", "motor_a"}}}};
  write("simulation.json", motor_keyed);
  CHECK(rejects());
  // A Sim run may carry the Real receive-stamp skew: it is dropped before
  // validation and leaves the effective identity unchanged. Sim must still
  // declare its native channels.
  write("simulation.json", sim_document);
  Json sim_skew = sim_run;
  sim_skew["parallel_feedback_skew_us"] = {{"ankle", 1000}, {"hip", 1000}};
  write("run.json", sim_skew);
  CHECK(LoadConfig(root / "run.json").config_id == sim_config.config_id);
  write("run.json", sim_run);
  Json no_channels = sim_document;
  no_channels.erase("parallel_channels");
  write("simulation.json", no_channels);
  CHECK(rejects());
  // A conversion whose destination native feedback is not declared can never
  // satisfy a nonzero write and is refused at startup.
  Json missing_logical_destination = sim_document;
  missing_logical_destination["parallel_channels"]["ankle"]["feedback"] = {
      "actuator"};
  write("simulation.json", missing_logical_destination);
  CHECK(rejects());
  Json missing_actuator_destination = sim_document;
  missing_actuator_destination["parallel_channels"]["hip"]["torque"] =
      "actuator";
  write("simulation.json", missing_actuator_destination);
  CHECK(rejects());
  write("simulation.json", sim_document);
  // An adapter that supplies both sides may advertise both; Sim never infers
  // one from the other here.
  Json both_channels = sim_document;
  both_channels["parallel_channels"]["ankle"]["feedback"] = {"logical_joint",
                                                             "actuator"};
  write("simulation.json", both_channels);
  const auto both_config = LoadConfig(root / "run.json");
  CHECK(both_config.simulation->parallel_channels[0]
            .actuator_feedback_slots.has_value());

  // An ordinary one-to-one actuator must not carry the bound-motor limits; the
  // loader once accepted them and then ignored the configured bound.
  Json plain_model = {
      {"schema_version", 1},
      {"model_id", "plain-real"},
      {"revision", "1"},
      {"units", {{"position", "rad"}, {"velocity", "rad_s"}, {"torque", "Nm"}}},
      {"joints", Json::array({JointRecord("test_left", -1, 1, 10, 20)})},
      {"buses", Json::array({{{"name", "can0"},
                              {"device_type", 41},
                              {"arbitration_bps", 1000000},
                              {"data_bps", 5000000},
                              {"iso_mode", true},
                              {"resistance_enabled", false}}})},
      {"actuators", {{"test_left", ActuatorRecord("can0", 1)}}}};
  Json plain_instance = {
      {"schema_version", 1},
      {"robot_model", "model.json"},
      {"backend", "real"},
      {"buses", {{"can0", {{"device_index", 0}, {"channel", 0}}}}},
      {"actuators", {{"test_left", {{"encoder_offset", 0.0}}}}}};
  Json plain_run = RunFor({"test_left"});
  Json plain_ok = plain_model;
  for (const char *key :
       {"position_min", "position_max", "velocity_limit", "torque_limit"}) {
    plain_ok["actuators"]["test_left"].erase(key);
  }
  write("model.json", plain_ok);
  write("instance.json", plain_instance);
  write("run.json", plain_run);
  CHECK(LoadConfig(root / "run.json").joint_names ==
        std::vector<std::string>({"test_left"}));
  Json named_model = plain_ok;
  named_model["joints"][0]["actuator"] = "test_motor";
  named_model["actuators"]["test_motor"] = plain_ok["actuators"]["test_left"];
  named_model["actuators"].erase("test_left");
  Json named_instance = plain_instance;
  named_instance["actuators"] = {{"test_motor", {{"encoder_offset", 0.25}}}};
  write("model.json", named_model);
  write("instance.json", named_instance);
  const auto named = LoadConfig(root / "run.json");
  CHECK(named.joint_names == std::vector<std::string>({"test_left"}));
  CHECK(named.hardware->joints[0].name == "test_motor");
  CHECK(named.hardware->joints[0].encoder_offset == 0.25);
  named_model["joints"][0]["actuator"] = "missing_motor";
  write("model.json", named_model);
  CHECK(rejects());
  write("instance.json", plain_instance);
  write("model.json", plain_model);
  CHECK(rejects());

  // The robot description and the IMU link remain model facts, unchanged by
  // the binding schema.
  write("model.json", real_model);
  write("instance.json", real_instance);
  write("run.json", mixed_run);
  real_model["urdf_path"] = "robot.urdf";
  real_model["imu_link"] = "imu_link";
  write("model.json", real_model);
  const auto with_urdf = LoadConfig(root / "run.json");
  CHECK(with_urdf.config_id != binding_config.config_id);
  real_model.erase("imu_link");
  write("model.json", real_model);
  CHECK(rejects());

  // A Sim unit is launched from the same prepared asset as a Real unit, so a
  // full Real document must load: every Real-only field is dropped before
  // validation and stays out of the effective identity. This model is the
  // binding model without the URDF pair.
  Json wired_model = real_model;
  wired_model.erase("urdf_path");
  Json sim_wiring_run = mixed_run;  // carries parallel_feedback_skew_us
  write("model.json", wired_model);
  write("instance.json", sim_instance);
  write("run.json", sim_wiring_run);
  write("simulation.json", sim_document);
  const auto sim_baseline = LoadConfig(root / "run.json");
  CHECK(!sim_baseline.hardware);
  CHECK(sim_baseline.parallel_bindings.size() == 2);
  CHECK(
      sim_baseline.joint_names ==
      std::vector<std::string>({"hip_pitch", "motor_b", "hip_yaw", "motor_a"}));

  // (a) Every Real-only layer field may be present on a Sim document.
  Json full_instance = sim_instance;
  full_instance["buses"] = real_instance["buses"];
  full_instance["actuators"] = real_instance["actuators"];
  full_instance["imu"] = {{"hardware_id", "USB VID:PID=0483:5740 SNR=sim0001"}};
  Json full_model = wired_model;
  full_model["imu"] = {{"baudrate", 921600}};
  write("model.json", full_model);
  write("instance.json", full_instance);
  write("run.json", sim_wiring_run);
  const auto full_sim = LoadConfig(root / "run.json");
  CHECK(full_sim.simulation.has_value());
  CHECK(full_sim.config_id == sim_baseline.config_id);
  const auto full_sim_id = full_sim.config_id;
  // Changing any dropped field cannot change the effective identity.
  full_instance["imu"]["hardware_id"] = "USB VID:PID=0483:5740 SNR=sim0002";
  full_instance["buses"]["can0"]["device_index"] = 3;
  full_instance["actuators"]["motor_a"]["encoder_offset"] = 0.9;
  full_model["imu"]["baudrate"] = 115200;
  Json other_skew = sim_wiring_run;
  other_skew["parallel_feedback_skew_us"]["ankle"] = 4000;
  write("model.json", full_model);
  write("instance.json", full_instance);
  write("run.json", other_skew);
  CHECK(LoadConfig(root / "run.json").config_id == full_sim_id);

  // (b) Unbound actuator records (including null device wiring) are ignored,
  // and a binding-named motor's own wiring is never validated on Sim.
  Json null_model = wired_model;
  null_model["actuators"]["spare_a"] = {
      {"bus", nullptr}, {"motor_id", nullptr}, {"direction", nullptr}};
  null_model["actuators"]["spare_b"] = {{"bus", nullptr},
                                        {"motor_id", nullptr},
                                        {"direction", nullptr},
                                        {"reduction_ratio", nullptr},
                                        {"torque_constant", nullptr}};
  for (const char *key : {"bus", "motor_id", "direction"}) {
    null_model["actuators"]["motor_a"][key] = nullptr;
  }
  write("model.json", null_model);
  write("instance.json", sim_instance);
  write("run.json", sim_wiring_run);
  const auto null_sim = LoadConfig(root / "run.json");
  CHECK(null_sim.parallel_bindings.size() == 2);
  CHECK(null_sim.position_min[1] == -0.6);
  CHECK(null_sim.position_max[3] == 0.6);
  // Ignored wiring and ignored records do not churn the identity.
  CHECK(null_sim.config_id == sim_baseline.config_id);

  // (c) Real still requires and validates the wiring a Sim unit drops. An
  // unbound spare record is not ignored either: Real reads every record.
  write("model.json", wired_model);
  write("instance.json", real_instance);
  write("run.json", mixed_run);
  CHECK(!rejects());
  Json real_missing_bus = wired_model;
  real_missing_bus["actuators"]["motor_a"].erase("bus");
  write("model.json", real_missing_bus);
  CHECK(rejects());
  Json real_bad_direction = wired_model;
  real_bad_direction["actuators"]["motor_a"]["direction"] = 0;
  write("model.json", real_bad_direction);
  CHECK(rejects());
  Json real_null_wiring = wired_model;
  for (const char *key : {"bus", "motor_id", "direction"}) {
    real_null_wiring["actuators"]["motor_a"][key] = nullptr;
  }
  write("model.json", real_null_wiring);
  CHECK(rejects());
  Json real_spare = wired_model;
  real_spare["actuators"]["spare_a"] = {
      {"bus", nullptr}, {"motor_id", nullptr}, {"direction", nullptr}};
  write("model.json", real_spare);
  CHECK(rejects());
  Json real_missing_instance_bus = real_instance;
  real_missing_instance_bus["buses"].erase("can1");
  write("model.json", wired_model);
  write("instance.json", real_missing_instance_bus);
  CHECK(rejects());

  // (d) A binding-named motor must still carry its four limits on Sim.
  Json no_position = wired_model;
  no_position["actuators"]["motor_a"].erase("position_min");
  write("model.json", no_position);
  write("instance.json", sim_instance);
  write("run.json", sim_wiring_run);
  write("simulation.json", sim_document);
  try {
    static_cast<void>(LoadConfig(root / "run.json"));
    CHECK(false);
  } catch (const ConfigError &error) {
    CHECK(error.field_path() == "robot_model.actuators.motor_a");
  }
  Json no_torque = wired_model;
  no_torque["actuators"]["motor_b"].erase("torque_limit");
  write("model.json", no_torque);
  try {
    static_cast<void>(LoadConfig(root / "run.json"));
    CHECK(false);
  } catch (const ConfigError &error) {
    CHECK(error.field_path() == "robot_model.actuators.motor_b.torque_limit");
  }
}
