#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <string>

#include "irmv/configuration/config.hpp"
#include "support/check.hpp"

using irmv::configuration::ConfigError;
using irmv::configuration::LoadConfig;
using Json = nlohmann::json;
namespace fs = std::filesystem;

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
  Json run = Json::parse(std::ifstream("config/fake/run.json"));
  run["robot_instance"] = "instance.json";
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
    model["joints"].push_back({{"name", name},
                               {"position_min", -3},
                               {"position_max", 3},
                               {"velocity_limit", 12},
                               {"torque_limit", 25}});
  }
  run["joint_position_limits"] = {{"test_left", {{"min", -1}, {"max", 1}}}};
  write("instance.json", instance);
  write("model.json", model);
  write("run.json", run);
  const auto config = LoadConfig(root / "run.json");
  CHECK(config.position_min[0] == -1);
  CHECK(config.position_min[1] == -3);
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
  const auto rejects = [&] {
    write("run.json", run);
    try {
      (void)LoadConfig(root / "run.json");
      return false;
    } catch (const ConfigError &) {
      return true;
    }
  };
  run["joint_position_limits"]["test_left"]["max"] = 4;
  CHECK(rejects());
  run.erase("joint_position_limits");
  run["robot"] = Json::object();
  CHECK(rejects());

  // A Real unit resolves its wiring and calibration from the model, and its
  // per-unit device bindings and encoder offsets from the instance. The pair
  // timing the mechanism must agree on lives on the run, keyed by pair name.
  run.erase("robot");
  run["ankle_control_space"] = {{"ankle", "pr"}};
  run["ankle_feedback_skew_us"] = {{"ankle", 1000}};
  instance["backend"] = "real";
  instance["buses"] = {{"can0", {{"device_index", 0}, {"channel", 0}}}};
  instance["actuators"] = Json::object();
  model["buses"] = {{{"name", "can0"},
                     {"device_type", 41},
                     {"arbitration_bps", 1000000},
                     {"data_bps", 5000000},
                     {"iso_mode", true},
                     {"resistance_enabled", false}}};
  model["actuators"] = Json::object();
  int motor_id = 0;
  for (const auto *name : {"motor_a", "motor_b"}) {
    ++motor_id;
    model["actuators"][name] = {{"bus", "can0"},
                                {"motor_id", motor_id},
                                {"direction", 1},
                                {"reduction_ratio", 1},
                                {"torque_constant", 1}};
    instance["actuators"][name] = {{"encoder_offset", 0}};
    auto joint = model["joints"][0];
    joint["name"] = name;
    model["joints"].push_back(std::move(joint));
  }
  Json rods = Json::array();
  for (const auto y : {-0.02, 0.02}) {
    rods.push_back({{"pivot", {0.03, y, 0.15}},
                    {"crank_cos", {0.01, 0, 0}},
                    {"crank_sin", {0, 0, 0.01}},
                    {"foot_attachment", {0.04, y, 0}},
                    {"length", 0.15},
                    {"branch", 1}});
  }
  model["parallel_ankles"] = {
      {{"name", "ankle"},
       {"ab", {"motor_a", "motor_b"}},
       {"pr", {"test_right", "test_left"}},
       {"geometry",
        {{"rods", rods}, {"roll_origin", {0, 0, 0}}, {"seed", {0, 0}}}}}};
  write("instance.json", instance);
  write("moved.json", model);
  write("run.json", run);
  const auto real = LoadConfig(root / "run.json");
  CHECK(real.hardware);
  CHECK(real.joint_names[0] == "test_left");
  CHECK(real.hardware->joints[0].name == "motor_b");
  CHECK(real.hardware->joints[1].name == "motor_a");
  CHECK(real.hardware->parallel_ankles[0].pitch_roll);
  CHECK(real.hardware->parallel_ankles[0].slots[0] == 1);
  CHECK(real.hardware->parallel_ankles[0].slots[1] == 0);
  CHECK(real.hardware->parallel_ankles[0].max_feedback_skew_us == 1000);
  run["ankle_feedback_skew_us"]["ankle"] = 2000;
  write("run.json", run);
  CHECK(LoadConfig(root / "run.json").config_id != real.config_id);
  run["ankle_feedback_skew_us"]["ankle"] = 1000;
  instance["actuators"]["motor_a"]["encoder_offset"] = 0.1;
  write("instance.json", instance);
  CHECK(LoadConfig(root / "run.json").config_id != real.config_id);
  instance["actuators"]["motor_a"]["encoder_offset"] = 0;
  write("instance.json", instance);

  // The pair timing map is required exactly when the model declares pairs.
  run.erase("ankle_feedback_skew_us");
  CHECK(rejects());
  run["ankle_feedback_skew_us"] = {{"ankle", 1000}, {"extra", 1000}};
  CHECK(rejects());
  run["ankle_feedback_skew_us"] = {{"ankle", 1000}};
  run["ankle_feedback_skew_us"]["ankle"] = 0;
  CHECK(rejects());
  run["ankle_feedback_skew_us"]["ankle"] = 1000;
  run.erase("ankle_control_space");
  CHECK(rejects());
  run["ankle_control_space"] = {{"ankle", "pr"}};
  run.erase("ankle_feedback_skew_us");
  run["ankle_feedback_skew_us"] = {{"ankle", 1000}};

  // The robot description and the IMU link are model facts: one declaration
  // serves the Bench view and a Sim launch, and a half pair is refused. The
  // resolved values are part of the configuration identity.
  model["urdf_path"] = "robot.urdf";
  model["imu_link"] = "imu_link";
  write("moved.json", model);
  write("run.json", run);
  const auto with_urdf = LoadConfig(root / "run.json");
  CHECK(with_urdf.config_id != real.config_id);
  model.erase("imu_link");
  write("moved.json", model);
  CHECK(rejects());
  model["imu_link"] = "";
  write("moved.json", model);
  CHECK(rejects());
  model.erase("imu_link");
  model.erase("urdf_path");
  write("moved.json", model);
  CHECK(LoadConfig(root / "run.json").config_id == real.config_id);

  // A Fake run that carries the pair timing map would accept a field with no
  // meaning; the map is tied to the declared pairs.
  Json fake_run = run;
  fake_run.erase("ankle_control_space");
  fake_run.erase("ankle_feedback_skew_us");
  fake_run["ankle_feedback_skew_us"] = {{"ankle", 1000}};
  write("run.json", fake_run);
  Json fake_instance = instance;
  fake_instance["backend"] = "fake";
  fake_instance.erase("buses");
  fake_instance.erase("actuators");
  write("instance.json", fake_instance);
  Json fake_model = model;
  fake_model.erase("parallel_ankles");
  fake_model.erase("buses");
  fake_model.erase("actuators");
  write("moved.json", fake_model);
  try {
    static_cast<void>(LoadConfig(root / "run.json"));
    CHECK(false);
  } catch (const ConfigError &error) {
    CHECK(error.field_path() == "ankle_feedback_skew_us");
  }
}
