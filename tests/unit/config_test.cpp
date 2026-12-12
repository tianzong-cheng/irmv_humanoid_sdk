#include "irmv/configuration/config.hpp"

#include <cmath>
#include <filesystem>
#include <limits>
#include <locale>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>

#include "irmv/configuration/sha256.hpp"
#include "support/check.hpp"
#include "support/config_layers.hpp"

namespace {

using irmv::configuration::ConfigError;
using irmv::configuration::ConfigOverrides;
using irmv::configuration::kMaxDdsDomain;
using irmv::configuration::LoadConfig;
using irmv::test::DefaultInstance;
using irmv::test::DefaultModel;
using irmv::test::TemporaryLayers;
using Json = nlohmann::json;

using TemporaryConfig = TemporaryLayers;

class GroupingPunctuation : public std::numpunct<char> {
 protected:
  char do_thousands_sep() const override { return '_'; }
  std::string do_grouping() const override { return "\1"; }
};

std::string ValidConfig() {
  return R"({
    "schema_version": 1,
    "robot_instance": "instance.json",
    "runtime": {
      "control_hz": 500,
      "damping": {"kd": {"test_right": 2, "test_left": 2}},
      "safety": {
        "joint_velocity_limits": {"test_right": 10, "test_left": 10},
        "torque_limits": {"test_left": 20, "test_right": 20},
        "target_velocity_limits": {"test_left": 10, "test_right": 10},
        "command_limits": {
          "kp": {"test_left": 100, "test_right": 100},
          "kd": {"test_left": 10, "test_right": 10},
          "tau_ff": {"test_left": 20, "test_right": 20}
        },
        "timeouts": {"command_us": 100000, "source_state_us": 150000,
          "feedback_us": 20000, "imu_us": 20000, "supervisor_us": 300000}
      },
      "boot": {"frequency_grace_us": 1000000, "healthy_window_us": 100000,
        "deadline_us": 2000000, "minimum_frequency_hz": 400},
      "recovery": {"healthy_window_us": 100000, "minimum_frequency_hz": 400},
      "imu_required": false,
      "continuity": {
        "position_delta": {"test_left": 0.1, "test_right": 0.1},
        "velocity_delta": {"test_left": 0.5, "test_right": 0.5},
        "torque_delta": {"test_left": 5, "test_right": 5}
      },
      "state_window_capacity": 1024
    },
    "telemetry": {"level": "INFO", "directory": "logs", "rotate_bytes": 1048576,
      "retained_files": 3, "queue_capacity": 1024},
    "dds": {"domain": 1, "interface": "lo"}
  })";
}

std::string ReplaceOnce(std::string value, std::string_view from,
                        std::string_view to) {
  const auto position = value.find(from);
  if (position == std::string::npos) {
    return {};
  }
  value.replace(position, from.size(), to);
  return value;
}

std::string ReplaceAll(std::string value, std::string_view from,
                       std::string_view to) {
  std::size_t position = 0;
  while ((position = value.find(from, position)) != std::string::npos) {
    value.replace(position, from.size(), to);
    position += to.size();
  }
  return value;
}

std::string Repeat(std::string_view value, std::size_t count) {
  std::string result;
  result.reserve(value.size() * count);
  for (std::size_t index = 0; index < count; ++index) {
    result.append(value);
  }
  return result;
}

bool ThrowsAt(std::string_view contents, std::string_view field_path) {
  const TemporaryConfig file(contents);
  try {
    static_cast<void>(LoadConfig(file.path()));
  } catch (const ConfigError &error) {
    return error.field_path() == field_path &&
           std::string_view(error.what()).find(field_path) !=
               std::string_view::npos;
  }
  return false;
}

bool ThrowsAt(std::string_view contents, const Json &instance,
              const Json &model, std::string_view field_path) {
  const TemporaryConfig file(Json::parse(std::string(contents)), instance,
                             model);
  try {
    static_cast<void>(LoadConfig(file.path()));
  } catch (const ConfigError &error) {
    return error.field_path() == field_path &&
           std::string_view(error.what()).find(field_path) !=
               std::string_view::npos;
  }
  return false;
}

bool ThrowsAt(const Json &deployment, const Json &instance, const Json &model,
              std::string_view field_path) {
  const auto text = deployment.dump();
  return ThrowsAt(std::string_view(text), instance, model, field_path);
}

bool RejectsAtPrefix(std::string_view contents, const Json &instance,
                     const Json &model, std::string_view prefix) {
  const TemporaryConfig file(Json::parse(std::string(contents)), instance,
                             model);
  try {
    static_cast<void>(LoadConfig(file.path()));
  } catch (const ConfigError &error) {
    return error.field_path().rfind(std::string(prefix), 0) == 0;
  }
  return false;
}

ConfigOverrides OverrideDomain(std::uint32_t domain) {
  ConfigOverrides overrides;
  overrides.dds_domain = domain;
  return overrides;
}

bool OverrideThrowsAt(const std::filesystem::path &path, std::uint32_t domain,
                      std::string_view field_path) {
  try {
    static_cast<void>(LoadConfig(path, OverrideDomain(domain)));
  } catch (const ConfigError &error) {
    return error.field_path() == field_path;
  }
  return false;
}

Json TwelveJointModel() {
  Json model = DefaultModel();
  model["joints"] = Json::array();
  for (int index = 0; index < 12; ++index) {
    model["joints"].push_back({{"name", "joint_" + std::to_string(index)},
                               {"position_min", -2},
                               {"position_max", 2},
                               {"velocity_limit", 20},
                               {"torque_limit", 30}});
  }
  return model;
}

std::string TwelveJointDeployment() {
  std::ostringstream values;
  for (int index = 0; index < 12; ++index) {
    if (index != 0) {
      values << ',';
    }
    values << "\"joint_" << index << "\":" << (index + 1);
  }
  const std::string mapping = values.str();
  std::ostringstream config;
  config << R"({"schema_version":1,
    "robot_instance":"instance.json","runtime":{"control_hz":500,
    "damping":{"kd":{)"
         << mapping << R"(}},"safety":{"joint_velocity_limits":{)" << mapping
         << R"(},"torque_limits":{)" << mapping
         << R"(},"target_velocity_limits":{)" << mapping
         << R"(},"command_limits":{"kp":{)" << mapping << R"(},"kd":{)"
         << mapping << R"(},"tau_ff":{)" << mapping
         << R"(}},"timeouts":{"command_us":100000,"source_state_us":150000,
         "feedback_us":20000,"imu_us":20000,"supervisor_us":300000}},
         "boot":{"frequency_grace_us":1000000,"healthy_window_us":100000,
         "deadline_us":2000000,"minimum_frequency_hz":400},
         "recovery":{"healthy_window_us":100000,"minimum_frequency_hz":400},
         "imu_required":false,"continuity":{"position_delta":{)"
         << mapping << R"(},"velocity_delta":{)" << mapping
         << R"(},"torque_delta":{)" << mapping
         << R"(}},"state_window_capacity":1024},
         "telemetry":{"level":"INFO","directory":"logs","rotate_bytes":1048576,
         "retained_files":3,"queue_capacity":1024},
         "dds":{"domain":1,"interface":"lo"}})";
  return config.str();
}

Json SimulationInstance() {
  return {{"schema_version", 1},
          {"robot_model", "model.json"},
          {"backend", "sim"},
          {"simulation", "simulation.json"}};
}

// The simulation document is the flat union of the launch environment and the
// prepared asset: the instance references it by file name and the runtime
// resolves model_path against that file.
Json SimulationLayer() {
  return {
      {"schema_version", 1},
      {"socket_directory", "/tmp/irmv-simulation"},
      {"engine", "mujoco_warp"},
      {"engine_sha256",
       "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"},
      {"physics_dt_us", 1000},
      {"host_startup_timeout_us", 120000000},
      {"host_phase_timeout_us", 30000000},
      {"model_path", "robot.xml"},
      {"asset_sha256",
       "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"},
      {"base_body", "base"},
      {"imu_site", "imu"},
      {"weld_name", "support"},
      {"initial_base_position", {0, 0, 1}},
      {"initial_base_quaternion", {1, 0, 0, 0}},
      {"initial_joint_position", {{"test_left", 0}, {"test_right", 0}}},
      {"joint_mapping",
       {{"test_left", {{"joint", "left_hinge"}, {"actuator", "left_motor"}}},
        {"test_right",
         {{"joint", "right_hinge"}, {"actuator", "right_motor"}}}}}};
}

}  // namespace

int main() {
  using irmv::configuration::LogLevel;
  using irmv::configuration::Sha256;

  CHECK(Sha256("") ==
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(Sha256("abc") ==
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  CHECK(Sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
        "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  CHECK(Sha256(std::string(1'000'000, 'a')) ==
        "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
  const std::locale original_locale;
  std::locale::global(std::locale(original_locale, new GroupingPunctuation));
  CHECK(Sha256("abc") ==
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  std::locale::global(original_locale);

  const TemporaryConfig valid(ValidConfig());
  const auto config = LoadConfig(valid.path());
  const auto fixture = LoadConfig("config/fake/run.json");
  CHECK(config.enforce_target_position_limits);
  {
    auto relaxed = Json::parse(ValidConfig());
    relaxed["runtime"]["safety"]["enforce_target_position_limits"] = false;
    const TemporaryConfig file(relaxed.dump());
    const auto off = LoadConfig(file.path());
    CHECK(!off.enforce_target_position_limits);
    CHECK(off.config_id != config.config_id);
  }
  {
    auto typed = Json::parse(ValidConfig());
    typed["runtime"]["safety"]["enforce_target_position_limits"] = "false";
    CHECK(ThrowsAt(typed.dump(),
                   "runtime.safety.enforce_target_position_limits"));
  }
  {
    auto explicit_true = Json::parse(ValidConfig());
    explicit_true["runtime"]["safety"]["enforce_target_position_limits"] = true;
    const TemporaryConfig file(explicit_true.dump());
    CHECK(LoadConfig(file.path()).config_id == config.config_id);
  }
  CHECK(config.enforce_continuity);
  {
    auto relaxed = Json::parse(ValidConfig());
    relaxed["runtime"]["continuity"]["enforce"] = false;
    const TemporaryConfig file(relaxed.dump());
    const auto off = LoadConfig(file.path());
    CHECK(!off.enforce_continuity);
    CHECK(off.config_id != config.config_id);
  }
  {
    auto explicit_true = Json::parse(ValidConfig());
    explicit_true["runtime"]["continuity"]["enforce"] = true;
    const TemporaryConfig file(explicit_true.dump());
    CHECK(LoadConfig(file.path()).config_id == config.config_id);
  }
  {
    auto typed = Json::parse(ValidConfig());
    typed["runtime"]["continuity"]["enforce"] = "false";
    CHECK(ThrowsAt(typed.dump(), "runtime.continuity.enforce"));
  }
  CHECK(config.schema_version == 1);
  CHECK(config.deployment == "fake_only");
  CHECK(config.backend == "fake");
  CHECK(config.joint_names.size() == 2);
  CHECK(config.joint_names[0] == "test_left");
  CHECK(config.joint_names[1] == "test_right");
  CHECK(config.position_min[0] == -2.0);
  CHECK(config.position_max[1] == 2.0);
  CHECK(config.control_hz == 500.0);
  CHECK(config.control_period_us == 2000);
  CHECK(config.damping_kd[0] == 2.0);
  CHECK(config.joint_velocity_limits[1] == 10.0);
  CHECK(config.torque_limits[0] == 20.0);
  CHECK(config.target_velocity_limits[1] == 10.0);
  CHECK(config.max_kp[0] == 100.0);
  CHECK(config.max_kd[1] == 10.0);
  CHECK(config.max_tau_ff[1] == 20.0);
  CHECK(fixture.max_kp[0] == 100.0);
  CHECK(fixture.max_kd[1] == 10.0);
  CHECK(fixture.max_tau_ff[0] == 20.0);
  CHECK(config.timeouts.command_us == 100000);
  CHECK(config.timeouts.source_state_us == 150000);
  CHECK(config.timeouts.feedback_us == 20000);
  CHECK(config.timeouts.imu_us == 20000);
  CHECK(config.timeouts.supervisor_us == 300000);
  CHECK(config.boot.frequency_grace_us == 1000000);
  CHECK(config.boot.healthy_window_us == 100000);
  CHECK(config.boot.deadline_us == 2000000);
  CHECK(config.boot.minimum_frequency_hz == 400.0);
  CHECK(config.recovery.healthy_window_us == 100000);
  CHECK(config.recovery.minimum_frequency_hz == 400.0);
  CHECK(!config.imu_required);
  CHECK(config.continuity.position_delta[0] == 0.1);
  CHECK(config.continuity.velocity_delta[1] == 0.5);
  CHECK(config.continuity.torque_delta[0] == 5.0);
  // In-session slew bounds are opt-in: the shipped configuration has none.
  CHECK(!config.command_slew_limits.enabled);
  CHECK(config.state_window_capacity == 1024);
  CHECK(config.telemetry.level == LogLevel::Info);
  CHECK(config.telemetry.directory == "logs");
  CHECK(config.telemetry.rotate_bytes == 1048576);
  CHECK(config.telemetry.retained_files == 3);
  CHECK(config.telemetry.queue_capacity == 1024);
  // The recorder's own section: shipped disabled, 100 Hz, and its directory
  // following the log directory when it is null.
  CHECK(!config.telemetry.recorder.enabled);
  CHECK(config.telemetry.recorder.sample_hz == 100);
  CHECK(config.telemetry.recorder.queue_capacity == 256);
  CHECK(config.telemetry.recorder.directory == config.telemetry.directory);

  // The recorder samples a whole number of control ticks, so a rate that does
  // not divide the control rate is refused instead of being rounded into a run
  // that declares one rate and records another. 200 Hz on this 500 Hz document
  // is the case that used to become one sample per three ticks - 166.7 Hz -
  // and 100, 250 and 500 Hz are the ones that fit exactly.
  //
  // The recorder section is optional in the document (the checks above read
  // the defaults of a file that carries none), so each case writes the section
  // it is about.
  const auto with_recorder = [](const std::string &sample_hz) {
    return ReplaceOnce(ValidConfig(), "\"queue_capacity\": 1024},",
                       "\"queue_capacity\": 1024, \"recorder\": {\"enabled\": "
                       "true, \"sample_hz\": " +
                           sample_hz +
                           ", \"queue_capacity\": 256, \"directory\": null}},");
  };
  CHECK(!with_recorder("100").empty());
  CHECK(ThrowsAt(with_recorder("200"), "telemetry.recorder.sample_hz"));
  CHECK(ThrowsAt(with_recorder("1000"), "telemetry.recorder.sample_hz"));
  const std::pair<const char *, std::uint32_t> dividing_rates[] = {
      {"100", 100}, {"250", 250}, {"500", 500}};
  for (const auto &rate : dividing_rates) {
    const TemporaryConfig dividing(with_recorder(rate.first));
    const auto dividing_config = LoadConfig(dividing.path());
    CHECK(dividing_config.telemetry.recorder.enabled);
    CHECK(dividing_config.telemetry.recorder.sample_hz == rate.second);
    CHECK(dividing_config.config_id != config.config_id);
  }

  // The logging level covers the full report range: every level parses, the
  // level stays part of the configuration identity, and anything unknown is
  // still rejected.
  const std::pair<const char *, LogLevel> levels[] = {
      {"TRACE", LogLevel::Trace}, {"DEBUG", LogLevel::Debug},
      {"INFO", LogLevel::Info},   {"WARNING", LogLevel::Warning},
      {"ERROR", LogLevel::Error}, {"FATAL", LogLevel::Fatal},
  };
  for (const auto &level : levels) {
    const TemporaryConfig level_file(
        ReplaceOnce(ValidConfig(), "\"level\": \"INFO\"",
                    std::string("\"level\": \"") + level.first + "\""));
    const auto level_config = LoadConfig(level_file.path());
    CHECK(level_config.telemetry.level == level.second);
    CHECK((level_config.config_id == config.config_id) ==
          (level.second == LogLevel::Info));
  }
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"level\": \"INFO\"",
                             "\"level\": \"VERBOSE\""),
                 "telemetry.level"));
  CHECK(ThrowsAt(
      ReplaceOnce(ValidConfig(), "\"level\": \"INFO\"", "\"level\": \"info\""),
      "telemetry.level"));

  // In-session slew limits are optional and keyed by joint. An explicit
  // section enables them, joins the configuration identity, and must carry
  // all three complete maps; absence is the documented disabled state.
  const std::string with_slew = ReplaceOnce(
      ValidConfig(), "\"timeouts\": {",
      R"("command_slew_limits": {"position_rate": {"test_left": 1.5, "test_right": 2.5}, "velocity_rate": {"test_left": 3.5, "test_right": 4.5}, "torque_rate": {"test_left": 5.5, "test_right": 6.5}}, "timeouts": {)");
  const TemporaryConfig slew_file(with_slew);
  const auto slew_config = LoadConfig(slew_file.path());
  CHECK(slew_config.command_slew_limits.enabled);
  CHECK(slew_config.command_slew_limits.position_rate[0] == 1.5);
  CHECK(slew_config.command_slew_limits.position_rate[1] == 2.5);
  CHECK(slew_config.command_slew_limits.velocity_rate[0] == 3.5);
  CHECK(slew_config.command_slew_limits.velocity_rate[1] == 4.5);
  CHECK(slew_config.command_slew_limits.torque_rate[0] == 5.5);
  CHECK(slew_config.command_slew_limits.torque_rate[1] == 6.5);
  CHECK(slew_config.config_id != config.config_id);

  CHECK(config.dds.domain == 1);
  CHECK(config.dds.interface == "lo");
  CHECK(config.config_id.size() == 64);
  CHECK(config.layout_id.size() == 64);
  // The shipped deployment and the equivalent local document describe the same
  // effective robot, so the identity follows the data, not the file location.
  CHECK(fixture.config_id == config.config_id);
  CHECK(fixture.layout_id == config.layout_id);

  // A command line domain override is part of the configuration in effect, so
  // the identity digest covers it: two runs that differ only in the overridden
  // domain do not publish the same config_id, and an override of the value the
  // file already carries changes nothing.
  const auto overridden = LoadConfig(valid.path(), OverrideDomain(3));
  const auto other_override = LoadConfig(valid.path(), OverrideDomain(4));
  CHECK(overridden.dds.domain == 3);
  CHECK(other_override.dds.domain == 4);
  CHECK(overridden.config_id != config.config_id);
  CHECK(other_override.config_id != config.config_id);
  CHECK(other_override.config_id != overridden.config_id);
  CHECK(overridden.layout_id == config.layout_id);
  CHECK(LoadConfig(valid.path(), OverrideDomain(1)).config_id ==
        config.config_id);
  CHECK(LoadConfig(valid.path(), OverrideDomain(kMaxDdsDomain)).dds.domain ==
        kMaxDdsDomain);
  CHECK(OverrideThrowsAt(valid.path(), kMaxDdsDomain + 1, "dds.domain"));

  const std::string reordered = R"({"dds":{"interface":"lo","domain":1},
    "telemetry":{"queue_capacity":1024,"retained_files":3,"rotate_bytes":1048576,
      "directory":"logs","level":"INFO"},
    "schema_version":1,"robot_instance":"instance.json",
    "runtime":{"state_window_capacity":1024,
      "continuity":{"torque_delta":{"test_right":5,"test_left":5},
        "velocity_delta":{"test_right":0.5,"test_left":0.5},
        "position_delta":{"test_right":0.1,"test_left":0.1}},"imu_required":false,
      "recovery":{"minimum_frequency_hz":400,"healthy_window_us":100000},
      "boot":{"minimum_frequency_hz":400,"deadline_us":2000000,
        "healthy_window_us":100000,"frequency_grace_us":1000000},
      "safety":{"timeouts":{"supervisor_us":300000,"imu_us":20000,
          "feedback_us":20000,"source_state_us":150000,"command_us":100000},
        "target_velocity_limits":{"test_right":10,"test_left":10},
        "command_limits":{"tau_ff":{"test_left":20,"test_right":20},
          "kd":{"test_right":10,"test_left":10},
          "kp":{"test_left":100,"test_right":100}},
        "torque_limits":{"test_right":20,"test_left":20},
        "joint_velocity_limits":{"test_left":10,"test_right":10}},
      "damping":{"kd":{"test_left":2,"test_right":2}},"control_hz":500}})";
  const TemporaryConfig reordered_file(reordered);
  const auto reordered_config = LoadConfig(reordered_file.path());
  CHECK(reordered_config.config_id == config.config_id);
  CHECK(reordered_config.layout_id == config.layout_id);

  const TemporaryConfig positive_zero_file(
      ReplaceOnce(ValidConfig(), "\"test_left\": 0.1", "\"test_left\": 0.0"));
  const TemporaryConfig negative_zero_file(
      ReplaceOnce(ValidConfig(), "\"test_left\": 0.1", "\"test_left\": -0.0"));
  const auto positive_zero = LoadConfig(positive_zero_file.path());
  const auto negative_zero = LoadConfig(negative_zero_file.path());
  CHECK(positive_zero.config_id == negative_zero.config_id);
  CHECK(!std::signbit(negative_zero.continuity.position_delta[0]));

  std::string mathematical_integers = ValidConfig();
  mathematical_integers =
      ReplaceOnce(mathematical_integers, "\"schema_version\": 1",
                  "\"schema_version\": 1.0");
  mathematical_integers = ReplaceOnce(
      mathematical_integers, "\"command_us\": 100000", "\"command_us\": 1e5");
  mathematical_integers =
      ReplaceOnce(mathematical_integers, "\"state_window_capacity\": 1024",
                  "\"state_window_capacity\": 1024.0");
  mathematical_integers =
      ReplaceOnce(mathematical_integers, "\"retained_files\": 3",
                  "\"retained_files\": 3e0");
  mathematical_integers =
      ReplaceOnce(mathematical_integers, "\"domain\": 1", "\"domain\": 1.0");
  const TemporaryConfig mathematical_integer_file(mathematical_integers);
  const auto mathematical_integer_config =
      LoadConfig(mathematical_integer_file.path());
  CHECK(mathematical_integer_config.config_id == config.config_id);

  const std::string unicode_name = Repeat("界", 21);
  {
    Json model = DefaultModel();
    model["joints"][0]["name"] = unicode_name;
    const TemporaryConfig unicode_file(
        Json::parse(ReplaceAll(ValidConfig(), "test_left", unicode_name)),
        DefaultInstance(), model);
    const auto unicode_config = LoadConfig(unicode_file.path());
    CHECK(unicode_config.joint_names[0] == unicode_name);
  }
  const std::string oversized_unicode_name = Repeat("界", 22);
  {
    Json model = DefaultModel();
    model["joints"][0]["name"] = oversized_unicode_name;
    CHECK(ThrowsAt(Json::parse(ReplaceAll(ValidConfig(), "test_left",
                                          oversized_unicode_name)),
                   DefaultInstance(), model, "robot_model.joints.name"));
  }

  CHECK(
      ThrowsAt(ReplaceOnce(ValidConfig(), "\"test_right\": 2, \"test_left\": 2",
                           "\"test_left\": 2"),
               "runtime.damping.kd.test_right"));
  {
    Json model = DefaultModel();
    model["joints"][1]["name"] = "test_left";
    CHECK(RejectsAtPrefix(ValidConfig(), DefaultInstance(), model,
                          "robot_model.joints"));
  }
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"command_us\": 100000",
                             "\"command_us\": -1"),
                 "runtime.safety.timeouts.command_us"));
  {
    Json instance = DefaultInstance();
    instance["backend"] = "other";
    CHECK(ThrowsAt(Json::parse(ValidConfig()), instance, DefaultModel(),
                   "robot_instance.backend"));
  }
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"control_hz\": 500",
                             "\"control_hz\": 1e400"),
                 "$"));
  {
    Json model = DefaultModel();
    model["joints"][0].erase("position_max");
    CHECK(RejectsAtPrefix(ValidConfig(), DefaultInstance(), model,
                          "robot_model.joints"));
  }
  {
    Json model = DefaultModel();
    model["joints"][0]["position_min"] = 2;
    CHECK(RejectsAtPrefix(ValidConfig(), DefaultInstance(), model,
                          "robot_model.joints"));
  }
  {
    Json model = DefaultModel();
    model["joints"][0]["position_min"] = 3;
    CHECK(RejectsAtPrefix(ValidConfig(), DefaultInstance(), model,
                          "robot_model.joints"));
  }
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"state_window_capacity\": 1024",
                             "\"state_window_capacity\": 8193"),
                 "runtime.state_window_capacity"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(),
                             "\"target_velocity_limits\": {\"test_left\": 10, "
                             "\"test_right\": 10},",
                             ""),
                 "runtime.safety.target_velocity_limits"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(),
                             "\"command_limits\": {\n"
                             "          \"kp\": {\"test_left\": 100, "
                             "\"test_right\": 100},\n"
                             "          \"kd\": {\"test_left\": 10, "
                             "\"test_right\": 10},\n"
                             "          \"tau_ff\": {\"test_left\": 20, "
                             "\"test_right\": 20}\n"
                             "        },\n",
                             ""),
                 "runtime.safety.command_limits"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(),
                             "\"kp\": {\"test_left\": 100, "
                             "\"test_right\": 100}",
                             "\"kp\": {\"test_left\": -1, "
                             "\"test_right\": 100}"),
                 "runtime.safety.command_limits.kp.test_left"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(),
                             "\"tau_ff\": {\"test_left\": 20, "
                             "\"test_right\": 20}",
                             "\"tau_ff\": {\"test_left\": 21, "
                             "\"test_right\": 20}"),
                 "runtime.safety.command_limits.tau_ff.test_left"));
  // The optional slew section is all-or-nothing, names only configured joints,
  // and never accepts zero, null or an unknown key as a rate.
  CHECK(ThrowsAt(ReplaceOnce(with_slew,
                             "\"velocity_rate\": {\"test_left\": 3.5, "
                             "\"test_right\": 4.5}, ",
                             ""),
                 "runtime.safety.command_slew_limits.velocity_rate"));
  CHECK(
      ThrowsAt(ReplaceOnce(with_slew,
                           "\"position_rate\": {\"test_left\": 1.5, "
                           "\"test_right\": 2.5}",
                           "\"position_rate\": {\"test_left\": 1.5, "
                           "\"test_right\": 2.5, \"test_extra\": 3.5}"),
               "runtime.safety.command_slew_limits.position_rate.test_extra"));
  // A misspelled section name is rejected instead of silently disabling the
  // bound, both for the optional section and an existing required one.
  CHECK(ThrowsAt(ReplaceOnce(with_slew, "\"command_slew_limits\":",
                             "\"command_slew_limit\":"),
                 "runtime.safety.command_slew_limit"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"target_velocity_limits\":",
                             "\"target_velocity_limit\":"),
                 "runtime.safety.target_velocity_limit"));
  CHECK(ThrowsAt(
      ReplaceOnce(with_slew, "\"test_left\": 1.5", "\"test_left\": null"),
      "runtime.safety.command_slew_limits.position_rate.test_left"));
  CHECK(ThrowsAt(
      ReplaceOnce(with_slew, "\"test_left\": 1.5", "\"test_left\": 0.0"),
      "runtime.safety.command_slew_limits.position_rate.test_left"));
  CHECK(ThrowsAt(
      ReplaceOnce(with_slew, "\"torque_rate\": {", "\"tau_ff_rate\": {"),
      "runtime.safety.command_slew_limits.tau_ff_rate"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"deadline_us\": 2000000",
                             "\"deadline_us\": 1100000"),
                 "runtime.boot.deadline_us"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"domain\": 1",
                             "\"domain\": 18446744073709551615"),
                 "dds.domain"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"control_hz\": 500",
                             "\"control_hz\": 1e-300"),
                 "runtime.control_hz"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"command_us\": 100000",
                             "\"command_us\": 100000.5"),
                 "runtime.safety.timeouts.command_us"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"schema_version\": 1",
                             "\"schema_version\": 1.00000000000000001"),
                 "schema_version"));
  CHECK(ThrowsAt(ReplaceOnce(ValidConfig(), "\"rotate_bytes\": 1048576",
                             "\"rotate_bytes\": 1.8446744073709552e19"),
                 "telemetry.rotate_bytes"));
  const TemporaryConfig maximum_decimal_file(
      ReplaceOnce(ValidConfig(), "\"rotate_bytes\": 1048576",
                  "\"rotate_bytes\": 18446744073709551615.0"));
  CHECK(LoadConfig(maximum_decimal_file.path()).telemetry.rotate_bytes ==
        std::numeric_limits<std::uint64_t>::max());
  const TemporaryConfig maximum_exponent_file(
      ReplaceOnce(ValidConfig(), "\"rotate_bytes\": 1048576",
                  "\"rotate_bytes\": 1.8446744073709551615e19"));
  CHECK(LoadConfig(maximum_exponent_file.path()).telemetry.rotate_bytes ==
        std::numeric_limits<std::uint64_t>::max());

  const TemporaryConfig twelve_file(Json::parse(TwelveJointDeployment()),
                                    DefaultInstance(), TwelveJointModel());
  const auto twelve = LoadConfig(twelve_file.path());
  CHECK(twelve.joint_names.size() == 12);
  CHECK(twelve.joint_names[11] == "joint_11");
  CHECK(twelve.damping_kd[0] == 1.0);
  CHECK(twelve.damping_kd[11] == 12.0);
  CHECK(twelve.target_velocity_limits[7] == 8.0);

  CHECK(ThrowsAt("{}", "schema_version"));

  // A Sim run references its simulation document by relative file name. The
  // document is the flat union of the launch environment and the prepared
  // asset; the instance owns only the reference.
  const Json simulation_run = Json::parse(ValidConfig());
  const Json simulation_instance = SimulationInstance();
  const Json simulation_model = DefaultModel();
  const Json simulation_layer = SimulationLayer();
  const auto rejects_simulation = [&](const Json &layer) {
    const TemporaryConfig file(simulation_run, simulation_instance,
                               simulation_model, layer);
    try {
      static_cast<void>(LoadConfig(file.path()));
    } catch (const ConfigError &) {
      return true;
    }
    return false;
  };
  const auto throws_simulation = [&](const Json &layer,
                                     std::string_view field_path) {
    const TemporaryConfig file(simulation_run, simulation_instance,
                               simulation_model, layer);
    try {
      static_cast<void>(LoadConfig(file.path()));
    } catch (const ConfigError &error) {
      return error.field_path() == field_path;
    }
    return false;
  };
  {
    const TemporaryConfig simulation_file(simulation_run, simulation_instance,
                                          simulation_model, simulation_layer);
    const auto simulation = LoadConfig(simulation_file.path());
    CHECK(simulation.simulation.has_value());
    CHECK(simulation.deployment == "simulation");
    CHECK(simulation.backend == "sim");
    CHECK(simulation.simulation->physics_dt_us == 1000);
    CHECK(simulation.simulation->joint_mapping[0].joint == "left_hinge");
    CHECK(simulation.simulation->initial_joint_position[0] == 0);
    CHECK(simulation.config_id != config.config_id);

    // Walk every scalar leaf of the simulation document. A leaf that reaches
    // the effective run must change its identity, except the prepared asset
    // path (the resolved asset is identified by its digest, not its location)
    // and the version that must stay 1.
    const auto leaves = simulation_layer.flatten();
    for (auto leaf = leaves.begin(); leaf != leaves.end(); ++leaf) {
      if (leaf.key() == "/schema_version") continue;
      if (leaf.key() == "/engine") continue;  // only supported engine
      Json changed = simulation_layer;
      auto &value = changed[nlohmann::json::json_pointer(leaf.key())];
      if (leaf.key().find("sha256") != std::string::npos)
        value = std::string(64, 'c');
      else if (leaf.key() == "/physics_dt_us")
        value = 500;
      else if (leaf.key().find("quaternion") != std::string::npos) {
        changed["initial_base_quaternion"] = {0, 1, 0, 0};
      } else if (value.is_string())
        value = value.get<std::string>() + "_other";
      else
        value = value.get<double>() + 1;
      const TemporaryConfig changed_file(simulation_run, simulation_instance,
                                         simulation_model, changed);
      const auto changed_id = LoadConfig(changed_file.path()).config_id;
      if (leaf.key() == "/model_path") {
        CHECK(changed_id == simulation.config_id);
      } else {
        CHECK(changed_id != simulation.config_id);
      }
    }
    // Independent unit-quaternion leaves: only the coordinate under test
    // changes.
    auto quaternion_layer = simulation_layer;
    quaternion_layer["initial_base_quaternion"] = {.5, .5, .5, .5};
    const TemporaryConfig quaternion_file(simulation_run, simulation_instance,
                                          simulation_model, quaternion_layer);
    const auto quaternion_id = LoadConfig(quaternion_file.path()).config_id;
    for (int coordinate = 0; coordinate < 4; ++coordinate) {
      auto changed = quaternion_layer;
      changed["initial_base_quaternion"][coordinate] = -.5;
      const TemporaryConfig changed_file(simulation_run, simulation_instance,
                                         simulation_model, changed);
      CHECK(LoadConfig(changed_file.path()).config_id != quaternion_id);
    }
  }

  const std::pair<const char *, Json> invalid_simulation[] = {
      {"/physics_dt_us", 1000.5},
      {"/physics_dt_us", 3000},
      {"/physics_dt_us", 0},
      {"/engine", "other"},
      {"/engine_sha256", "bad"},
      {"/socket_directory", "relative"},
      {"/host_startup_timeout_us", 0},
      {"/host_phase_timeout_us", 3600000001ULL},
      {"/initial_base_quaternion", {0, 0, 0, 0}},
      {"/initial_base_position", {0, 0}},
      {"/initial_joint_position/test_left", nullptr}};
  for (const auto &invalid : invalid_simulation) {
    auto changed = simulation_layer;
    changed[nlohmann::json::json_pointer(invalid.first)] = invalid.second;
    CHECK(rejects_simulation(changed));
  }
  {
    auto changed = simulation_layer;
    changed.erase("initial_joint_position");
    CHECK(throws_simulation(changed, "simulation.initial_joint_position"));
  }
  {
    auto changed = simulation_layer;
    changed.erase("asset_sha256");
    CHECK(throws_simulation(changed, "simulation.asset_sha256"));
  }
  {
    auto changed = simulation_layer;
    changed["typo"] = 1;
    CHECK(throws_simulation(changed, "simulation.typo"));
  }
  {
    auto changed = simulation_layer;
    changed["joint_mapping"]["unknown"] = {{"joint", "extra"},
                                           {"actuator", "extra"}};
    CHECK(throws_simulation(changed, "simulation.joint_mapping.unknown"));
  }
  {
    auto changed = simulation_layer;
    changed["joint_mapping"]["test_left"]["typo"] = 1;
    CHECK(
        throws_simulation(changed, "simulation.joint_mapping.test_left.typo"));
  }
  {
    auto changed = simulation_layer;
    changed["initial_joint_position"]["test_left"] = 3;
    CHECK(throws_simulation(changed,
                            "simulation.initial_joint_position.test_left"));
  }
  {
    auto changed = simulation_run;
    changed["runtime"]["control_hz"] = 499;
    const TemporaryConfig file(changed, simulation_instance, simulation_model,
                               simulation_layer);
    try {
      static_cast<void>(LoadConfig(file.path()));
      CHECK(false);
    } catch (const ConfigError &error) {
      CHECK(error.field_path() == "runtime.control_hz");
    }
  }
  {
    auto changed = simulation_layer;
    changed["joint_mapping"].erase("test_right");
    CHECK(throws_simulation(changed, "simulation.joint_mapping.test_right"));
  }
  {
    // The instance must reference a simulation document, and only a Sim
    // instance may do so at all.
    auto changed = simulation_instance;
    changed.erase("simulation");
    const TemporaryConfig file(simulation_run, changed, simulation_model);
    try {
      static_cast<void>(LoadConfig(file.path()));
      CHECK(false);
    } catch (const ConfigError &error) {
      CHECK(error.field_path() == "robot_instance.simulation");
    }
  }
  {
    auto changed = simulation_instance;
    changed["simulation"] = "";
    const TemporaryConfig file(simulation_run, changed, simulation_model);
    try {
      static_cast<void>(LoadConfig(file.path()));
      CHECK(false);
    } catch (const ConfigError &error) {
      CHECK(error.field_path() == "robot_instance.simulation");
    }
  }
  {
    auto changed = DefaultInstance();
    changed["simulation"] = "simulation.json";
    const TemporaryConfig file(simulation_run, changed, simulation_model,
                               simulation_layer);
    try {
      static_cast<void>(LoadConfig(file.path()));
      CHECK(false);
    } catch (const ConfigError &error) {
      CHECK(error.field_path() == "robot_instance.simulation");
    }
  }
  {
    auto changed = simulation_instance;
    changed["typo"] = 1;
    CHECK(ThrowsAt(simulation_run, changed, simulation_model,
                   "robot_instance.typo"));
  }
  {
    auto changed = simulation_model;
    changed["typo"] = 1;
    CHECK(ThrowsAt(simulation_run, simulation_instance, changed,
                   "robot_model.typo"));
  }
  {
    auto defaults = simulation_layer;
    defaults.erase("host_startup_timeout_us");
    defaults.erase("host_phase_timeout_us");
    const TemporaryConfig default_file(simulation_run, simulation_instance,
                                       simulation_model, defaults);
    const TemporaryConfig reference(simulation_run, simulation_instance,
                                    simulation_model, simulation_layer);
    CHECK(LoadConfig(default_file.path()).config_id ==
          LoadConfig(reference.path()).config_id);
  }
  // Preparation physics is validated but never reaches control or identity:
  // the Python launch ties it to the prepared asset manifest.
  {
    auto with_physics = simulation_layer;
    with_physics["physics"] = {{"name", "saved-training"},
                               {"leg_armature", 0.1},
                               {"foot_armature", 0.05},
                               {"joint_damping", 0.0},
                               {"joint_frictionloss", 0.0},
                               {"contact_friction", {1.0, 0.005, 0.0001}},
                               {"ground_clearance_m", 0.002},
                               {"self_collision", false},
                               {"note", "test values"}};
    const TemporaryConfig physical(simulation_run, simulation_instance,
                                   simulation_model, with_physics);
    const TemporaryConfig plain(simulation_run, simulation_instance,
                                simulation_model, simulation_layer);
    CHECK(LoadConfig(physical.path()).config_id ==
          LoadConfig(plain.path()).config_id);
  }
  {
    auto with_physics = simulation_layer;
    with_physics["physics"] = {{"name", "saved-training"}};
    CHECK(rejects_simulation(with_physics));
  }
  // The run layer owns no backend, deployment or simulation section: those
  // facts belong to the instance and the simulation document.
  for (const char *key : {"deployment", "backend", "simulation"}) {
    auto changed = simulation_run;
    changed[key] = "real";
    const TemporaryConfig file(changed, simulation_instance, simulation_model,
                               simulation_layer);
    try {
      static_cast<void>(LoadConfig(file.path()));
      CHECK(false);
    } catch (const ConfigError &error) {
      CHECK(error.field_path() == key);
    }
  }
  // The old single-file shape is refused, never merged or guessed at.
  {
    auto legacy = Json::parse(ValidConfig());
    legacy["robot"] = Json::object();
    CHECK(ThrowsAt(legacy, DefaultInstance(), DefaultModel(), "robot"));
  }
  return 0;
}
