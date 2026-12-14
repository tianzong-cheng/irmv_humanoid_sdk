#include "irmv/configuration/config.hpp"

#include <cmath>
#include <limits>
#include <nlohmann/json.hpp>
#include <string_view>
#include <unordered_set>

#include "irmv/configuration/sha256.hpp"
#include "parse_helpers.hpp"
#include "robot_layers.hpp"

namespace irmv::configuration {
namespace {

using Json = detail::Json;
using detail::BoolMember;
using detail::Fail;
using detail::FiniteMember;
using detail::IntegerInRange;
using detail::JointValueRule;
using detail::Member;
using detail::ObjectMember;
using detail::PositiveInteger;
using detail::PositiveIntegerMember;
using detail::ReadJointMap;
using detail::StringMember;
using detail::ValidateJointName;

// The level names live in one place: parsing accepts exactly the tokens
// LogLevelName() produces.
LogLevel ParseLogLevel(const std::string &level) {
  for (const LogLevel candidate :
       {LogLevel::Trace, LogLevel::Debug, LogLevel::Info, LogLevel::Warning,
        LogLevel::Error, LogLevel::Fatal}) {
    if (level == LogLevelName(candidate)) {
      return candidate;
    }
  }
  Fail("telemetry.level",
       "must be TRACE, DEBUG, INFO, WARNING, ERROR, or FATAL");
}

Json JointMap(const std::vector<std::string> &names, const JointArray &values) {
  Json mapping = Json::object();
  for (std::size_t index = 0; index < names.size(); ++index) {
    mapping[names[index]] = values[index];
  }
  return mapping;
}

// Linux's USB port enumeration emits this shape. The pinned driver still
// uses substring matching; validating the syntax does not prove uniqueness.
bool CanonicalImuHardwareId(std::string_view id) {
  constexpr std::string_view prefix = "USB VID:PID=";
  constexpr std::string_view separator = " SNR=";
  constexpr std::size_t vid_pid_size = 9;
  constexpr std::size_t serial_offset =
      prefix.size() + vid_pid_size + separator.size();
  if (id.size() <= serial_offset || id.substr(0, prefix.size()) != prefix ||
      id.substr(prefix.size() + vid_pid_size, separator.size()) != separator) {
    return false;
  }
  const auto vid_pid = id.substr(prefix.size(), vid_pid_size);
  for (std::size_t i = 0; i < vid_pid.size(); ++i) {
    const char c = vid_pid[i];
    const bool hex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
    if (i == 4 ? c != ':' : !hex) {
      return false;
    }
  }
  for (const char c : id.substr(serial_offset)) {
    if (c < '!' || c > '~') return false;
  }
  return true;
}

// Reject typos instead of silently excluding an intended behavior from
// identity.
void RejectUnknown(const Json &object, const std::string &path,
                   std::initializer_list<const char *> fields) {
  for (auto it = object.begin(); it != object.end(); ++it) {
    bool known = false;
    for (const auto *field : fields) known = known || it.key() == field;
    if (!known) Fail(path + "." + it.key(), "is not supported");
  }
}

SimulationConfig ReadSimulation(const Json &object,
                                const RuntimeConfig &config) {
  const std::string path = "simulation";
  RejectUnknown(
      object, path,
      {"socket_directory", "engine", "engine_sha256", "model_path",
       "asset_sha256", "physics_dt_us", "host_startup_timeout_us",
       "host_phase_timeout_us", "base_body", "imu_site", "weld_name",
       "initial_base_position", "initial_base_quaternion",
       "initial_joint_position", "joint_mapping", "parallel_channels"});
  SimulationConfig sim;
  const auto text = [&](const char *key) {
    auto value = StringMember(object, key, path);
    if (value.empty() || value.find('\0') != std::string::npos)
      Fail(path + "." + key, "must be nonempty without NUL bytes");
    return value;
  };
  sim.socket_directory = text("socket_directory");
  if (!sim.socket_directory.is_absolute() ||
      sim.socket_directory.string().size() > 80)
    Fail(path + ".socket_directory",
         "must be absolute and at most 80 UTF-8 bytes (socket path budget)");
  sim.engine = text("engine");
  if (sim.engine != "mujoco_warp")
    Fail(path + ".engine", "must equal mujoco_warp");
  const auto digest = [&](const char *key) {
    const auto value = text(key);
    if (value.size() != 64 ||
        value.find_first_not_of("0123456789abcdef") != std::string::npos)
      Fail(path + "." + key, "must be 64 lower-case hexadecimal characters");
    return value;
  };
  sim.engine_sha256 = digest("engine_sha256");
  sim.asset_sha256 = digest("asset_sha256");
  sim.model_path = text("model_path");
  sim.physics_dt_us = PositiveIntegerMember(object, "physics_dt_us", path);
  if (std::abs(1'000'000.0 / config.control_hz - config.control_period_us) >
      1e-8)
    Fail("runtime.control_hz",
         "simulation requires an integral microsecond control period");
  if (config.control_period_us % sim.physics_dt_us != 0)
    Fail(path + ".physics_dt_us", "must divide the control period exactly");
  for (const auto *key : {"host_startup_timeout_us", "host_phase_timeout_us"}) {
    if (object.contains(key)) {
      const auto value = PositiveInteger(Member(object, key, path),
                                         path + "." + key, 3'600'000'000ULL);
      if (std::string(key) == "host_startup_timeout_us")
        sim.host_startup_timeout_us = value;
      else
        sim.host_phase_timeout_us = value;
    }
  }
  sim.base_body = text("base_body");
  sim.imu_site = text("imu_site");
  sim.weld_name = text("weld_name");
  const auto pose = [&](const char *key, auto &target) {
    const auto &values = Member(object, key, path);
    const auto field = path + "." + key;
    if (!values.is_array() || values.size() != target.size())
      Fail(field, "has the wrong coordinate count");
    for (std::size_t n = 0; n < target.size(); ++n)
      target[n] = detail::FiniteNumber(values[n],
                                       field + "[" + std::to_string(n) + "]");
  };
  pose("initial_base_position", sim.initial_base_position);
  pose("initial_base_quaternion", sim.initial_base_quaternion);
  double norm = 0;
  for (const double v : sim.initial_base_quaternion) norm += v * v;
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-6)
    Fail(path + ".initial_base_quaternion", "must be a unit wxyz quaternion");
  // The engine and its initial stance are natively logical even when the
  // active policy layout exposes motors. Active names only select policy
  // coordinates; they never rename the engine mapping.
  const std::vector<std::string> &logical_names =
      config.logical_joint_names.empty() ? config.joint_names
                                         : config.logical_joint_names;
  std::unordered_map<std::string, std::size_t> logical_slots;
  for (std::size_t n = 0; n < logical_names.size(); ++n) {
    logical_slots.emplace(logical_names[n], n);
  }
  std::vector<std::pair<double, double>> logical_bounds(logical_names.size());
  for (std::size_t n = 0; n < logical_names.size(); ++n) {
    logical_bounds[n] = {config.position_min[n], config.position_max[n]};
  }
  for (const ParallelBindingConfig &binding : config.parallel_bindings) {
    for (std::size_t side = 0; side < 2; ++side) {
      const auto slot = logical_slots.find(binding.logical_joint_names[side]);
      if (slot == logical_slots.end()) continue;
      logical_bounds[slot->second] = {binding.geometry.minimum[side],
                                      binding.geometry.maximum[side]};
    }
  }
  ReadJointMap(Member(object, "initial_joint_position", path),
               path + ".initial_joint_position", logical_names,
               JointValueRule::Finite, sim.initial_joint_position);
  const auto &mapping = ObjectMember(object, "joint_mapping", path);
  detail::RejectUnknownJointKeys(mapping, path + ".joint_mapping",
                                 logical_names);
  std::unordered_set<std::string> joints, actuators;
  for (std::size_t n = 0; n < logical_names.size(); ++n) {
    const auto &name = logical_names[n];
    const auto field = path + ".joint_mapping." + name;
    const auto &entry = ObjectMember(mapping, name, path + ".joint_mapping");
    RejectUnknown(entry, field, {"joint", "actuator"});
    SimulationJointMapping parsed;
    parsed.joint = StringMember(entry, "joint", field);
    parsed.actuator = StringMember(entry, "actuator", field);
    for (const auto *value : {&parsed.joint, &parsed.actuator})
      if (value->empty() || value->find('\0') != std::string::npos)
        Fail(field, "engine names must be nonempty without NUL bytes");
    if (!joints.insert(parsed.joint).second)
      Fail(field + ".joint", "must be unique");
    if (!actuators.insert(parsed.actuator).second)
      Fail(field + ".actuator", "must be unique");
    sim.joint_mapping.push_back(std::move(parsed));
    if (sim.initial_joint_position[n] < logical_bounds[n].first ||
        sim.initial_joint_position[n] > logical_bounds[n].second)
      Fail(path + ".initial_joint_position." + name, "is outside joint limits");
  }

  if (config.parallel_bindings.empty()) {
    if (object.contains("parallel_channels")) {
      Fail(path + ".parallel_channels", "requires model parallel bindings");
    }
    return sim;
  }
  if (!object.contains("parallel_channels")) {
    Fail(path + ".parallel_channels",
         "is required when the model declares parallel bindings");
  }
  const auto &channels = ObjectMember(object, "parallel_channels", path);
  if (channels.size() != config.parallel_bindings.size()) {
    Fail(path + ".parallel_channels",
         "must name exactly the model's parallel bindings");
  }
  sim.parallel_channels.reserve(config.parallel_bindings.size());
  for (const ParallelBindingConfig &binding : config.parallel_bindings) {
    const auto field = path + ".parallel_channels." + binding.name;
    const auto entry = channels.find(binding.name);
    if (entry == channels.end()) {
      Fail(field, "is required for the declared binding");
    }
    RejectUnknown(*entry, field, {"feedback", "torque"});
    const auto &feedback = Member(*entry, "feedback", field);
    if (!feedback.is_array() || feedback.empty() || feedback.size() > 2) {
      Fail(field + ".feedback", "must declare one or both native channels");
    }
    SimulationBindingLayout layout;
    bool have_logical = false, have_actuator = false;
    for (std::size_t index = 0; index < feedback.size(); ++index) {
      if (!feedback[index].is_string()) {
        Fail(field + ".feedback[" + std::to_string(index) + "]",
             "must equal logical_joint or actuator");
      }
      const auto &space = feedback[index].get_ref<const std::string &>();
      if (space == "logical_joint") {
        if (have_logical) Fail(field + ".feedback", "duplicates logical_joint");
        have_logical = true;
      } else if (space == "actuator") {
        if (have_actuator) Fail(field + ".feedback", "duplicates actuator");
        have_actuator = true;
      } else {
        Fail(field + ".feedback[" + std::to_string(index) + "]",
             "must equal logical_joint or actuator");
      }
    }
    std::array<std::size_t, 2> logical_slots_out{}, actuator_slots_out{};
    for (std::size_t side = 0; side < 2; ++side) {
      const auto logical =
          logical_slots.find(binding.logical_joint_names[side]);
      if (logical == logical_slots.end()) {
        Fail(field, "names a logical joint outside the engine mapping");
      }
      // The engine actuator for a binding side is the actuator mapped to that
      // side's logical joint. The converter names it after the joint; it is
      // not required to equal the physical motor's model name.
      logical_slots_out[side] = logical->second;
      actuator_slots_out[side] = logical->second;
    }
    if (have_logical) layout.logical_feedback_slots = logical_slots_out;
    if (have_actuator) layout.actuator_feedback_slots = actuator_slots_out;
    const auto &torque = Member(*entry, "torque", field);
    if (!torque.is_string()) {
      Fail(field + ".torque", "must equal logical_joint or actuator");
    }
    const auto &space = torque.get_ref<const std::string &>();
    if (space == "logical_joint") {
      layout.torque_space = ParallelControlSpace::LogicalJoint;
      layout.torque_slots = logical_slots_out;
    } else if (space == "actuator") {
      layout.torque_space = ParallelControlSpace::DirectMotor;
      layout.torque_slots = actuator_slots_out;
    } else {
      Fail(field + ".torque", "must equal logical_joint or actuator");
    }
    // A conversion needs current feedback in its destination native space.
    // Same-space commands still pass through without one, but a declared route
    // that can never satisfy a nonzero conversion is an impossible startup.
    if (layout.torque_space != binding.control_space) {
      if (layout.torque_space == ParallelControlSpace::LogicalJoint &&
          !have_logical) {
        Fail(field + ".torque",
             "requires logical_joint feedback for conversion");
      }
      if (layout.torque_space == ParallelControlSpace::DirectMotor &&
          !have_actuator) {
        Fail(field + ".torque", "requires actuator feedback for conversion");
      }
    }
    sim.parallel_channels.push_back(layout);
  }
  return sim;
}

Json CanonicalSimulation(const SimulationConfig &sim,
                         const std::vector<std::string> &names,
                         const std::vector<ParallelBindingConfig> &bindings) {
  Json mapping = Json::object();
  for (std::size_t n = 0; n < names.size(); ++n)
    mapping[names[n]] = {{"joint", sim.joint_mapping[n].joint},
                         {"actuator", sim.joint_mapping[n].actuator}};
  Json channels = Json::object();
  for (std::size_t n = 0; n < sim.parallel_channels.size(); ++n) {
    const SimulationBindingLayout &layout = sim.parallel_channels[n];
    Json feedback = Json::array();
    if (layout.logical_feedback_slots) feedback.push_back("logical_joint");
    if (layout.actuator_feedback_slots) feedback.push_back("actuator");
    channels[bindings[n].name] = {
        {"feedback", std::move(feedback)},
        {"torque", layout.torque_space == ParallelControlSpace::DirectMotor
                       ? "actuator"
                       : "logical_joint"}};
  }
  Json canonical = {
      {"socket_directory", sim.socket_directory.string()},
      {"engine", sim.engine},
      {"engine_sha256", sim.engine_sha256},
      {"asset_sha256", sim.asset_sha256},
      {"physics_dt_us", sim.physics_dt_us},
      {"host_startup_timeout_us", sim.host_startup_timeout_us},
      {"host_phase_timeout_us", sim.host_phase_timeout_us},
      {"base_body", sim.base_body},
      {"imu_site", sim.imu_site},
      {"weld_name", sim.weld_name},
      {"initial_base_position", sim.initial_base_position},
      {"initial_base_quaternion", sim.initial_base_quaternion},
      {"initial_joint_position", JointMap(names, sim.initial_joint_position)},
      {"joint_mapping", mapping}};
  if (!sim.parallel_channels.empty()) {
    canonical["parallel_channels"] = std::move(channels);
  }
  return canonical;
}

Json CanonicalConfig(const RuntimeConfig &config) {
  Json joints = Json::array();
  for (std::size_t index = 0; index < config.joint_count(); ++index) {
    Json joint = {{"name", config.joint_names[index]},
                  {"position_min", config.position_min[index]},
                  {"position_max", config.position_max[index]}};
    if (config.hardware && index < config.hardware->joints.size()) {
      const HardwareJointConfig &mapping = config.hardware->joints[index];
      joint["actuator"] = mapping.name;
      joint["bus"] = mapping.bus;
      joint["motor_id"] = mapping.motor_id;
      joint["direction"] = mapping.direction;
      joint["reduction_ratio"] = mapping.reduction_ratio;
      joint["encoder_offset"] = mapping.encoder_offset;
      joint["torque_constant"] = mapping.torque_constant;
    }
    joints.push_back(std::move(joint));
  }
  Json robot = {
      {"units", {{"position", "rad"}, {"velocity", "rad_s"}, {"torque", "Nm"}}},
      {"joints", std::move(joints)}};
  if (config.hardware) {
    Json buses = Json::array();
    for (const BusConfig &bus : config.hardware->buses) {
      buses.push_back({{"name", bus.name},
                       {"device_type", bus.device_type},
                       {"device_index", bus.device_index},
                       {"channel", bus.channel},
                       {"arbitration_bps", bus.arbitration_bps},
                       {"data_bps", bus.data_bps},
                       {"iso_mode", bus.iso_mode},
                       {"resistance_enabled", bus.resistance_enabled}});
    }
    robot["buses"] = std::move(buses);
    if (config.hardware->imu) {
      robot["imu"] = {{"hardware_id", config.hardware->imu->hardware_id},
                      {"baudrate", config.hardware->imu->baudrate}};
    }
  }
  Json runtime = {
      {"control_hz", config.control_hz},
      {"damping", {{"kd", JointMap(config.joint_names, config.damping_kd)}}},
      {"safety",
       {{"joint_velocity_limits",
         JointMap(config.joint_names, config.joint_velocity_limits)},
        {"torque_limits", JointMap(config.joint_names, config.torque_limits)},
        {"target_velocity_limits",
         JointMap(config.joint_names, config.target_velocity_limits)},
        {"command_limits",
         {{"kp", JointMap(config.joint_names, config.max_kp)},
          {"kd", JointMap(config.joint_names, config.max_kd)},
          {"tau_ff", JointMap(config.joint_names, config.max_tau_ff)}}},
        {"timeouts",
         {{"command_us", config.timeouts.command_us},
          {"source_state_us", config.timeouts.source_state_us},
          {"feedback_us", config.timeouts.feedback_us},
          {"imu_us", config.timeouts.imu_us},
          {"supervisor_us", config.timeouts.supervisor_us}}}}},
      {"boot",
       {{"frequency_grace_us", config.boot.frequency_grace_us},
        {"healthy_window_us", config.boot.healthy_window_us},
        {"deadline_us", config.boot.deadline_us},
        {"minimum_frequency_hz", config.boot.minimum_frequency_hz}}},
      {"recovery",
       {{"healthy_window_us", config.recovery.healthy_window_us},
        {"minimum_frequency_hz", config.recovery.minimum_frequency_hz}}},
      {"imu_required", config.imu_required},
      {"continuity",
       {{"position_delta",
         JointMap(config.joint_names, config.continuity.position_delta)},
        {"velocity_delta",
         JointMap(config.joint_names, config.continuity.velocity_delta)},
        {"torque_delta",
         JointMap(config.joint_names, config.continuity.torque_delta)}}},
      {"state_window_capacity", config.state_window_capacity}};
  // A disabled section is omitted: its absence is the documented opt-in state,
  // so adding guessed values here would change every deployment identity
  // without changing behavior. When enabled, the rates are part of identity.
  // The position-target bound is part of the default command contract; only
  // its disabled state is named, so keeping the default keeps the identity.
  if (!config.enforce_target_position_limits) {
    runtime["safety"]["enforce_target_position_limits"] = false;
  }
  // The entry guard is on by default; only its disabled state is named.
  if (!config.enforce_continuity) {
    runtime["continuity"]["enforce"] = false;
  }
  if (config.command_slew_limits.enabled) {
    runtime["safety"]["command_slew_limits"] = {
        {"position_rate", JointMap(config.joint_names,
                                   config.command_slew_limits.position_rate)},
        {"velocity_rate", JointMap(config.joint_names,
                                   config.command_slew_limits.velocity_rate)},
        {"torque_rate",
         JointMap(config.joint_names, config.command_slew_limits.torque_rate)}};
  }
  return {
      {"schema_version", config.schema_version},
      {"deployment", config.deployment},
      {"backend", config.backend},
      {"robot", std::move(robot)},
      {"runtime", std::move(runtime)},
      {"telemetry",
       {{"level", LogLevelName(config.telemetry.level)},
        {"directory", config.telemetry.directory.string()},
        {"rotate_bytes", config.telemetry.rotate_bytes},
        {"retained_files", config.telemetry.retained_files},
        {"queue_capacity", config.telemetry.queue_capacity},
        {"recorder",
         {{"enabled", config.telemetry.recorder.enabled},
          {"sample_hz", config.telemetry.recorder.sample_hz},
          {"queue_capacity", config.telemetry.recorder.queue_capacity},
          {"directory", config.telemetry.recorder.directory.string()}}}}},
      {"dds",
       {{"domain", config.dds.domain}, {"interface", config.dds.interface}}}};
}

}  // namespace

const char *LogLevelName(LogLevel level) noexcept {
  switch (level) {
    case LogLevel::Trace:
      return "TRACE";
    case LogLevel::Debug:
      return "DEBUG";
    case LogLevel::Info:
      return "INFO";
    case LogLevel::Warning:
      return "WARNING";
    case LogLevel::Error:
      return "ERROR";
    case LogLevel::Fatal:
      return "FATAL";
  }
  return "UNKNOWN";
}

ConfigError::ConfigError(std::string field_path, std::string message)
    : std::runtime_error(field_path + ": " + message),
      field_path_(std::move(field_path)) {}

RuntimeConfig LoadConfig(const std::filesystem::path &path) {
  return LoadConfig(path, ConfigOverrides{});
}

RuntimeConfig LoadConfig(const std::filesystem::path &path,
                         const ConfigOverrides &overrides) {
  const Json document = detail::LoadDocument(path);

  RuntimeConfig config;
  const std::uint64_t schema_version =
      PositiveInteger(Member(document, "schema_version", ""), "schema_version",
                      std::numeric_limits<std::uint32_t>::max());
  if (schema_version != 1U) {
    Fail("schema_version", "must equal 1");
  }
  config.schema_version = static_cast<std::uint32_t>(schema_version);

  // The run schema closes its top-level object. Unknown keys are typos, not
  // extension points; the retired single-file and split shapes keep their own
  // diagnostics so an old file says what to migrate rather than just "unknown".
  static constexpr auto kRunKeys = {"schema_version",
                                    "robot_instance",
                                    "runtime",
                                    "application",
                                    "input",
                                    "telemetry",
                                    "dds",
                                    "parallel_control_space",
                                    "joint_position_limits",
                                    "parallel_feedback_skew_us",
                                    "parallel_control_profiles"};
  for (auto it = document.begin(); it != document.end(); ++it) {
    const auto &key = it.key();
    bool allowed = false;
    for (const auto *candidate : kRunKeys) {
      allowed = allowed || key == candidate;
    }
    if (allowed) continue;
    if (key == "robot") {
      Fail("robot",
           "inline robot configuration is no longer supported; use "
           "robot_instance");
    }
    if (key == "backend" && it.value() == "fake") continue;
    if (key == "backend" || key == "deployment" || key == "simulation") {
      Fail(key, "is not supported here; use --simulation PATH for simulation");
    }
    Fail(key, "is not supported");
  }

  auto layers = detail::ReadRobotLayers(document, path, overrides);
  // The active profile owns the named maps and sections. Everything below,
  // including the identity, reads the document the profile produced.
  const Json &run = layers.run;
  config.backend = layers.backend;
  config.urdf_path = layers.urdf_path;
  if (const auto input = run.find("input");
      input != run.end() && input->is_object()) {
    if (const auto bindings = input->find("bindings");
        bindings != input->end() && bindings->is_object()) {
      const auto bench = bindings->find("bench");
      if (bench != bindings->end()) {
        if (!bench->is_string()) {
          Fail("input.bindings.bench", "must be a printable non-space key");
        }
        const auto &key = bench->get_ref<const std::string &>();
        if (key.size() != 1 || key[0] < '!' || key[0] > '~') {
          Fail("input.bindings.bench", "must be a printable non-space key");
        }
        config.bench_key = key[0];
      }
      for (auto it = bindings->begin(); it != bindings->end(); ++it) {
        if (it.key() != "bench" && it->is_string() &&
            it->get_ref<const std::string &>() ==
                std::string_view(&config.bench_key, 1)) {
          Fail("input.bindings.bench", "is already bound to " + it.key());
        }
      }
    }
  }
  config.deployment = layers.deployment;
  const bool real_deployment = config.deployment == "real";
  const bool simulation_deployment = config.deployment == "simulation";
  const Json &robot = layers.robot;
  const Json &units = ObjectMember(robot, "units", "robot");
  if (StringMember(units, "position", "robot.units") != "rad") {
    Fail("robot.units.position", "must equal rad");
  }
  if (StringMember(units, "velocity", "robot.units") != "rad_s") {
    Fail("robot.units.velocity", "must equal rad_s");
  }
  if (StringMember(units, "torque", "robot.units") != "Nm") {
    Fail("robot.units.torque", "must equal Nm");
  }
  const Json &joints = Member(robot, "joints", "robot");

  // A real deployment names its hardware explicitly. The tables are parsed here
  // with the joint order they belong to, so the runtime and the tools consume
  // one definition of the machine instead of two.
  std::optional<HardwareConfig> hardware;
  std::unordered_set<std::string> seen_bus_names;
  std::unordered_set<std::string> seen_endpoints;
  const auto buses_member = robot.find("buses");
  if (buses_member != robot.end()) {
    if (!buses_member->is_array() || buses_member->empty()) {
      Fail("robot_instance.buses", "must be a non-empty array");
    }
    hardware.emplace();
    for (std::size_t index = 0; index < buses_member->size(); ++index) {
      const std::string path =
          "robot_instance.buses[" + std::to_string(index) + "]";
      const Json &bus = (*buses_member)[index];
      if (!bus.is_object()) {
        Fail(path, "must be an object");
      }
      RejectUnknown(
          bus, path,
          {"name", "device_type", "device_index", "channel", "arbitration_bps",
           "data_bps", "iso_mode", "resistance_enabled"});
      BusConfig parsed;
      parsed.name = StringMember(bus, "name", path);
      if (parsed.name.empty() || parsed.name.size() > protocol::kMaxNameBytes) {
        Fail(path + ".name", "must contain 1 to 64 bytes");
      }
      if (!seen_bus_names.insert(parsed.name).second) {
        Fail(path + ".name", "must be unique");
      }
      parsed.device_type = static_cast<std::uint32_t>(PositiveInteger(
          Member(bus, "device_type", path), path + ".device_type",
          std::numeric_limits<std::uint32_t>::max()));
      parsed.device_index = static_cast<std::uint32_t>(IntegerInRange(
          Member(bus, "device_index", path), path + ".device_index", 0,
          std::numeric_limits<std::uint32_t>::max()));
      parsed.channel = static_cast<std::uint32_t>(IntegerInRange(
          Member(bus, "channel", path), path + ".channel", 0, 1));
      parsed.arbitration_bps = static_cast<std::uint32_t>(PositiveInteger(
          Member(bus, "arbitration_bps", path), path + ".arbitration_bps",
          std::numeric_limits<std::uint32_t>::max()));
      parsed.data_bps = static_cast<std::uint32_t>(
          PositiveInteger(Member(bus, "data_bps", path), path + ".data_bps",
                          std::numeric_limits<std::uint32_t>::max()));
      parsed.iso_mode = BoolMember(bus, "iso_mode", path);
      parsed.resistance_enabled = BoolMember(bus, "resistance_enabled", path);
      const std::string endpoint = std::to_string(parsed.device_type) + ":" +
                                   std::to_string(parsed.device_index) + ":" +
                                   std::to_string(parsed.channel);
      if (!seen_endpoints.insert(endpoint).second) {
        Fail(path, "duplicates the device/channel of another bus");
      }
      hardware->buses.push_back(std::move(parsed));
    }
  }
  std::unordered_set<std::string> seen_motor_addresses;
  std::vector<HardwareJointConfig> joint_mappings;
  joint_mappings.reserve(joints.size());
  config.joint_names.reserve(joints.size());
  for (std::size_t index = 0; index < joints.size(); ++index) {
    const std::string joint_path =
        "robot.joints[" + std::to_string(index) + "]";
    const Json &joint = joints[index];
    config.joint_names.push_back(StringMember(joint, "name", joint_path));
    config.position_min[index] =
        FiniteMember(joint, "position_min", joint_path);
    config.position_max[index] =
        FiniteMember(joint, "position_max", joint_path);

    if (real_deployment) {
      const auto model_path =
          "robot_model.actuators." + layers.actuator_names[index];
      const auto instance_path = "robot_instance.actuators." +
                                 layers.actuator_names[index] +
                                 ".encoder_offset";
      HardwareJointConfig mapping;
      mapping.name = std::move(layers.actuator_names[index]);
      mapping.bus = StringMember(joint, "bus", model_path);
      if (mapping.bus.empty()) {
        Fail(model_path + ".bus", "must not be empty");
      }
      mapping.motor_id = static_cast<std::uint32_t>(
          IntegerInRange(Member(joint, "motor_id", model_path),
                         model_path + ".motor_id", 1, 31));
      const double direction = FiniteMember(joint, "direction", model_path);
      if (direction != 1.0 && direction != -1.0) {
        Fail(model_path + ".direction", "must equal -1 or 1");
      }
      mapping.direction = direction > 0.0 ? 1 : -1;
      mapping.reduction_ratio =
          FiniteMember(joint, "reduction_ratio", model_path);
      if (mapping.reduction_ratio <= 0.0) {
        Fail(model_path + ".reduction_ratio", "must be positive");
      }
      mapping.encoder_offset =
          FiniteMember(joint, "encoder_offset", instance_path);
      mapping.torque_constant =
          FiniteMember(joint, "torque_constant", model_path);
      if (mapping.torque_constant <= 0.0) {
        Fail(model_path + ".torque_constant", "must be positive");
      }
      if (!seen_bus_names.count(mapping.bus)) {
        Fail(model_path + ".bus", "does not name a configured bus");
      }
      const std::string address =
          mapping.bus + ":" + std::to_string(mapping.motor_id);
      if (!seen_motor_addresses.insert(address).second) {
        Fail(model_path + ".motor_id",
             "duplicates another actuator on the same bus");
      }
      joint_mappings.push_back(std::move(mapping));
    }
  }

  if (hardware) {
    hardware->joints = std::move(joint_mappings);
  }
  config.parallel_bindings = std::move(layers.parallel_bindings);
  config.logical_joint_names = std::move(layers.logical_joint_names);

  const auto imu_member = robot.find("imu");
  if (imu_member != robot.end()) {
    constexpr auto field = "robot_instance.imu";
    if (!imu_member->is_object()) Fail(field, "must be an object");
    RejectUnknown(*imu_member, field, {"hardware_id", "baudrate"});
    ImuConfig imu;
    imu.hardware_id = StringMember(*imu_member, "hardware_id", field);
    if (imu.hardware_id.empty() || imu.hardware_id.size() > 128 ||
        imu.hardware_id.find('\0') != std::string::npos) {
      Fail("robot_instance.imu.hardware_id",
           "must contain 1 to 128 bytes without NUL bytes");
    }
    if (!CanonicalImuHardwareId(imu.hardware_id)) {
      Fail("robot_instance.imu.hardware_id",
           "must be USB VID:PID=<four lowercase hex digits>:<four lowercase "
           "hex digits> SNR=<nonempty printable ASCII without spaces>");
    }
    imu.baudrate = static_cast<std::uint32_t>(PositiveInteger(
        Member(*imu_member, "baudrate", field), "robot_instance.imu.baudrate",
        std::numeric_limits<std::uint32_t>::max()));
    hardware->imu = std::move(imu);
  }
  config.hardware = std::move(hardware);

  const Json &runtime = ObjectMember(run, "runtime", "");
  config.control_hz = FiniteMember(runtime, "control_hz", "runtime");
  if (config.control_hz <= 0.0 || config.control_hz > 1'000'000.0) {
    Fail("runtime.control_hz", "must be in (0, 1000000]");
  }
  const double control_period_us = 1'000'000.0 / config.control_hz;
  if (!std::isfinite(control_period_us) ||
      control_period_us >= std::ldexp(1.0, 64)) {
    Fail("runtime.control_hz", "produces an out-of-range control period");
  }
  config.control_period_us =
      static_cast<protocol::TimeUs>(std::round(control_period_us));
  if (config.control_period_us == 0U) {
    Fail("runtime.control_hz", "produces a zero control period");
  }

  const Json &damping = ObjectMember(runtime, "damping", "runtime");
  ReadJointMap(Member(damping, "kd", "runtime.damping"), "runtime.damping.kd",
               config.joint_names, JointValueRule::Positive, config.damping_kd);
  const Json &safety = ObjectMember(runtime, "safety", "runtime");
  // A misspelled section name must not silently disable it: the safety object
  // is closed over exactly the keys this loader (and the run schema) accepts.
  RejectUnknown(safety, "runtime.safety",
                {"joint_velocity_limits", "torque_limits",
                 "target_velocity_limits", "enforce_target_position_limits",
                 "command_limits", "timeouts", "command_slew_limits"});
  ReadJointMap(Member(safety, "joint_velocity_limits", "runtime.safety"),
               "runtime.safety.joint_velocity_limits", config.joint_names,
               JointValueRule::Positive, config.joint_velocity_limits);
  ReadJointMap(Member(safety, "torque_limits", "runtime.safety"),
               "runtime.safety.torque_limits", config.joint_names,
               JointValueRule::Positive, config.torque_limits);
  for (std::size_t i = 0; i < config.joint_count(); ++i) {
    const auto &name = config.joint_names[i];
    if (config.joint_velocity_limits[i] > layers.velocity_limit[i]) {
      Fail("runtime.safety.joint_velocity_limits." + name,
           "exceeds the model velocity limit");
    }
    if (config.torque_limits[i] > layers.torque_limit[i]) {
      Fail("runtime.safety.torque_limits." + name,
           "exceeds the model torque limit");
    }
  }
  ReadJointMap(Member(safety, "target_velocity_limits", "runtime.safety"),
               "runtime.safety.target_velocity_limits", config.joint_names,
               JointValueRule::Positive, config.target_velocity_limits);
  // Absent means enabled: an older deployment keeps the position bound.
  if (safety.contains("enforce_target_position_limits")) {
    config.enforce_target_position_limits =
        BoolMember(safety, "enforce_target_position_limits", "runtime.safety");
  }
  const Json &command_limits =
      ObjectMember(safety, "command_limits", "runtime.safety");
  ReadJointMap(Member(command_limits, "kp", "runtime.safety.command_limits"),
               "runtime.safety.command_limits.kp", config.joint_names,
               JointValueRule::NonNegative, config.max_kp);
  ReadJointMap(Member(command_limits, "kd", "runtime.safety.command_limits"),
               "runtime.safety.command_limits.kd", config.joint_names,
               JointValueRule::NonNegative, config.max_kd);
  ReadJointMap(
      Member(command_limits, "tau_ff", "runtime.safety.command_limits"),
      "runtime.safety.command_limits.tau_ff", config.joint_names,
      JointValueRule::Positive, config.max_tau_ff);
  for (std::size_t i = 0; i < config.joint_count(); ++i) {
    if (config.max_tau_ff[i] > config.torque_limits[i]) {
      Fail("runtime.safety.command_limits.tau_ff." + config.joint_names[i],
           "exceeds the joint torque limit");
    }
  }
  // In-session slew bounds are optional. Their absence leaves the machine with
  // only the per-command bounds above, which is the documented behavior of a
  // deployment that has not signed per-unit rates yet; this loader never
  // invents them from torque limits or control period.
  if (safety.contains("command_slew_limits")) {
    constexpr auto slew_path = "runtime.safety.command_slew_limits";
    const Json &slew =
        ObjectMember(safety, "command_slew_limits", "runtime.safety");
    RejectUnknown(slew, slew_path,
                  {"position_rate", "velocity_rate", "torque_rate"});
    config.command_slew_limits.enabled = true;
    ReadJointMap(Member(slew, "position_rate", slew_path),
                 std::string(slew_path) + ".position_rate", config.joint_names,
                 JointValueRule::Positive,
                 config.command_slew_limits.position_rate);
    ReadJointMap(Member(slew, "velocity_rate", slew_path),
                 std::string(slew_path) + ".velocity_rate", config.joint_names,
                 JointValueRule::Positive,
                 config.command_slew_limits.velocity_rate);
    ReadJointMap(Member(slew, "torque_rate", slew_path),
                 std::string(slew_path) + ".torque_rate", config.joint_names,
                 JointValueRule::Positive,
                 config.command_slew_limits.torque_rate);
  }

  const Json &timeouts = ObjectMember(safety, "timeouts", "runtime.safety");
  config.timeouts.command_us =
      PositiveIntegerMember(timeouts, "command_us", "runtime.safety.timeouts");
  config.timeouts.source_state_us = PositiveIntegerMember(
      timeouts, "source_state_us", "runtime.safety.timeouts");
  config.timeouts.feedback_us =
      PositiveIntegerMember(timeouts, "feedback_us", "runtime.safety.timeouts");
  config.timeouts.imu_us =
      PositiveIntegerMember(timeouts, "imu_us", "runtime.safety.timeouts");
  config.timeouts.supervisor_us = PositiveIntegerMember(
      timeouts, "supervisor_us", "runtime.safety.timeouts");

  const Json &boot = ObjectMember(runtime, "boot", "runtime");
  config.boot.frequency_grace_us =
      PositiveIntegerMember(boot, "frequency_grace_us", "runtime.boot");
  config.boot.healthy_window_us =
      PositiveIntegerMember(boot, "healthy_window_us", "runtime.boot");
  config.boot.deadline_us =
      PositiveIntegerMember(boot, "deadline_us", "runtime.boot");
  config.boot.minimum_frequency_hz =
      FiniteMember(boot, "minimum_frequency_hz", "runtime.boot");
  if (config.boot.minimum_frequency_hz <= 0.0 ||
      config.boot.minimum_frequency_hz > config.control_hz) {
    Fail("runtime.boot.minimum_frequency_hz",
         "must be positive and no greater than control_hz");
  }
  if (config.boot.frequency_grace_us >
          std::numeric_limits<protocol::TimeUs>::max() -
              config.boot.healthy_window_us ||
      config.boot.deadline_us <=
          config.boot.frequency_grace_us + config.boot.healthy_window_us) {
    Fail("runtime.boot.deadline_us",
         "must exceed frequency_grace_us plus healthy_window_us");
  }

  const Json &recovery = ObjectMember(runtime, "recovery", "runtime");
  config.recovery.healthy_window_us =
      PositiveIntegerMember(recovery, "healthy_window_us", "runtime.recovery");
  config.recovery.minimum_frequency_hz =
      FiniteMember(recovery, "minimum_frequency_hz", "runtime.recovery");
  if (config.recovery.minimum_frequency_hz <= 0.0 ||
      config.recovery.minimum_frequency_hz > config.control_hz) {
    Fail("runtime.recovery.minimum_frequency_hz",
         "must be positive and no greater than control_hz");
  }
  config.imu_required = BoolMember(runtime, "imu_required", "runtime");
  if (real_deployment && config.imu_required &&
      (!config.hardware || !config.hardware->imu)) {
    Fail("robot_instance.imu", "is required when runtime.imu_required is true");
  }

  const Json &continuity = ObjectMember(runtime, "continuity", "runtime");
  ReadJointMap(Member(continuity, "position_delta", "runtime.continuity"),
               "runtime.continuity.position_delta", config.joint_names,
               JointValueRule::NonNegative, config.continuity.position_delta);
  ReadJointMap(Member(continuity, "velocity_delta", "runtime.continuity"),
               "runtime.continuity.velocity_delta", config.joint_names,
               JointValueRule::NonNegative, config.continuity.velocity_delta);
  ReadJointMap(Member(continuity, "torque_delta", "runtime.continuity"),
               "runtime.continuity.torque_delta", config.joint_names,
               JointValueRule::NonNegative, config.continuity.torque_delta);
  // Absent means enabled: an older deployment keeps the entry guard.
  if (continuity.contains("enforce")) {
    config.enforce_continuity =
        BoolMember(continuity, "enforce", "runtime.continuity");
  }
  config.state_window_capacity = static_cast<std::size_t>(PositiveIntegerMember(
      runtime, "state_window_capacity", "runtime", 8192U));
  const auto required_samples =
      config.timeouts.source_state_us / config.control_period_us +
      (config.timeouts.source_state_us % config.control_period_us != 0U ? 1U
                                                                        : 0U);
  if (config.state_window_capacity < required_samples) {
    Fail("runtime.state_window_capacity",
         "must cover the source-state timeout at control_hz");
  }

  const Json &telemetry = ObjectMember(run, "telemetry", "");
  config.telemetry.level =
      ParseLogLevel(StringMember(telemetry, "level", "telemetry"));
  config.telemetry.directory =
      StringMember(telemetry, "directory", "telemetry");
  if (config.telemetry.directory.empty()) {
    Fail("telemetry.directory", "must not be empty");
  }
  config.telemetry.rotate_bytes =
      PositiveIntegerMember(telemetry, "rotate_bytes", "telemetry");
  config.telemetry.retained_files = static_cast<std::uint32_t>(
      PositiveIntegerMember(telemetry, "retained_files", "telemetry",
                            std::numeric_limits<std::uint32_t>::max()));
  config.telemetry.queue_capacity = static_cast<std::size_t>(
      PositiveIntegerMember(telemetry, "queue_capacity", "telemetry",
                            std::numeric_limits<std::uint32_t>::max()));

  // The recorder's own section. Its directory defaults to the log directory of
  // the same document, because a deployment that keeps one keeps the other next
  // to it; an explicit value overrides that.
  // The section is optional: a document that does not carry it describes a
  // deployment that does not record, with the sample rate, queue capacity and
  // directory the schema states as its defaults, and an explicit
  // `{"enabled": false}` means the same thing.
  config.telemetry.recorder.directory = config.telemetry.directory;
  const auto recorder_entry = telemetry.find("recorder");
  if (recorder_entry != telemetry.end()) {
    const Json &recorder = *recorder_entry;
    const Json &recorder_enabled =
        Member(recorder, "enabled", "telemetry.recorder");
    if (!recorder_enabled.is_boolean()) {
      Fail("telemetry.recorder.enabled", "must be a boolean");
    }
    config.telemetry.recorder.enabled = recorder_enabled.get<bool>();
    config.telemetry.recorder.sample_hz = static_cast<std::uint32_t>(
        PositiveIntegerMember(recorder, "sample_hz", "telemetry.recorder",
                              std::numeric_limits<std::uint32_t>::max()));
    if (static_cast<double>(config.telemetry.recorder.sample_hz) >
        config.control_hz) {
      // A sampling rate above the control rate would ask for ticks that do not
      // exist; the recorder's period is derived from this and the control
      // period.
      Fail("telemetry.recorder.sample_hz",
           "must not exceed runtime.control_hz");
    }
    // The recorder samples a whole number of control ticks, so the two rates
    // have to divide each other exactly. A rate that would need a fraction of a
    // tick - 200 Hz on a 500 Hz loop is one sample per 2.5 ticks - is refused
    // here instead of being rounded into a run that records another rate than
    // the one the file declares, with the requested sampling phase drifting
    // against the loop.
    const auto sample_period_us = static_cast<protocol::TimeUs>(
        std::llround(1'000'000.0 /
                     static_cast<double>(config.telemetry.recorder.sample_hz)));
    if (sample_period_us == 0 ||
        sample_period_us % config.control_period_us != 0) {
      Fail("telemetry.recorder.sample_hz",
           "must divide runtime.control_hz exactly: the recorder samples a "
           "whole number of control ticks");
    }
    config.telemetry.recorder.queue_capacity = static_cast<std::size_t>(
        PositiveIntegerMember(recorder, "queue_capacity", "telemetry.recorder",
                              std::numeric_limits<std::uint32_t>::max()));
    const Json &recorder_directory =
        Member(recorder, "directory", "telemetry.recorder");
    if (recorder_directory.is_null()) {
      config.telemetry.recorder.directory = config.telemetry.directory;
    } else if (recorder_directory.is_string() &&
               !recorder_directory.get<std::string>().empty()) {
      config.telemetry.recorder.directory =
          recorder_directory.get<std::string>();
    } else {
      Fail("telemetry.recorder.directory",
           "must be a non-empty string or null");
    }
  }

  const Json &dds = ObjectMember(run, "dds", "");
  const Json &domain = Member(dds, "domain", "dds");
  config.dds.domain = static_cast<std::uint32_t>(
      IntegerInRange(domain, "dds.domain", 0U, kMaxDdsDomain));
  config.dds.interface = StringMember(dds, "interface", "dds");
  if (config.dds.interface.empty()) {
    Fail("dds.interface", "must not be empty");
  }
  if (overrides.dds_domain) {
    // An override is held to the same bound as the file, and it is applied here
    // so that the digest below covers the configuration in effect instead of
    // the one on disk.
    if (*overrides.dds_domain > kMaxDdsDomain) {
      Fail("dds.domain", "is outside the supported range");
    }
    config.dds.domain = *overrides.dds_domain;
  }

  if (simulation_deployment)
    config.simulation = ReadSimulation(layers.simulation, config);
  Json canonical = CanonicalConfig(config);
  canonical["robot_model"] = std::move(layers.model);
  if (config.backend == "real") {
    canonical["bench_key"] = std::string(1, config.bench_key);
  }
  // The control choice and pair timing are run-owned, so they must be carried
  // into the digest explicitly rather than silently dropping out of the
  // effective configuration identity. The maps are rebuilt in binding order,
  // so a reordered file cannot change the identity of the same machine.
  if (!config.parallel_bindings.empty()) {
    Json selection = Json::object();
    Json skews = Json::object();
    for (const ParallelBindingConfig &binding : config.parallel_bindings) {
      selection[binding.name] =
          binding.control_space == ParallelControlSpace::DirectMotor
              ? "direct_motor"
              : "logical_joint";
      skews[binding.name] = binding.max_feedback_skew_us;
    }
    canonical["parallel_control_space"] = std::move(selection);
    // Receive-skew limits are a Real timing property. A Sim binding run still
    // carries its selection and channel layout into the identity.
    if (config.backend == "real")
      canonical["parallel_feedback_skew_us"] = std::move(skews);
  }
  if (config.simulation)
    canonical["simulation"] = CanonicalSimulation(
        *config.simulation,
        config.logical_joint_names.empty() ? config.joint_names
                                           : config.logical_joint_names,
        config.parallel_bindings);
  config.config_id = Sha256(canonical.dump());
  config.layout_id = Sha256(Json(config.joint_names).dump());
  return config;
}

}  // namespace irmv::configuration
