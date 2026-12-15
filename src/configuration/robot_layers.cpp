#include "robot_layers.hpp"

#include <algorithm>
#include <array>
#include <unordered_map>
#include <unordered_set>

#include "parse_helpers.hpp"

namespace irmv::configuration::detail {
namespace {

void CheckKeys(const Json &value, const std::string &path,
               std::initializer_list<const char *> keys) {
  if (!value.is_object()) Fail(path, "must be an object");
  for (auto it = value.begin(); it != value.end(); ++it) {
    if (std::find(keys.begin(), keys.end(), it.key()) == keys.end()) {
      Fail(path + "." + it.key(), "is not supported");
    }
  }
}

std::string Nonempty(const Json &object, const char *key,
                     const std::string &path) {
  auto text = StringMember(object, key, path);
  if (text.empty() || text.find('\0') != std::string::npos) {
    Fail(path.empty() ? key : path + "." + key,
         "must be nonempty without NUL bytes");
  }
  return text;
}

void ValidateMotorParameters(const Json &record, const std::string &path) {
  if (FiniteMember(record, "torque_constant", path) <= 0.0) {
    Fail(path + ".torque_constant", "must be positive");
  }
  if (record.contains("current_sense_gain")) {
    const double gain = FiniteMember(record, "current_sense_gain", path);
    if (gain != 20.0 && gain != 40.0) {
      Fail(path + ".current_sense_gain", "must be 20 or 40 V/V");
    }
  }
  if (record.contains("torque_slew_rate_nm_s") &&
      FiniteMember(record, "torque_slew_rate_nm_s", path) <= 0.0) {
    Fail(path + ".torque_slew_rate_nm_s", "must be positive");
  }
}

void CheckVersion(const Json &document, const char *path) {
  IntegerInRange(Member(document, "schema_version", path),
                 std::string(path) + ".schema_version", 1, 1);
}

template <std::size_t N>
std::array<double, N> Coordinates(const Json &object, const char *key,
                                  const std::string &path) {
  const auto &value = Member(object, key, path);
  const auto field = path + "." + key;
  if (!value.is_array() || value.size() != N) {
    Fail(field, "has the wrong coordinate count");
  }
  std::array<double, N> result;
  for (std::size_t i = 0; i < N; ++i) {
    result[i] = FiniteNumber(value[i], field + "[" + std::to_string(i) + "]");
  }
  return result;
}

struct Bounds {
  double minimum;
  double maximum;
  double velocity;
  double torque;
};

using BoundMap = std::unordered_map<std::string, Bounds>;

const Bounds &FindBounds(const BoundMap &bounds, const std::string &name,
                         const std::string &path) {
  const auto it = bounds.find(name);
  if (it == bounds.end()) Fail(path, "unknown axis: " + name);
  return it->second;
}

// The two names of a binding keep the binding's own order. They are validated
// as joint names so a motor label cannot carry a shape the rest of the
// configuration would reject elsewhere.
std::array<std::string, 2> Names(const Json &binding, const char *key,
                                 const std::string &path) {
  const auto &value = Member(binding, key, path);
  const auto field = path + "." + key;
  if (!value.is_array() || value.size() != 2 || !value[0].is_string() ||
      !value[1].is_string()) {
    Fail(field, "must name two axes");
  }
  std::array<std::string, 2> names{value[0].get<std::string>(),
                                   value[1].get<std::string>()};
  for (const std::string &name : names) {
    ValidateJointName(name, field);
  }
  if (names[0] == names[1]) {
    Fail(field, "must name two different axes");
  }
  return names;
}

void ReadGeometry(Json &value, const std::string &path,
                  ParallelBindingConfig &config) {
  CheckKeys(value, path, {"rods", "roll_origin", "seed"});
  config.geometry.roll_origin = Coordinates<3>(value, "roll_origin", path);
  config.seed = Coordinates<2>(value, "seed", path);
  const auto &rods = Member(value, "rods", path);
  if (!rods.is_array() || rods.size() != 2) {
    Fail(path + ".rods", "must contain two rods in actuator order");
  }
  for (std::size_t i = 0; i < 2; ++i) {
    auto &source = value.at("rods")[i];
    auto &rod = config.geometry.rods[i];
    const auto field = path + ".rods[" + std::to_string(i) + "]";
    CheckKeys(source, field,
              {"pivot", "crank_cos", "crank_sin", "foot_attachment", "length",
               "branch"});
    rod.pivot = Coordinates<3>(source, "pivot", field);
    rod.crank_cos = Coordinates<3>(source, "crank_cos", field);
    rod.crank_sin = Coordinates<3>(source, "crank_sin", field);
    rod.foot_attachment = Coordinates<3>(source, "foot_attachment", field);
    rod.length = FiniteMember(source, "length", field);
    const double branch = FiniteMember(source, "branch", field);
    if (branch != -1 && branch != 1) Fail(field + ".branch", "must be ±1");
    rod.branch = static_cast<int>(branch);
    source = {
        {"pivot", rod.pivot},         {"crank_cos", rod.crank_cos},
        {"crank_sin", rod.crank_sin}, {"foot_attachment", rod.foot_attachment},
        {"length", rod.length},       {"branch", rod.branch}};
  }
  value["roll_origin"] = config.geometry.roll_origin;
  value["seed"] = config.seed;
  const auto neutral = kinematics::SolveActuators(config.geometry, config.seed);
  if (!neutral) Fail(path, "seed does not close on a nonsingular branch");
  for (std::size_t i = 0; i < 2; ++i) {
    if (neutral->actuators[i] < config.actuator_min[i] ||
        neutral->actuators[i] > config.actuator_max[i]) {
      Fail(path + ".seed", "maps outside actuator position bounds");
    }
  }
}

// The preparation physics is not a control parameter, but a malformed block
// must fail here instead of being silently dropped: the launcher binds it to
// the prepared asset manifest, so accepting nonsense would hide drift between
// the simulation document and the asset it describes.
void ValidatePhysics(const Json &physics, const std::string &path) {
  CheckKeys(physics, path,
            {"name", "leg_armature", "foot_armature", "joint_damping",
             "joint_frictionloss", "contact_friction", "ground_clearance_m",
             "self_collision", "note"});
  for (const auto *key : {"leg_armature", "foot_armature", "joint_damping",
                          "joint_frictionloss", "ground_clearance_m"}) {
    if (FiniteMember(physics, key, path) < 0.0) {
      Fail(path + "." + key, "must be non-negative");
    }
  }
  const auto &friction = Member(physics, "contact_friction", path);
  const std::string friction_path = path + ".contact_friction";
  if (!friction.is_array() || friction.size() != 3) {
    Fail(friction_path, "must contain three friction coefficients");
  }
  for (std::size_t index = 0; index < friction.size(); ++index) {
    if (FiniteNumber(friction[index],
                     friction_path + "[" + std::to_string(index) + "]") < 0.0) {
      Fail(friction_path + "[" + std::to_string(index) + "]",
           "must be non-negative");
    }
  }
  if (!Member(physics, "self_collision", path).is_boolean()) {
    Fail(path + ".self_collision", "must be a boolean");
  }
  if (physics.contains("name")) {
    static_cast<void>(Nonempty(physics, "name", path));
  }
  if (physics.contains("note")) {
    const auto note = StringMember(physics, "note", path);
    if (note.find('\0') != std::string::npos) {
      Fail(path + ".note", "must not contain NUL bytes");
    }
  }
}

// XML references belong to the selected simulation document.
Json ReadSimulationLayers(const std::filesystem::path &simulation_path) {
  auto simulation = LoadDocument(simulation_path);
  CheckVersion(simulation, "simulation");
  CheckKeys(simulation, "simulation",
            {"schema_version", "socket_directory", "engine", "engine_sha256",
             "physics_dt_us", "host_startup_timeout_us",
             "host_phase_timeout_us", "model_path", "asset_sha256", "base_body",
             "imu_site", "weld_name", "initial_base_position",
             "initial_base_quaternion", "initial_joint_position",
             "joint_mapping", "parallel_channels", "physics"});
  if (simulation.contains("physics")) {
    const Json &physics = simulation.at("physics");
    if (!physics.is_object()) {
      Fail("simulation.physics", "must be an object");
    }
    ValidatePhysics(physics, "simulation.physics");
    simulation.erase("physics");
  }
  simulation["model_path"] =
      ResolvePath(simulation_path,
                  Nonempty(simulation, "model_path", "simulation"))
          .string();
  simulation.erase("schema_version");
  return simulation;
}

// A bus, actuator or IMU entry belongs to the model when it is a fixed
// property of that model revision. The instance only binds the device indices
// and records per-unit calibration, so a non-Real layer must not carry the
// model-owned hardware tables at all.
void CheckRealOnly(const Json &document, const char *layer, const char *key) {
  if (!document.contains(key)) return;
  Fail(std::string(layer) + "." + key, "requires the Real backend");
}

const char *ControlSpaceName(ParallelControlSpace space) noexcept {
  return space == ParallelControlSpace::DirectMotor ? "direct_motor"
                                                    : "logical_joint";
}

// Profiles are structural data at this point: their sections are handed to the
// ordinary run parser after substitution, so the only rules here are the shape
// of the array and which sections a profile may replace.
void CheckOverrideKeys(const Json &overrides, const std::string &path) {
  CheckKeys(overrides, path,
            {"joint_position_limits", "runtime", "application"});
  if (overrides.contains("joint_position_limits") &&
      !overrides.at("joint_position_limits").is_object()) {
    Fail(path + ".joint_position_limits", "must be an object");
  }
  if (overrides.contains("runtime")) {
    const Json &runtime = overrides.at("runtime");
    CheckKeys(runtime, path + ".runtime", {"damping", "safety", "continuity"});
    for (auto it = runtime.begin(); it != runtime.end(); ++it) {
      if (!it->is_object()) {
        Fail(path + ".runtime." + it.key(), "must be an object");
      }
    }
  }
  if (overrides.contains("application")) {
    const Json &application = overrides.at("application");
    CheckKeys(application, path + ".application", {"initialization", "policy"});
    for (auto it = application.begin(); it != application.end(); ++it) {
      if (!it->is_object()) {
        Fail(path + ".application." + it.key(), "must be an object");
      }
    }
  }
}

// A profile is a selection of the model's bindings even while it is dormant.
// Its key set must be exact, but its overrides stay out of the effective
// configuration hash unless the profile is selected.
void ValidateProfileBindingNames(
    const Json &run, const std::unordered_set<std::string> &binding_names) {
  const auto profiles = run.find("parallel_control_profiles");
  if (profiles == run.end()) {
    return;
  }
  for (std::size_t index = 0; index < profiles->size(); ++index) {
    const Json &selection = (*profiles)[index].at("selection");
    const std::string path =
        "parallel_control_profiles[" + std::to_string(index) + "].selection";
    for (auto it = selection.begin(); it != selection.end(); ++it) {
      if (!binding_names.count(it.key())) {
        Fail(path + "." + it.key(),
             "does not name a declared parallel binding");
      }
    }
    if (selection.size() != binding_names.size()) {
      Fail(path, "must name exactly the model's parallel bindings");
    }
  }
}

}  // namespace

Json ResolveParallelControlProfiles(const Json &raw_run) {
  Json run = raw_run;
  const auto profiles = run.find("parallel_control_profiles");
  if (profiles == run.end()) {
    return run;
  }
  constexpr auto path = "parallel_control_profiles";
  if (!profiles->is_array() || profiles->empty()) {
    Fail(path, "must be a nonempty array");
  }
  struct Entry {
    Json selection;
    Json overrides;
  };
  std::vector<Entry> entries;
  entries.reserve(profiles->size());
  for (std::size_t index = 0; index < profiles->size(); ++index) {
    const std::string entry_path =
        std::string(path) + "[" + std::to_string(index) + "]";
    const Json &entry = (*profiles)[index];
    if (!entry.is_object()) Fail(entry_path, "must be an object");
    CheckKeys(entry, entry_path, {"selection", "overrides"});
    const Json &selection = Member(entry, "selection", entry_path);
    if (!selection.is_object() || selection.empty()) {
      Fail(entry_path + ".selection", "must be a nonempty object");
    }
    for (auto it = selection.begin(); it != selection.end(); ++it) {
      if (!it->is_string() ||
          (it->get_ref<const std::string &>() != "direct_motor" &&
           it->get_ref<const std::string &>() != "logical_joint")) {
        Fail(entry_path + ".selection." + it.key(),
             "must be direct_motor or logical_joint");
      }
    }
    const Json &overrides = Member(entry, "overrides", entry_path);
    CheckOverrideKeys(overrides, entry_path + ".overrides");
    for (const Entry &existing : entries) {
      if (existing.selection == selection) {
        Fail(entry_path + ".selection",
             "duplicates the selection of an earlier profile");
      }
    }
    entries.push_back(Entry{selection, overrides});
  }

  Json selection = Json::object();
  const auto selected = run.find("parallel_control_space");
  if (selected != run.end()) {
    if (!selected->is_object()) {
      Fail("parallel_control_space", "must be an object");
    }
    selection = *selected;
  }
  bool all_logical = true;
  for (auto it = selection.begin(); it != selection.end(); ++it) {
    if (!it->is_string()) {
      Fail("parallel_control_space." + it.key(),
           "must be direct_motor or logical_joint");
    }
    const auto &space = it->get_ref<const std::string &>();
    if (space != "direct_motor" && space != "logical_joint") {
      Fail("parallel_control_space." + it.key(),
           "must be direct_motor or logical_joint");
    }
    all_logical = all_logical && space == "logical_joint";
  }
  // The base document already describes the all-logical layout; no profile is
  // consulted (and none can change the effective identity).
  if (all_logical) {
    return run;
  }
  const Entry *match = nullptr;
  for (const Entry &entry : entries) {
    if (entry.selection == selection) {
      match = &entry;
      break;
    }
  }
  if (match == nullptr) {
    Fail("parallel_control_profiles",
         "no profile declares an exact match for parallel_control_space");
  }
  // Replace the named maps and sections wholesale. A profile never merges
  // per-axis with the base maps: the selected profile owns those sections.
  const Json &overrides = match->overrides;
  if (overrides.contains("joint_position_limits")) {
    run["joint_position_limits"] = overrides.at("joint_position_limits");
  }
  if (overrides.contains("runtime")) {
    for (auto it = overrides.at("runtime").begin();
         it != overrides.at("runtime").end(); ++it) {
      run["runtime"][it.key()] = it.value();
    }
  }
  if (overrides.contains("application")) {
    for (auto it = overrides.at("application").begin();
         it != overrides.at("application").end(); ++it) {
      run["application"][it.key()] = it.value();
    }
  }
  return run;
}

RobotLayers ReadRobotLayers(const Json &raw_run,
                            const std::filesystem::path &run_path,
                            const ConfigOverrides &overrides) {
  constexpr auto kInstance = "robot_instance";
  constexpr auto kModel = "robot_model";
  if (raw_run.contains("robot")) {
    Fail("robot",
         "inline robot configuration is no longer supported; use "
         "robot_instance");
  }
  RobotLayers result;
  result.run = ResolveParallelControlProfiles(raw_run);
  const Json &run = result.run;
  const auto instance_path =
      ResolvePath(run_path, Nonempty(run, kInstance, ""));
  const auto instance = LoadDocument(instance_path);
  if (overrides.simulation_path) {
    result.backend = "sim";
  } else {
    CheckKeys(instance, kInstance,
              {"schema_version", kModel, "backend", "buses", "imu", "actuators",
               "simulation"});
    CheckVersion(instance, kInstance);
    // Read pre-migration deployments without rewriting calibrated files.
    result.backend = instance.contains("backend")
                         ? StringMember(instance, "backend", kInstance)
                         : "real";
    if (run.contains("backend")) {
      if (instance.contains("backend") && result.backend != "fake") {
        Fail("backend", "conflicts with legacy instance");
      }
      result.backend = "fake";
    }
  }
  if (result.backend != "real" && result.backend != "sim" &&
      result.backend != "fake") {
    Fail("robot_instance.backend", "must equal fake, real or sim");
  }
  const bool real = result.backend == "real";
  const bool sim = result.backend == "sim";
  result.deployment = real ? "real" : sim ? "simulation" : "fake_only";

  // A Sim unit may be launched from the same prepared asset as a Real unit, so
  // it accepts the Real wiring fields and drops them before validation: without
  // a host device they have no engine meaning and never reach the effective
  // configuration. Its run may also carry the Real receive-skew timing, which
  // is likewise dropped. Fake has no engine-side model facts and stays strict.
  if (!real) {
    if (sim) {
      result.run.erase("parallel_feedback_skew_us");
    } else {
      CheckRealOnly(instance, kInstance, "buses");
      CheckRealOnly(instance, kInstance, "actuators");
      CheckRealOnly(instance, kInstance, "imu");
    }
  }
  auto simulation_path = overrides.simulation_path;
  if (!simulation_path && sim) {
    if (!instance.contains("simulation")) {
      Fail("robot_instance.simulation", "is required for the Sim backend");
    }
    simulation_path =
        ResolvePath(instance_path, Nonempty(instance, "simulation", kInstance));
  } else if (!sim && instance.contains("simulation")) {
    Fail("robot_instance.simulation", "requires the Sim backend");
  }

  result.model = LoadDocument(
      ResolvePath(instance_path, Nonempty(instance, kModel, kInstance)));
  auto &model = result.model;
  CheckKeys(model, kModel,
            {"schema_version", "model_id", "revision", "units", "joints",
             "parallel_bindings", "buses", "actuators", "imu", "urdf_path",
             "imu_link", "motor_profiles"});
  CheckVersion(model, kModel);
  // The version is layer metadata, not robot data; it must stay out of the
  // effective configuration identity.
  model.erase("schema_version");
  Nonempty(model, "model_id", kModel);
  Nonempty(model, "revision", kModel);
  if (model.contains("urdf_path") != model.contains("imu_link")) {
    Fail("robot_model.urdf_path",
         "and robot_model.imu_link must be declared together");
  }
  if (model.contains("urdf_path")) {
    for (const char *field : {"urdf_path", "imu_link"}) {
      const auto value = StringMember(model, field, kModel);
      if (value.empty() || value.find('\0') != std::string::npos) {
        Fail(std::string(kModel) + "." + field,
             "must be a non-empty path or link name");
      }
    }
  }
  const auto &units = ObjectMember(model, "units", kModel);
  CheckKeys(units, "robot_model.units", {"position", "velocity", "torque"});
  if (real) {
    if (!model.contains("buses")) {
      Fail("robot_model.buses", "is required for the Real backend");
    }
    if (!model.contains("actuators")) {
      Fail("robot_model.actuators", "is required for the Real backend");
    }
  } else if (!sim) {
    // Fake has no engine-side model facts.
    CheckRealOnly(model, kModel, "buses");
    CheckRealOnly(model, kModel, "actuators");
    CheckRealOnly(model, kModel, "motor_profiles");
    CheckRealOnly(model, kModel, "imu");
    CheckRealOnly(model, kModel, "parallel_bindings");
  } else {
    // Sim shares the model definition with Real so one prepared asset can
    // serve both. Bus wiring and the IMU transceiver are host hardware: they
    // are dropped before validation and never enter the effective identity.
    // Motor records are pruned to the binding-named limits further below.
    model.erase("buses");
    model.erase("imu");
  }
  const auto &joint_specs = Member(model, "joints", kModel);
  if (!joint_specs.is_array() || joint_specs.empty() ||
      joint_specs.size() > protocol::kMaxJoints) {
    Fail("robot_model.joints", "invalid logical axis count");
  }
  BoundMap bounds;
  std::vector<std::string> order;
  for (auto &joint : model.at("joints")) {
    constexpr auto field = "robot_model.joints";
    CheckKeys(joint, field,
              {"name", "position_min", "position_max", "velocity_limit",
               "torque_limit", "actuator"});
    const auto name = StringMember(joint, "name", field);
    ValidateJointName(name, "robot_model.joints.name");
    const Bounds spec{FiniteMember(joint, "position_min", field),
                      FiniteMember(joint, "position_max", field),
                      FiniteMember(joint, "velocity_limit", field),
                      FiniteMember(joint, "torque_limit", field)};
    if (!(spec.minimum < spec.maximum && spec.velocity > 0 &&
          spec.torque > 0)) {
      Fail(field, "invalid model limits for " + name);
    }
    if (!bounds.emplace(name, spec).second)
      Fail(field, "duplicate axis: " + name);
    order.push_back(name);
    std::optional<std::string> actuator;
    if (joint.contains("actuator")) {
      actuator = StringMember(joint, "actuator", field);
      ValidateJointName(*actuator, "robot_model.joints.actuator");
    }
    joint = {{"name", name},
             {"position_min", spec.minimum},
             {"position_max", spec.maximum},
             {"velocity_limit", spec.velocity},
             {"torque_limit", spec.torque}};
    if (actuator) joint["actuator"] = std::move(*actuator);
  }

  // The model owns the fixed bus properties; the instance binds each named bus
  // to a local device and channel. Both halves are required for Real.
  Json resolved_buses = Json::array();
  std::unordered_set<std::string> model_bus_names;
  if (real) {
    auto &buses = model.at("buses");
    if (!buses.is_array() || buses.empty()) {
      Fail("robot_model.buses", "must be a non-empty array");
    }
    if (!instance.contains("buses")) {
      Fail("robot_instance.buses", "is required for the Real backend");
    }
    const auto &bindings = ObjectMember(instance, "buses", kInstance);
    for (std::size_t index = 0; index < buses.size(); ++index) {
      const auto field = "robot_model.buses[" + std::to_string(index) + "]";
      Json &bus = buses[index];
      CheckKeys(bus, field,
                {"name", "device_type", "arbitration_bps", "data_bps",
                 "iso_mode", "resistance_enabled"});
      const auto name = StringMember(bus, "name", field);
      if (name.empty() || name.size() > protocol::kMaxNameBytes) {
        Fail(field + ".name", "must contain 1 to 64 bytes");
      }
      if (!model_bus_names.insert(name).second) {
        Fail(field + ".name", "must be unique");
      }
      const auto binding = bindings.find(name);
      if (binding == bindings.end()) {
        Fail("robot_instance.buses." + name, "is required for this model bus");
      }
      const auto binding_path = "robot_instance.buses." + name;
      CheckKeys(*binding, binding_path, {"device_index", "channel"});
      const auto device_type = PositiveInteger(
          Member(bus, "device_type", field), field + ".device_type",
          std::numeric_limits<std::uint32_t>::max());
      const auto device_index =
          IntegerInRange(Member(*binding, "device_index", binding_path),
                         binding_path + ".device_index", 0,
                         std::numeric_limits<std::uint32_t>::max());
      const auto channel =
          IntegerInRange(Member(*binding, "channel", binding_path),
                         binding_path + ".channel", 0, 1);
      const auto arbitration_bps = PositiveInteger(
          Member(bus, "arbitration_bps", field), field + ".arbitration_bps",
          std::numeric_limits<std::uint32_t>::max());
      const auto data_bps =
          PositiveInteger(Member(bus, "data_bps", field), field + ".data_bps",
                          std::numeric_limits<std::uint32_t>::max());
      const bool iso_mode = BoolMember(bus, "iso_mode", field);
      const bool resistance_enabled =
          BoolMember(bus, "resistance_enabled", field);
      // The raw model enters config_id. Rewrite every member from its checked
      // typed value so equivalent spellings (1 vs 1.0, -1 vs -1.0) cannot
      // produce two identities for one machine.
      bus = {{"name", name},
             {"device_type", device_type},
             {"arbitration_bps", arbitration_bps},
             {"data_bps", data_bps},
             {"iso_mode", iso_mode},
             {"resistance_enabled", resistance_enabled}};
      resolved_buses.push_back({{"name", name},
                                {"device_type", device_type},
                                {"device_index", device_index},
                                {"channel", channel},
                                {"arbitration_bps", arbitration_bps},
                                {"data_bps", data_bps},
                                {"iso_mode", iso_mode},
                                {"resistance_enabled", resistance_enabled}});
    }
    for (auto it = bindings.begin(); it != bindings.end(); ++it) {
      if (!model_bus_names.count(it.key())) {
        Fail("robot_instance.buses." + it.key(),
             "does not name a configured model bus");
      }
    }
  }

  // Physical motor records. A bound motor additionally carries the
  // position/velocity/torque limits that would otherwise live on a joint
  // record; an ordinary one-to-one actuator keeps its old shape under Real.
  // Sim reads only the limits of the motors its bindings name, so its table is
  // held unvalidated until the bindings are known and every other record is
  // ignored, including its host wiring.
  Json model_actuators = Json::object();
  if (sim && model.contains("actuators")) {
    model_actuators = ObjectMember(model, "actuators", kModel);
  } else if (real) {
    model_actuators = ObjectMember(model, "actuators", kModel);
    if (model_actuators.empty()) {
      Fail("robot_model.actuators", "must not be empty");
    }
    Json profiles = Json::object();
    if (model.contains("motor_profiles")) {
      profiles = ObjectMember(model, "motor_profiles", kModel);
      for (const auto &[name, profile] : profiles.items()) {
        const auto path = "robot_model.motor_profiles." + name;
        if (name.empty() || name.find('\0') != std::string::npos) {
          Fail(path, "invalid profile name");
        }
        CheckKeys(profile, path, {"torque_constant", "current_sense_gain",
                                  "torque_slew_rate_nm_s"});
        ValidateMotorParameters(profile, path);
      }
      // Hash resolved physical values, independent of profile naming.
      model.erase("motor_profiles");
    }
    std::unordered_set<std::string> addresses;
    for (auto it = model_actuators.begin(); it != model_actuators.end(); ++it) {
      const auto path = "robot_model.actuators." + it.key();
      Json record = it.value();
      CheckKeys(record, path,
                {"bus", "motor_id", "direction", "reduction_ratio",
                 "torque_constant", "current_sense_gain", "motor_model",
                 "motor_profile", "torque_slew_rate_nm_s", "position_min",
                 "position_max", "velocity_limit", "torque_limit"});
      if (record.contains("motor_profile")) {
        const auto name = Nonempty(record, "motor_profile", path);
        if (!profiles.contains(name)) {
          Fail(path + ".motor_profile", "unknown motor profile");
        }
        for (const auto &[key, value] : profiles.at(name).items()) {
          if (!record.contains(key)) record[key] = value;
        }
      }
      const auto bus = Nonempty(record, "bus", path);
      if (!model_bus_names.count(bus)) {
        Fail(path + ".bus", "does not name a configured bus");
      }
      const auto motor_id = IntegerInRange(Member(record, "motor_id", path),
                                           path + ".motor_id", 1, 31);
      const double direction = FiniteMember(record, "direction", path);
      if (direction != 1.0 && direction != -1.0) {
        Fail(path + ".direction", "must equal -1 or 1");
      }
      const double reduction_ratio =
          FiniteMember(record, "reduction_ratio", path);
      if (reduction_ratio <= 0.0) {
        Fail(path + ".reduction_ratio", "must be positive");
      }
      ValidateMotorParameters(record, path);
      const double torque_constant = record.at("torque_constant");
      const double gain = record.value("current_sense_gain", 20.0);
      const bool any_limit =
          record.contains("position_min") || record.contains("position_max") ||
          record.contains("velocity_limit") || record.contains("torque_limit");
      Json normalized = {{"bus", bus},
                         {"motor_id", motor_id},
                         {"direction", direction > 0.0 ? 1 : -1},
                         {"reduction_ratio", reduction_ratio},
                         {"torque_constant", torque_constant},
                         {"current_sense_gain", gain}};
      if (record.contains("torque_slew_rate_nm_s")) {
        normalized["torque_slew_rate_nm_s"] =
            record.at("torque_slew_rate_nm_s").get<double>();
      }
      if (record.contains("motor_model")) {
        normalized["motor_model"] = Nonempty(record, "motor_model", path);
      }
      if (any_limit) {
        for (const char *key : {"position_min", "position_max",
                                "velocity_limit", "torque_limit"}) {
          if (!record.contains(key)) Fail(path + "." + key, "is required");
        }
        const Bounds spec{FiniteMember(record, "position_min", path),
                          FiniteMember(record, "position_max", path),
                          FiniteMember(record, "velocity_limit", path),
                          FiniteMember(record, "torque_limit", path)};
        if (!(spec.minimum < spec.maximum && spec.velocity > 0.0 &&
              spec.torque > 0.0)) {
          Fail(path, "invalid motor limits");
        }
        normalized["position_min"] = spec.minimum;
        normalized["position_max"] = spec.maximum;
        normalized["velocity_limit"] = spec.velocity;
        normalized["torque_limit"] = spec.torque;
      }
      const std::string address = bus + ":" + std::to_string(motor_id);
      if (!addresses.insert(address).second) {
        Fail(path + ".motor_id", "duplicates another actuator on the same bus");
      }
      // Same identity normalization as the bus table: the checked typed value
      // replaces the spelling from the file.
      it.value() = std::move(normalized);
    }
    model["actuators"] = model_actuators;
  }

  // Active control space per binding. The selected profile has already
  // replaced any sections it owns, so this map is the effective one.
  const auto &selections = run.contains("parallel_control_space")
                               ? ObjectMember(run, "parallel_control_space", "")
                               : Json::object();
  const auto &skews = run.contains("parallel_feedback_skew_us")
                          ? ObjectMember(run, "parallel_feedback_skew_us", "")
                          : Json::object();
  std::unordered_map<std::string, ParallelControlSpace> control;
  for (auto it = selections.begin(); it != selections.end(); ++it) {
    if (!it->is_string()) {
      Fail("parallel_control_space." + it.key(),
           "must be direct_motor or logical_joint");
    }
    const auto &space = it->get_ref<const std::string &>();
    if (space == "direct_motor") {
      control.emplace(it.key(), ParallelControlSpace::DirectMotor);
    } else if (space == "logical_joint") {
      control.emplace(it.key(), ParallelControlSpace::LogicalJoint);
    } else {
      Fail("parallel_control_space." + it.key(),
           "must be direct_motor or logical_joint");
    }
  }

  std::vector<ParallelBindingConfig> parallel_bindings;
  std::unordered_set<std::string> bound_motors;
  // The Sim effective model keeps only the limit fields of binding-named
  // motors; the rest of the table is Real wiring.
  Json sim_actuators = Json::object();
  std::unordered_map<std::string, std::pair<std::size_t, std::size_t>>
      logical_owner;
  if (model.contains("parallel_bindings")) {
    constexpr auto field = "robot_model.parallel_bindings";
    const auto &list = Member(model, "parallel_bindings", kModel);
    if (!(real || sim) || !list.is_array() || list.empty() ||
        list.size() > protocol::kMaxJoints / 2) {
      Fail(field, "requires Real or Sim and a nonempty array of bindings");
    }
    if (real && !run.contains("parallel_feedback_skew_us")) {
      Fail("parallel_feedback_skew_us",
           "is required when the model declares parallel bindings");
    }
    if (selections.size() != list.size()) {
      Fail("parallel_control_space",
           "must name exactly the model's parallel bindings");
    }
    if (real && skews.size() != list.size()) {
      Fail("parallel_feedback_skew_us",
           "must name exactly the model's parallel bindings");
    }
    std::unordered_set<std::string> binding_names, used_motors;
    std::size_t binding_index = 0;
    for (auto &binding : model.at("parallel_bindings")) {
      CheckKeys(
          binding, field,
          {"name", "actuators", "logical_joints", "mechanism", "geometry"});
      const auto name = StringMember(binding, "name", field);
      ValidateJointName(name, "robot_model.parallel_bindings.name");
      if (!binding_names.insert(name).second) {
        Fail(field, "duplicate binding: " + name);
      }
      const auto binding_path = std::string(field) + "." + name;
      const auto mechanism = StringMember(binding, "mechanism", field);
      if (mechanism != "two_rod_ankle") {
        Fail(binding_path + ".mechanism", "must equal two_rod_ankle");
      }
      const auto actuators = Names(binding, "actuators", field);
      const auto logical_joints = Names(binding, "logical_joints", field);
      const auto space = control.find(name);
      if (space == control.end()) {
        Fail("parallel_control_space." + name, "is required");
      }
      ParallelBindingConfig config;
      config.name = name;
      config.actuator_names = actuators;
      config.logical_joint_names = logical_joints;
      config.control_space = space->second;
      config.max_feedback_skew_us =
          real ? PositiveIntegerMember(skews, name, "parallel_feedback_skew_us")
               : 0;
      for (std::size_t i = 0; i < 2; ++i) {
        const std::string &motor = actuators[i];
        const std::string &logical = logical_joints[i];
        const auto actuator_it = model_actuators.find(motor);
        if (actuator_it == model_actuators.end()) {
          Fail(binding_path + ".actuators",
               "names an actuator the model does not declare: " + motor);
        }
        if (bounds.count(motor) != 0) {
          Fail(binding_path + ".actuators",
               "names a logical joint, not a motor: " + motor);
        }
        if (model_actuators.contains(logical)) {
          Fail(binding_path + ".logical_joints",
               "names a motor, not a logical joint: " + logical);
        }
        const Bounds &logical_spec =
            FindBounds(bounds, logical, binding_path + ".logical_joints");
        if (!logical_owner.emplace(logical, std::make_pair(binding_index, i))
                 .second) {
          Fail(binding_path + ".logical_joints",
               "an axis cannot be shared by parallel bindings: " + logical);
        }
        if (!used_motors.insert(motor).second) {
          Fail(binding_path + ".actuators",
               "a motor cannot be shared by parallel bindings: " + motor);
        }
        bound_motors.insert(motor);
        const Json &record = actuator_it.value();
        const auto motor_path = "robot_model.actuators." + motor;
        if (!record.contains("position_min")) {
          Fail(motor_path,
               "must declare position, velocity and torque limits for a bound "
               "motor");
        }
        const double minimum = FiniteMember(record, "position_min", motor_path);
        const double maximum = FiniteMember(record, "position_max", motor_path);
        const double velocity =
            FiniteMember(record, "velocity_limit", motor_path);
        const double torque = FiniteMember(record, "torque_limit", motor_path);
        // Real records were fully normalized and checked where the table was
        // read. For Sim this is the only validation a motor record receives:
        // its four limits, never its host wiring.
        if (!(minimum < maximum && velocity > 0.0 && torque > 0.0)) {
          Fail(motor_path, "invalid motor limits");
        }
        constexpr double kPi = 3.14159265358979323846;
        if (!(minimum > -kPi && maximum < kPi)) {
          Fail(motor_path, "actuator bounds must stay inside (-pi, pi)");
        }
        config.actuator_min[i] = minimum;
        config.actuator_max[i] = maximum;
        config.actuator_velocity_limit[i] = velocity;
        config.actuator_torque_limit[i] = torque;
        if (sim) {
          sim_actuators[motor] = {{"position_min", minimum},
                                  {"position_max", maximum},
                                  {"velocity_limit", velocity},
                                  {"torque_limit", torque}};
        }
        config.logical_torque_limit[i] = logical_spec.torque;
        config.geometry.minimum[i] = logical_spec.minimum;
        config.geometry.maximum[i] = logical_spec.maximum;
      }
      const auto geometry_path = binding_path + ".geometry";
      Member(binding, "geometry", field);
      ReadGeometry(binding.at("geometry"), geometry_path, config);
      parallel_bindings.push_back(std::move(config));
      ++binding_index;
    }
    for (auto it = selections.begin(); it != selections.end(); ++it) {
      if (!binding_names.count(it.key())) {
        Fail("parallel_control_space." + it.key(),
             "does not name a declared parallel binding");
      }
    }
    for (auto it = skews.begin(); it != skews.end(); ++it) {
      if (!binding_names.count(it.key())) {
        Fail("parallel_feedback_skew_us." + it.key(),
             "does not name a declared parallel binding");
      }
    }
    ValidateProfileBindingNames(run, binding_names);
  } else {
    if (!selections.empty()) {
      Fail("parallel_control_space",
           "must be empty when the model declares no parallel bindings");
    }
    if (run.contains("parallel_feedback_skew_us")) {
      // The skew is a Real-only timing setting even when it is an empty map.
      if (!real) {
        Fail("parallel_feedback_skew_us", "requires the Real backend");
      }
      if (!skews.empty()) {
        Fail("parallel_feedback_skew_us",
             "must be empty when the model declares no parallel bindings");
      }
    }
    ValidateProfileBindingNames(run, std::unordered_set<std::string>{});
  }

  // Only the motors a binding names reach the Sim layout and its effective
  // identity; every other record belongs to a host wiring layer and is
  // dropped with it.
  if (sim) {
    if (sim_actuators.empty()) {
      model.erase("actuators");
    } else {
      model["actuators"] = std::move(sim_actuators);
    }
  }

  // A limit block on a motor not named by a binding would be ignored by the
  // layout, which takes ordinary actuator bounds from the logical joint. Only
  // Real reads ordinary actuator records at all.
  if (real) {
    for (auto it = model_actuators.begin(); it != model_actuators.end(); ++it) {
      if (bound_motors.count(it.key())) {
        continue;
      }
      for (const char *key :
           {"position_min", "position_max", "velocity_limit", "torque_limit"}) {
        if (it.value().contains(key)) {
          Fail("robot_model.actuators." + it.key() + "." + key,
               "is only allowed for a motor named by a parallel binding");
        }
      }
    }
  }

  Json resolved_imu;
  if (real && model.contains("imu")) {
    const auto &model_imu = ObjectMember(model, "imu", kModel);
    CheckKeys(model_imu, "robot_model.imu", {"baudrate"});
    const auto baudrate = PositiveInteger(
        Member(model_imu, "baudrate", "robot_model.imu"),
        "robot_model.imu.baudrate", std::numeric_limits<std::uint32_t>::max());
    model["imu"] = {{"baudrate", baudrate}};
    if (!instance.contains("imu")) {
      Fail("robot_instance.imu",
           "is required when robot_model.imu is specified");
    }
    const auto &instance_imu = ObjectMember(instance, "imu", kInstance);
    CheckKeys(instance_imu, "robot_instance.imu", {"hardware_id"});
    auto hardware_id =
        StringMember(instance_imu, "hardware_id", "robot_instance.imu");
    if (hardware_id.empty() || hardware_id.size() > 128 ||
        hardware_id.find('\0') != std::string::npos) {
      Fail("robot_instance.imu.hardware_id",
           "must contain 1 to 128 bytes without NUL bytes");
    }
    resolved_imu = {{"hardware_id", std::move(hardware_id)},
                    {"baudrate", baudrate}};
  } else if (real && instance.contains("imu")) {
    Fail("robot_model.imu", "is required when robot_instance.imu is specified");
  }

  const auto &restrictions =
      run.contains("joint_position_limits")
          ? ObjectMember(run, "joint_position_limits", "")
          : Json::object();
  Json joints = Json::array();
  std::unordered_map<std::string, std::size_t> slots;
  std::unordered_set<std::string> independent_motors;
  for (const auto &name : order) {
    const auto index = joints.size();
    if (index == protocol::kMaxJoints)
      Fail("robot_model.joints", "too many active axes");
    std::string active = name;
    std::string motor = name;
    Bounds spec = bounds.at(name);
    const auto &joint_spec = model.at("joints")[index];
    const bool explicit_motor = joint_spec.contains("actuator");
    if (const auto owner = logical_owner.find(name);
        owner != logical_owner.end()) {
      if (explicit_motor) {
        Fail("robot_model.joints." + name + ".actuator",
             "cannot be set on a joint named by a parallel binding");
      }
      const ParallelBindingConfig &binding =
          parallel_bindings[owner->second.first];
      const std::size_t side = owner->second.second;
      motor = binding.actuator_names[side];
      if (binding.control_space == ParallelControlSpace::DirectMotor) {
        active = motor;
        spec = {binding.actuator_min[side], binding.actuator_max[side],
                binding.actuator_velocity_limit[side],
                binding.actuator_torque_limit[side]};
      }
    } else if (real || explicit_motor ||
               (sim && model_actuators.contains(name))) {
      if (explicit_motor) motor = joint_spec.at("actuator").get<std::string>();
      const auto field = "robot_model.joints." + name + ".actuator";
      if (!model_actuators.contains(motor)) {
        Fail(field, "does not name a declared actuator: " + motor);
      }
      if (bound_motors.count(motor) ||
          !independent_motors.insert(motor).second) {
        Fail(field, "actuator is already bound: " + motor);
      }
    }
    if (!slots.emplace(active, index).second)
      Fail("robot_model.parallel_bindings",
           "active name is claimed by more than one axis: " + active);
    if (restrictions.contains(active)) {
      const auto field = "joint_position_limits." + active;
      const auto &limit = restrictions.at(active);
      CheckKeys(limit, field, {"min", "max"});
      const auto minimum = FiniteMember(limit, "min", field);
      const auto maximum = FiniteMember(limit, "max", field);
      if (!(spec.minimum <= minimum && minimum < maximum &&
            maximum <= spec.maximum)) {
        Fail(field, "must be ordered and inside the model limits");
      }
      spec.minimum = minimum;
      spec.maximum = maximum;
    }
    Json joint = {{"name", active},
                  {"position_min", spec.minimum},
                  {"position_max", spec.maximum}};
    result.velocity_limit[index] = spec.velocity;
    result.torque_limit[index] = spec.torque;
    if (real) {
      const Json &record = model_actuators.at(motor);
      joint["bus"] = record.at("bus");
      joint["motor_id"] = record.at("motor_id");
      joint["direction"] = record.at("direction");
      joint["reduction_ratio"] = record.at("reduction_ratio");
      joint["torque_constant"] = record.at("torque_constant");
      joint["current_sense_gain"] = record.at("current_sense_gain");
      if (record.contains("torque_slew_rate_nm_s")) {
        joint["torque_slew_rate_nm_s"] = record.at("torque_slew_rate_nm_s");
      }
      if (record.contains("motor_model")) {
        joint["motor_model"] = record.at("motor_model");
      }
      const auto &offsets = ObjectMember(instance, "actuators", kInstance);
      const auto offset = offsets.find(motor);
      if (offset == offsets.end()) {
        Fail("robot_instance.actuators." + motor, "is required");
      }
      joint["encoder_offset"] = FiniteMember(
          *offset, "encoder_offset", "robot_instance.actuators." + motor);
      result.actuator_names.push_back(motor);
    }
    joints.push_back(std::move(joint));
  }
  for (auto it = restrictions.begin(); it != restrictions.end(); ++it) {
    if (!slots.count(it.key()))
      Fail("joint_position_limits." + it.key(), "unknown active axis");
  }

  // Pair slots are binding order, not the model's logical order and not the
  // order the two names happen to occupy in the active layout.
  for (ParallelBindingConfig &binding : parallel_bindings) {
    for (std::size_t side = 0; side < 2; ++side) {
      const std::string &active =
          binding.control_space == ParallelControlSpace::DirectMotor
              ? binding.actuator_names[side]
              : binding.logical_joint_names[side];
      binding.active_slots[side] = slots.at(active);
    }
  }

  // Every declared motor must be covered exactly once by the active layout,
  // and the instance must calibrate exactly those motors.
  if (real) {
    std::vector<std::string> physical_order;
    physical_order.reserve(result.actuator_names.size());
    for (const std::string &name : result.actuator_names) {
      physical_order.push_back(name);
    }
    const auto require_exact = [&](const Json &mapping,
                                   const std::string &path) {
      for (const auto &name : physical_order) {
        if (!mapping.contains(name)) Fail(path + "." + name, "is required");
      }
      if (mapping.size() != physical_order.size()) {
        std::unordered_set<std::string> expected(physical_order.begin(),
                                                 physical_order.end());
        for (auto it = mapping.begin(); it != mapping.end(); ++it) {
          if (!expected.count(it.key())) {
            Fail(path + "." + it.key(), "does not name a physical actuator");
          }
        }
      }
    };
    require_exact(model_actuators, "robot_model.actuators");
    if (!instance.contains("actuators")) {
      Fail("robot_instance.actuators", "is required for the Real backend");
    }
    const auto &instance_offsets =
        ObjectMember(instance, "actuators", kInstance);
    for (auto it = instance_offsets.begin(); it != instance_offsets.end();
         ++it) {
      const auto path = "robot_instance.actuators." + it.key();
      CheckKeys(it.value(), path, {"encoder_offset"});
      static_cast<void>(FiniteMember(it.value(), "encoder_offset", path));
    }
    require_exact(instance_offsets, "robot_instance.actuators");
  }

  result.logical_joint_names = order;
  result.robot = {{"units", units}, {"joints", std::move(joints)}};
  if (real) {
    result.robot["buses"] = std::move(resolved_buses);
    if (!resolved_imu.is_null()) result.robot["imu"] = std::move(resolved_imu);
  } else if (sim) {
    result.simulation =
        ReadSimulationLayers(std::filesystem::absolute(*simulation_path));
  }
  result.parallel_bindings = std::move(parallel_bindings);
  return result;
}

}  // namespace irmv::configuration::detail
