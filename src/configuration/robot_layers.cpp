#include "robot_layers.hpp"

#include <algorithm>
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

std::filesystem::path Resolve(const std::filesystem::path &declaring_file,
                              const std::string &value) {
  const std::filesystem::path reference(value);
  std::error_code error;
  const auto base = reference.is_absolute() ? std::filesystem::path{}
                                            : std::filesystem::weakly_canonical(
                                                  declaring_file, error)
                                                  .parent_path();
  if (error) Fail(declaring_file.string(), error.message());
  auto result = std::filesystem::weakly_canonical(base / reference, error);
  if (error) Fail((base / reference).string(), error.message());
  return result;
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

struct AnkleBinding {
  std::array<std::string, 2> active;
  ParallelAnkleConfig config;
};

using BoundMap = std::unordered_map<std::string, Bounds>;

const Bounds &FindBounds(const BoundMap &bounds, const std::string &name,
                         const std::string &path) {
  const auto it = bounds.find(name);
  if (it == bounds.end()) Fail(path, "unknown axis: " + name);
  return it->second;
}

std::array<std::string, 2> Names(const Json &ankle, const char *key,
                                 const std::string &path) {
  const auto &value = Member(ankle, key, path);
  if (!value.is_array() || value.size() != 2 || !value[0].is_string() ||
      !value[1].is_string()) {
    Fail(path + "." + key, "must name two axes");
  }
  return {value[0].get<std::string>(), value[1].get<std::string>()};
}

void ReadGeometry(Json &value, const std::string &path,
                  ParallelAnkleConfig &config) {
  CheckKeys(value, path, {"rods", "roll_origin", "seed"});
  config.geometry.roll_origin = Coordinates<3>(value, "roll_origin", path);
  config.seed = Coordinates<2>(value, "seed", path);
  const auto &rods = Member(value, "rods", path);
  if (!rods.is_array() || rods.size() != 2) {
    Fail(path + ".rods", "must contain two rods in A/B order");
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
  const auto neutral =
      hardware::SolveAnkleInverse(config.geometry, config.seed);
  if (!neutral) Fail(path, "seed does not close on a nonsingular branch");
  for (std::size_t i = 0; i < 2; ++i) {
    if (neutral->ab[i] < config.actuator_min[i] ||
        neutral->ab[i] > config.actuator_max[i]) {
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

// The instance selects the Sim document by reference. The document is the flat
// union of the old run and instance simulation sections; its schema version and
// preparation physics are stripped only after both have been checked. The XML
// path is resolved against this file, never against the instance that named it.
Json ReadSimulationLayers(const Json &instance,
                          const std::filesystem::path &instance_path) {
  const auto reference = Nonempty(instance, "simulation", "robot_instance");
  const auto simulation_path = Resolve(instance_path, reference);
  auto simulation = LoadDocument(simulation_path);
  CheckVersion(simulation, "simulation");
  CheckKeys(
      simulation, "simulation",
      {"schema_version", "socket_directory", "engine", "engine_sha256",
       "physics_dt_us", "host_startup_timeout_us", "host_phase_timeout_us",
       "model_path", "asset_sha256", "base_body", "imu_site", "weld_name",
       "initial_base_position", "initial_base_quaternion",
       "initial_joint_position", "joint_mapping", "physics"});
  if (simulation.contains("physics")) {
    const Json &physics = simulation.at("physics");
    if (!physics.is_object()) {
      Fail("simulation.physics", "must be an object");
    }
    ValidatePhysics(physics, "simulation.physics");
    simulation.erase("physics");
  }
  simulation["model_path"] =
      Resolve(simulation_path, Nonempty(simulation, "model_path", "simulation"))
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

}  // namespace

RobotLayers ReadRobotLayers(const Json &run,
                            const std::filesystem::path &run_path) {
  constexpr auto kInstance = "robot_instance";
  constexpr auto kModel = "robot_model";
  if (run.contains("robot")) {
    Fail("robot",
         "inline robot configuration is no longer supported; use "
         "robot_instance");
  }
  RobotLayers result;
  const auto instance_path = Resolve(run_path, Nonempty(run, kInstance, ""));
  const auto instance = LoadDocument(instance_path);
  CheckKeys(instance, kInstance,
            {"schema_version", kModel, "backend", "buses", "imu", "actuators",
             "simulation"});
  CheckVersion(instance, kInstance);
  result.backend = StringMember(instance, "backend", kInstance);
  if (result.backend != "real" && result.backend != "sim" &&
      result.backend != "fake") {
    Fail("robot_instance.backend", "must equal fake, real or sim");
  }
  const bool real = result.backend == "real";
  const bool sim = result.backend == "sim";
  result.deployment = real ? "real" : sim ? "simulation" : "fake_only";

  // Hardware facts of a non-Real layer are rejected at the layer that carries
  // them; accepting and ignoring them would let a fixture drift into claiming
  // wiring that the backend cannot use.
  if (!real) {
    CheckRealOnly(instance, kInstance, "buses");
    CheckRealOnly(instance, kInstance, "actuators");
    CheckRealOnly(instance, kInstance, "imu");
  }
  if (!sim) {
    if (instance.contains("simulation")) {
      Fail("robot_instance.simulation", "requires the Sim backend");
    }
  } else if (!instance.contains("simulation")) {
    Fail("robot_instance.simulation", "is required for the Sim backend");
  }

  result.model = LoadDocument(
      Resolve(instance_path, Nonempty(instance, kModel, kInstance)));
  auto &model = result.model;
  CheckKeys(model, kModel,
            {"schema_version", "model_id", "revision", "units", "joints",
             "parallel_ankles", "buses", "actuators", "imu", "urdf_path",
             "imu_link"});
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
  } else {
    CheckRealOnly(model, kModel, "buses");
    CheckRealOnly(model, kModel, "actuators");
    CheckRealOnly(model, kModel, "imu");
  }
  const auto &joint_specs = Member(model, "joints", kModel);
  if (!joint_specs.is_array() || joint_specs.empty() ||
      joint_specs.size() > 2 * protocol::kMaxJoints) {
    Fail("robot_model.joints", "invalid axis count");
  }
  BoundMap bounds;
  std::vector<std::string> order;
  for (auto &joint : model.at("joints")) {
    constexpr auto field = "robot_model.joints";
    CheckKeys(joint, field,
              {"name", "position_min", "position_max", "velocity_limit",
               "torque_limit"});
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
    joint = {{"name", name},
             {"position_min", spec.minimum},
             {"position_max", spec.maximum},
             {"velocity_limit", spec.velocity},
             {"torque_limit", spec.torque}};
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

  const auto selections = run.contains("ankle_control_space")
                              ? ObjectMember(run, "ankle_control_space", "")
                              : Json::object();
  const bool has_skews = run.contains("ankle_feedback_skew_us");
  const auto skews = has_skews ? ObjectMember(run, "ankle_feedback_skew_us", "")
                               : Json::object();
  std::unordered_set<std::string> pair_names, paired, inactive;
  std::unordered_map<std::string, std::string> physical;
  std::vector<AnkleBinding> bindings;
  if (model.contains("parallel_ankles")) {
    constexpr auto field = "robot_model.parallel_ankles";
    const auto &ankles = Member(model, "parallel_ankles", kModel);
    if (!real || !ankles.is_array() || ankles.empty() ||
        ankles.size() > protocol::kMaxJoints / 2) {
      Fail(field, "requires Real and a nonempty array of ankle pairs");
    }
    if (!has_skews) {
      Fail("ankle_feedback_skew_us",
           "is required when the model declares parallel ankles");
    }
    for (auto &ankle : model.at("parallel_ankles")) {
      CheckKeys(ankle, field, {"name", "ab", "pr", "geometry"});
      const auto name = StringMember(ankle, "name", field);
      ValidateJointName(name, "robot_model.parallel_ankles.name");
      if (!pair_names.insert(name).second)
        Fail(field, "duplicate pair: " + name);
      const auto space = StringMember(selections, name, "ankle_control_space");
      if (space != "ab" && space != "pr") {
        Fail("ankle_control_space." + name, "must be ab or pr");
      }
      const auto ab = Names(ankle, "ab", field);
      const auto pr = Names(ankle, "pr", field);
      AnkleBinding binding;
      auto &config = binding.config;
      config.pitch_roll = space == "pr";
      binding.active = config.pitch_roll ? pr : ab;
      config.pr_joint_names = pr;
      config.max_feedback_skew_us =
          PositiveIntegerMember(skews, name, "ankle_feedback_skew_us");
      for (std::size_t i = 0; i < 2; ++i) {
        const auto &a = FindBounds(bounds, ab[i], field);
        const auto &p = FindBounds(bounds, pr[i], field);
        constexpr double kPi = 3.14159265358979323846;
        if (!(a.minimum > -kPi && a.maximum < kPi)) {
          Fail(field, "actuator bounds must stay inside (-pi, pi): " + ab[i]);
        }
        if (!paired.insert(ab[i]).second || !paired.insert(pr[i]).second) {
          Fail(field, "an axis cannot be shared by ankle bindings");
        }
        inactive.insert(config.pitch_roll ? ab[i] : pr[i]);
        physical.emplace(binding.active[i], ab[i]);
        config.actuator_min[i] = a.minimum;
        config.actuator_max[i] = a.maximum;
        config.actuator_velocity_limit[i] = a.velocity;
        config.actuator_torque_limit[i] = a.torque;
        config.geometry.minimum[i] = p.minimum;
        config.geometry.maximum[i] = p.maximum;
      }
      const auto geometry_path = std::string(field) + "." + name + ".geometry";
      Member(ankle, "geometry", field);
      ReadGeometry(ankle.at("geometry"), geometry_path, config);
      bindings.push_back(std::move(binding));
    }
  }
  if (selections.size() != pair_names.size()) {
    Fail("ankle_control_space",
         "must name exactly the model's parallel ankles");
  }
  if (skews.size() != pair_names.size()) {
    Fail("ankle_feedback_skew_us",
         "must name exactly the model's parallel ankles");
  }

  // Physical actuator order: unpaired joints by themselves, every ankle pair
  // by its AB names, even when PR is the active space.
  std::vector<std::string> physical_order;
  {
    std::unordered_set<std::string> seen;
    for (const auto &name : order) {
      if (inactive.count(name)) continue;
      const auto mapped = physical.find(name);
      const auto &actuator = mapped == physical.end() ? name : mapped->second;
      if (seen.insert(actuator).second) physical_order.push_back(actuator);
    }
  }

  Json model_actuators = Json::object();
  Json instance_offsets = Json::object();
  if (real) {
    model_actuators = ObjectMember(model, "actuators", kModel);
    if (model_actuators.empty()) {
      Fail("robot_model.actuators", "must not be empty");
    }
    std::unordered_set<std::string> addresses;
    for (auto it = model_actuators.begin(); it != model_actuators.end(); ++it) {
      const auto path = "robot_model.actuators." + it.key();
      const Json &record = it.value();
      CheckKeys(record, path,
                {"bus", "motor_id", "direction", "reduction_ratio",
                 "torque_constant", "motor_model"});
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
      const double torque_constant =
          FiniteMember(record, "torque_constant", path);
      if (torque_constant <= 0.0) {
        Fail(path + ".torque_constant", "must be positive");
      }
      Json normalized = {{"bus", bus},
                         {"motor_id", motor_id},
                         {"direction", direction > 0.0 ? 1 : -1},
                         {"reduction_ratio", reduction_ratio},
                         {"torque_constant", torque_constant}};
      if (record.contains("motor_model")) {
        normalized["motor_model"] = Nonempty(record, "motor_model", path);
      }
      const std::string address = bus + ":" + std::to_string(motor_id);
      if (!addresses.insert(address).second) {
        Fail(path + ".motor_id", "duplicates another actuator on the same bus");
      }
      // Same identity normalization as the bus table: the checked typed value
      // replaces the spelling from the file.
      it.value() = std::move(normalized);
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
    model["actuators"] = model_actuators;
    if (!instance.contains("actuators")) {
      Fail("robot_instance.actuators", "is required for the Real backend");
    }
    instance_offsets = ObjectMember(instance, "actuators", kInstance);
    for (auto it = instance_offsets.begin(); it != instance_offsets.end();
         ++it) {
      const auto path = "robot_instance.actuators." + it.key();
      CheckKeys(it.value(), path, {"encoder_offset"});
      static_cast<void>(FiniteMember(it.value(), "encoder_offset", path));
    }
    require_exact(instance_offsets, "robot_instance.actuators");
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

  const auto restrictions = run.contains("joint_position_limits")
                                ? ObjectMember(run, "joint_position_limits", "")
                                : Json::object();
  Json joints = Json::array();
  std::unordered_map<std::string, std::size_t> slots;
  for (const auto &name : order) {
    if (inactive.count(name)) continue;
    const auto index = joints.size();
    if (index == protocol::kMaxJoints)
      Fail("robot_model.joints", "too many active axes");
    slots.emplace(name, index);
    auto spec = bounds.at(name);
    if (restrictions.contains(name)) {
      const auto field = "joint_position_limits." + name;
      const auto &limit = restrictions.at(name);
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
    Json joint = {{"name", name},
                  {"position_min", spec.minimum},
                  {"position_max", spec.maximum}};
    result.velocity_limit[index] = spec.velocity;
    result.torque_limit[index] = spec.torque;
    if (real) {
      const auto mapped = physical.find(name);
      const auto &actuator = mapped == physical.end() ? name : mapped->second;
      joint.update(model_actuators.at(actuator));
      joint["encoder_offset"] =
          FiniteMember(instance_offsets.at(actuator), "encoder_offset",
                       "robot_instance.actuators." + actuator);
      result.actuator_names.push_back(actuator);
    }
    joints.push_back(std::move(joint));
  }
  for (auto it = restrictions.begin(); it != restrictions.end(); ++it) {
    if (!slots.count(it.key()))
      Fail("joint_position_limits." + it.key(), "unknown active axis");
  }
  for (auto &binding : bindings) {
    for (std::size_t i = 0; i < 2; ++i)
      binding.config.slots[i] = slots.at(binding.active[i]);
    result.parallel_ankles.push_back(std::move(binding.config));
  }
  result.robot = {{"units", units}, {"joints", std::move(joints)}};
  if (real) {
    result.robot["buses"] = std::move(resolved_buses);
    if (!resolved_imu.is_null()) result.robot["imu"] = std::move(resolved_imu);
  } else if (sim) {
    result.simulation = ReadSimulationLayers(instance, instance_path);
  }
  return result;
}
}  // namespace irmv::configuration::detail
