#include "robot_layers.hpp"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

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

Json ReadSimulationLayers(const Json &deployment, const Json &instance,
                          const std::filesystem::path &instance_path) {
  const auto &asset = ObjectMember(instance, "simulation", "robot_instance");
  static constexpr auto kAssetFields = {"model_path", "asset_sha256",
                                        "base_body",  "imu_site",
                                        "weld_name",  "joint_mapping"};
  CheckKeys(asset, "robot_instance.simulation", kAssetFields);
  auto simulation = ObjectMember(deployment, "simulation", "");
  CheckKeys(simulation, "simulation",
            {"socket_directory", "engine", "engine_sha256", "physics_dt_us",
             "host_startup_timeout_us", "host_phase_timeout_us",
             "initial_base_position", "initial_base_quaternion",
             "initial_joint_position"});
  for (const auto *key : kAssetFields) {
    simulation[key] = Member(asset, key, "robot_instance.simulation");
  }
  simulation["model_path"] =
      Resolve(instance_path,
              Nonempty(asset, "model_path", "robot_instance.simulation"))
          .string();
  return simulation;
}

}  // namespace

RobotLayers ReadRobotLayers(const Json &deployment,
                            const std::filesystem::path &deployment_path,
                            const std::string &backend) {
  constexpr auto kInstance = "robot_instance";
  constexpr auto kModel = "robot_model";
  if (deployment.contains("robot")) {
    Fail("robot",
         "inline robot configuration is no longer supported; use "
         "robot_instance");
  }
  const auto instance_path =
      Resolve(deployment_path, Nonempty(deployment, kInstance, ""));
  const auto instance = LoadDocument(instance_path);
  CheckKeys(instance, kInstance,
            {"schema_version", kModel, "backend", "buses", "imu", "actuators",
             "simulation"});
  CheckVersion(instance, kInstance);
  if (StringMember(instance, "backend", kInstance) != backend) {
    Fail("robot_instance.backend", "must match the deployment backend");
  }
  const bool real = backend == "real";
  if (!real && (instance.contains("buses") || instance.contains("imu") ||
                instance.contains("actuators"))) {
    Fail(kInstance, "CAN and IMU calibration require the Real backend");
  }
  if (backend != "sim" && instance.contains("simulation")) {
    Fail("robot_instance.simulation", "requires the Sim backend");
  }
  RobotLayers result;
  result.model = LoadDocument(
      Resolve(instance_path, Nonempty(instance, kModel, kInstance)));
  auto &model = result.model;
  CheckKeys(model, kModel,
            {"schema_version", "model_id", "revision", "units", "joints",
             "parallel_ankles"});
  CheckVersion(model, kModel);
  Nonempty(model, "model_id", kModel);
  Nonempty(model, "revision", kModel);
  const auto &units = ObjectMember(model, "units", kModel);
  CheckKeys(units, "robot_model.units", {"position", "velocity", "torque"});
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

  const auto selections =
      deployment.contains("ankle_control_space")
          ? ObjectMember(deployment, "ankle_control_space", "")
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
    for (auto &ankle : model.at("parallel_ankles")) {
      CheckKeys(ankle, field,
                {"name", "ab", "pr", "geometry", "max_feedback_skew_us"});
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
      config.max_feedback_skew_us =
          PositiveIntegerMember(ankle, "max_feedback_skew_us", field);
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

  const auto restrictions =
      deployment.contains("joint_position_limits")
          ? ObjectMember(deployment, "joint_position_limits", "")
          : Json::object();
  const auto *calibration =
      real ? &ObjectMember(instance, "actuators", kInstance) : nullptr;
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
    if (calibration) {
      const auto mapped = physical.find(name);
      const auto &actuator = mapped == physical.end() ? name : mapped->second;
      const auto &record =
          ObjectMember(*calibration, actuator, "robot_instance.actuators");
      CheckKeys(record, "robot_instance.actuators." + actuator,
                {"bus", "motor_id", "direction", "reduction_ratio",
                 "encoder_offset", "torque_constant"});
      joint.update(record);
      result.actuator_names.push_back(actuator);
    }
    joints.push_back(std::move(joint));
  }
  for (auto it = restrictions.begin(); it != restrictions.end(); ++it) {
    if (!slots.count(it.key()))
      Fail("joint_position_limits." + it.key(), "unknown active axis");
  }
  if (calibration && calibration->size() != result.actuator_names.size()) {
    Fail("robot_instance.actuators",
         "must name exactly the physical actuators");
  }
  for (auto &binding : bindings) {
    for (std::size_t i = 0; i < 2; ++i)
      binding.config.slots[i] = slots.at(binding.active[i]);
    result.parallel_ankles.push_back(std::move(binding.config));
  }
  result.robot = {{"units", units}, {"joints", std::move(joints)}};
  if (real) {
    result.robot["buses"] = Member(instance, "buses", kInstance);
    if (instance.contains("imu")) result.robot["imu"] = instance.at("imu");
  } else if (backend == "sim") {
    result.simulation =
        ReadSimulationLayers(deployment, instance, instance_path);
  }
  return result;
}

}  // namespace irmv::configuration::detail
