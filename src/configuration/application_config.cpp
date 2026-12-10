#include "irmv/configuration/application_config.hpp"

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "irmv/configuration/sha256.hpp"
#include "parse_helpers.hpp"
#include "robot_layers.hpp"

namespace irmv::configuration {
namespace {

using detail::Fail;
using detail::FiniteMember;
using detail::FiniteNumber;
using detail::JointValueRule;
using detail::Json;
using detail::Member;
using detail::ObjectMember;
using detail::PositiveIntegerMember;
using detail::ReadJointMap;
using detail::RejectUnknownJointKeys;
using detail::ResolvePath;
using detail::StringMember;

// The action names are declared once, in the order the canonical digest and the
// duplicate-binding precedence use. `required` is the mode set the behaviour
// FSM needs; the velocity actions may stay unbound and are then inert.
struct InputBinding {
  const char *name;
  InputAction action;
  bool required;
};

constexpr InputBinding kInputBindings[] = {
    {"emergency_stop", InputAction::EmergencyStop, true},
    {"damping", InputAction::Damping, true},
    {"initialize", InputAction::Initialize, true},
    {"zero_torque", InputAction::ZeroTorque, true},
    {"bench", InputAction::Bench, false},
    {"reset", InputAction::Reset, true},
    {"exit", InputAction::Exit, true},
    {"start_locomotion", InputAction::StartLocomotion, false},
    {"start_external", InputAction::StartExternal, false},
    {"velocity_forward", InputAction::VelocityForward, false},
    {"velocity_backward", InputAction::VelocityBackward, false},
    {"velocity_left", InputAction::VelocityLeft, false},
    {"velocity_right", InputAction::VelocityRight, false},
    {"velocity_yaw_left", InputAction::VelocityYawLeft, false},
    {"velocity_yaw_right", InputAction::VelocityYawRight, false},
};

// Emergency stop is the reserved space bar: the terminal and every scripted
// stop path must reach it without knowing the rest of the map.
constexpr char kEmergencyStopKey = ' ';

// The external mode key when the document does not bind `start_external`. It is
// the shipped convention, like the Bench key's own default, and it is applied
// by the loader so a prepared configuration written before the mode existed
// still advertises the key every entry point expects.
constexpr char kStartExternalKey = 'g';

// Initialization gains are read through the same joint-map completeness rules
// as every runtime joint map. kp must hold position at the initialization
// target, so it is positive for every initialization joint; kd only has to
// damp, so it may be zero. Nothing here supplies a fallback gain: every joint
// must be configured explicitly.
void ReadGainMap(const Json &mapping, const std::string &path,
                 const std::vector<std::string> &joint_names,
                 InitializationGains &gains) {
  if (!mapping.is_object()) {
    Fail(path, "must be an object keyed by joint name");
  }
  for (std::size_t index = 0; index < joint_names.size(); ++index) {
    const std::string entry_path = path + "." + joint_names[index];
    const auto entry = mapping.find(joint_names[index]);
    if (entry == mapping.end()) {
      Fail(entry_path, "is required");
    }
    if (!entry->is_object()) {
      Fail(entry_path, "must be an object with kp and kd");
    }
    const double kp = FiniteMember(*entry, "kp", entry_path);
    const double kd = FiniteMember(*entry, "kd", entry_path);
    if (kp < 0.0) {
      Fail(entry_path + ".kp", "must be non-negative");
    }
    if (kp == 0.0) {
      Fail(entry_path + ".kp", "must be positive to hold position");
    }
    if (kd < 0.0) {
      Fail(entry_path + ".kd", "must be non-negative");
    }
    gains.kp[index] = kp;
    gains.kd[index] = kd;
  }
  RejectUnknownJointKeys(mapping, path, joint_names);
}

void ReadTrajectory(const Json &object, const std::string &path,
                    TrajectoryConfig &trajectory) {
  trajectory.duration_us = PositiveIntegerMember(object, "duration_us", path);
  trajectory.position_tolerance =
      FiniteMember(object, "position_tolerance", path);
  if (trajectory.position_tolerance <= 0.0) {
    Fail(path + ".position_tolerance", "must be positive");
  }
  trajectory.velocity_tolerance =
      FiniteMember(object, "velocity_tolerance", path);
  if (trajectory.velocity_tolerance <= 0.0) {
    Fail(path + ".velocity_tolerance", "must be positive");
  }
  trajectory.stable_window_us =
      PositiveIntegerMember(object, "stable_window_us", path);
  trajectory.deadline_us = PositiveIntegerMember(object, "deadline_us", path);
  if (trajectory.deadline_us <= trajectory.duration_us) {
    Fail(path + ".deadline_us", "must exceed duration_us");
  }
  // The deadline also has to leave room for the whole stability window after
  // the ramp: a deadline before `duration_us + stable_window_us` could never
  // complete, so such a configuration would load already doomed. The equality
  // is admissible - a window that completes exactly on the deadline is still in
  // time. The subtraction is safe because the check above proved
  // `deadline_us > duration_us`.
  if (trajectory.stable_window_us >
      trajectory.deadline_us - trajectory.duration_us) {
    Fail(path + ".deadline_us",
         "must leave room for stable_window_us (" +
             std::to_string(trajectory.stable_window_us) +
             " us) after duration_us (" +
             std::to_string(trajectory.duration_us) + " us)");
  }
}

void ReadInitialization(const Json &object, const std::string &path,
                        const RuntimeConfig &runtime,
                        InitializationConfig &initialization) {
  ReadJointMap(Member(object, "target_position", path),
               path + ".target_position", runtime.joint_names,
               JointValueRule::Finite, initialization.target_q);
  for (std::size_t index = 0; index < runtime.joint_count(); ++index) {
    const double target = initialization.target_q[index];
    if (target < runtime.position_min[index] ||
        target > runtime.position_max[index]) {
      Fail(path + ".target_position." + runtime.joint_names[index],
           "is outside the joint position limits");
    }
  }
  ReadGainMap(Member(object, "gains", path), path + ".gains",
              runtime.joint_names, initialization.gains);
  ReadTrajectory(ObjectMember(object, "trajectory", path), path + ".trajectory",
                 initialization.trajectory);
}

// The application periods are host supervision of the runtime, so they are
// checked against the runtime timeouts they sit inside instead of being trusted
// on their own.
void ReadSupervision(const Json &object, const std::string &path,
                     const RuntimeConfig &runtime,
                     SupervisionConfig &supervision) {
  supervision.target_period_us =
      PositiveIntegerMember(object, "target_period_us", path);
  supervision.heartbeat_period_us =
      PositiveIntegerMember(object, "heartbeat_period_us", path);
  supervision.request_retry_us =
      PositiveIntegerMember(object, "request_retry_us", path);
  supervision.request_deadline_us =
      PositiveIntegerMember(object, "request_deadline_us", path);
  supervision.state_timeout_us =
      PositiveIntegerMember(object, "state_timeout_us", path);
  if (supervision.request_deadline_us <= supervision.request_retry_us) {
    Fail(path + ".request_deadline_us", "must exceed request_retry_us");
  }
  if (supervision.heartbeat_period_us >= runtime.timeouts.supervisor_us) {
    Fail(path + ".heartbeat_period_us",
         "must be less than runtime.safety.timeouts.supervisor_us");
  }
  if (supervision.state_timeout_us > runtime.timeouts.source_state_us) {
    // The client's "fresh" is the host receive age against state_timeout_us
    // while the initialization generator refuses a snapshot whose *runtime*
    // publication age exceeds source_state_us. A larger state_timeout_us would
    // therefore let the upper layer call a snapshot fresh that its own
    // generator must reject, which latches InitializationFailed instead of
    // skipping a frame.
    Fail(path + ".state_timeout_us",
         "must not exceed runtime.safety.timeouts.source_state_us (" +
             std::to_string(runtime.timeouts.source_state_us) + " us)");
  }
  const protocol::TimeUs command_deadline =
      std::min(runtime.timeouts.command_us, runtime.timeouts.source_state_us);
  if (supervision.target_period_us >= command_deadline) {
    Fail(path + ".target_period_us",
         "must be less than runtime.safety.timeouts.command_us and "
         "runtime.safety.timeouts.source_state_us (" +
             std::to_string(command_deadline) + " us)");
  }
}

void ReadInput(const Json &object, const std::string &path, char bench_key,
               InputConfig &input) {
  input.intent_timeout_us =
      PositiveIntegerMember(object, "intent_timeout_us", path);
  input.repeat_guard_us =
      PositiveIntegerMember(object, "repeat_guard_us", path);
  const Json &bindings = Member(object, "bindings", path);
  if (!bindings.is_object()) {
    Fail(path + ".bindings", "must be an object keyed by action name");
  }
  std::array<const char *, 256> owners{};
  bool have_start_external = false;
  for (const InputBinding &binding : kInputBindings) {
    const std::string binding_path = path + ".bindings." + binding.name;
    const auto value = bindings.find(binding.name);
    if (value == bindings.end()) {
      if (binding.required) {
        Fail(binding_path, "is required");
      }
      continue;
    }
    if (binding.action == InputAction::StartExternal) {
      have_start_external = true;
    }
    if (!value->is_string()) {
      Fail(binding_path, "must be a one-character string");
    }
    const std::string key = value->get<std::string>();
    if (key.size() != 1) {
      Fail(binding_path, "must be exactly one byte");
    }
    const std::size_t byte =
        static_cast<std::size_t>(static_cast<unsigned char>(key[0]));
    if (binding.action == InputAction::EmergencyStop) {
      if (key[0] != kEmergencyStopKey) {
        Fail(binding_path, "must be the space character");
      }
    } else if (key[0] == kEmergencyStopKey) {
      Fail(binding_path,
           "must not claim the space reserved for emergency_stop");
    }
    if (owners[byte] != nullptr) {
      Fail(binding_path, std::string("is already bound to ") + owners[byte]);
    }
    owners[byte] = binding.name;
    input.actions[byte] = binding.action;
  }
  input.actions[static_cast<unsigned char>(bench_key)] = InputAction::Bench;
  if (!have_start_external) {
    const std::size_t byte =
        static_cast<std::size_t>(static_cast<unsigned char>(kStartExternalKey));
    if (input.actions[byte] != InputAction::None) {
      // The Bench key's collision rule, applied to this default: a document
      // that gave g to another action keeps that action and is refused instead
      // of silently gaining a second meaning for the same byte. An explicit
      // `start_external` may still name any free key.
      const char *owner = owners[byte] != nullptr ? owners[byte] : "bench";
      Fail(path + ".bindings.start_external",
           std::string("default key \"g\" is already bound to ") + owner);
    }
    input.actions[byte] = InputAction::StartExternal;
  }
  for (auto item = bindings.begin(); item != bindings.end(); ++item) {
    bool known = false;
    for (const InputBinding &binding : kInputBindings) {
      if (item.key() == binding.name) {
        known = true;
        break;
      }
    }
    if (!known) {
      Fail(path + ".bindings." + item.key(), "does not name a known action");
    }
  }
}

// The policy section points at the model and records the experimental gain
// differences agreed for it. The path may be empty - the shipped Fake
// deployment configures none - but every value that is written down must be
// usable: a digest is complete and lower case, an override names a configured
// joint, and an override changes at least one gain.
void ReadPolicy(const Json &application, const std::string &path,
                const std::filesystem::path &run_path,
                const std::vector<std::string> &joint_names,
                PolicyConfig &policy) {
  const Json &section = ObjectMember(application, "policy", path);
  const std::string section_path = path + ".policy";
  const Json &model_path = Member(section, "model_path", section_path);
  if (!model_path.is_null()) {
    if (!model_path.is_string()) {
      Fail(section_path + ".model_path", "must be a string or null");
    }
    const std::string text = model_path.get<std::string>();
    if (text.empty()) {
      Fail(section_path + ".model_path", "must not be empty");
    }
    policy.model_path = ResolvePath(run_path, text);
  }
  policy.inference_timeout_us =
      PositiveIntegerMember(section, "inference_timeout_us", section_path);

  const auto overrides = application.find("policy_overrides");
  if (overrides == application.end()) {
    return;
  }
  const std::string overrides_path = path + ".policy_overrides";
  if (!overrides->is_array()) {
    Fail(overrides_path, "must be an array");
  }
  std::unordered_set<std::string> seen_digests;
  for (std::size_t entry = 0; entry < overrides->size(); ++entry) {
    const std::string entry_path =
        overrides_path + "[" + std::to_string(entry) + "]";
    const Json &object = (*overrides)[entry];
    if (!object.is_object()) {
      Fail(entry_path, "must be an object");
    }
    PolicyOverrides parsed;
    parsed.model_sha256 = StringMember(object, "model_sha256", entry_path);
    const std::string &digest = parsed.model_sha256;
    if (digest.size() != 64 ||
        digest.find_first_not_of("0123456789abcdef") != std::string::npos) {
      Fail(entry_path + ".model_sha256",
           "must be 64 lower-case hexadecimal characters");
    }
    if (!seen_digests.insert(digest).second) {
      Fail(entry_path + ".model_sha256",
           "is already described by an earlier override");
    }
    const Json &joints = ObjectMember(object, "joints", entry_path);
    const std::string joints_path = entry_path + ".joints";
    if (joints.empty()) {
      Fail(joints_path, "must name at least one joint");
    }
    // A key that does not name a configured joint is an error, not an entry
    // that silently never applies.
    RejectUnknownJointKeys(joints, joints_path, joint_names);
    for (auto item = joints.begin(); item != joints.end(); ++item) {
      const std::string joint_path = joints_path + "." + item.key();
      if (!item.value().is_object()) {
        Fail(joint_path, "must be an object with kp and/or kd");
      }
      PolicyJointOverride override_entry;
      override_entry.joint = item.key();
      const auto kp = item.value().find("kp");
      if (kp != item.value().end()) {
        override_entry.kp = FiniteNumber(*kp, joint_path + ".kp");
        if (override_entry.kp < 0.0) {
          Fail(joint_path + ".kp", "must be non-negative");
        }
        override_entry.overrides_kp = true;
      }
      const auto kd = item.value().find("kd");
      if (kd != item.value().end()) {
        override_entry.kd = FiniteNumber(*kd, joint_path + ".kd");
        if (override_entry.kd < 0.0) {
          Fail(joint_path + ".kd", "must be non-negative");
        }
        override_entry.overrides_kd = true;
      }
      for (auto field = item.value().begin(); field != item.value().end();
           ++field) {
        if (field.key() != "kp" && field.key() != "kd") {
          Fail(joint_path + "." + field.key(), "does not name a known gain");
        }
      }
      if (!override_entry.overrides_kp && !override_entry.overrides_kd) {
        Fail(joint_path, "must override kp, kd or both");
      }
      parsed.joints.push_back(std::move(override_entry));
    }
    policy.overrides.push_back(std::move(parsed));
  }
}

// The external producer section. Both deadlines are host supervision of
// another process, and the preparation in particular has to leave room for the
// loop it paces: a preparation shorter than one target period could not produce
// a frame that is still the first frame of an authorization by the time the
// runtime could adopt it.
//
// The registration window has no relation to the preparation deadline on
// purpose: registering happens before anything is prepared, so a producer may
// well be given less time to announce itself than a preparation is allowed to
// take.
void ReadExternalProducer(const Json &application, const std::string &path,
                          const SupervisionConfig &supervision,
                          ExternalProducerConfig &external_producer) {
  const Json &section = ObjectMember(application, "external_producer", path);
  const std::string section_path = path + ".external_producer";
  external_producer.prepare_timeout_us =
      PositiveIntegerMember(section, "prepare_timeout_us", section_path);
  external_producer.registration_timeout_us =
      PositiveIntegerMember(section, "registration_timeout_us", section_path);
  if (external_producer.prepare_timeout_us < supervision.target_period_us) {
    Fail(section_path + ".prepare_timeout_us",
         "must not be shorter than supervision.target_period_us: a producer "
         "cannot answer a preparation faster than the period it targets");
  }
}

// Canonical form of the application+input sections only. The joint maps are
// rebuilt from the parsed arrays in robot.joints order and the bindings from
// the action table, so key order in the file does not enter the digest and no
// runtime parameter can.
Json CanonicalApplication(const ApplicationConfig &config) {
  Json target_positions = Json::object();
  Json gains = Json::object();
  for (std::size_t index = 0; index < config.joint_count(); ++index) {
    const std::string &name = config.joint_names()[index];
    target_positions[name] = config.initialization.target_q[index];
    gains[name] = {{"kp", config.initialization.gains.kp[index]},
                   {"kd", config.initialization.gains.kd[index]}};
  }
  Json bindings = Json::object();
  for (const InputBinding &binding : kInputBindings) {
    for (std::size_t byte = 0; byte < config.input.actions.size(); ++byte) {
      if (config.input.actions[byte] == binding.action) {
        bindings[binding.name] = std::string(1, static_cast<char>(byte));
        break;
      }
    }
  }
  // The overrides are rebuilt in robot.joints order so that the digest does not
  // depend on the key order of the file, and a joint that is not overridden is
  // absent rather than written with a value the file never carried.
  Json overrides = Json::array();
  for (const PolicyOverrides &entry : config.policy.overrides) {
    Json joints = Json::object();
    for (const std::string &name : config.joint_names()) {
      for (const PolicyJointOverride &override_entry : entry.joints) {
        if (override_entry.joint != name) {
          continue;
        }
        Json gains = Json::object();
        if (override_entry.overrides_kp) {
          gains["kp"] = override_entry.kp;
        }
        if (override_entry.overrides_kd) {
          gains["kd"] = override_entry.kd;
        }
        joints[name] = gains;
        break;
      }
    }
    overrides.push_back(
        {{"model_sha256", entry.model_sha256}, {"joints", joints}});
  }
  return {
      {"application",
       {{"initialization",
         {{"target_position", target_positions},
          {"gains", gains},
          {"trajectory",
           {{"duration_us", config.initialization.trajectory.duration_us},
            {"position_tolerance",
             config.initialization.trajectory.position_tolerance},
            {"velocity_tolerance",
             config.initialization.trajectory.velocity_tolerance},
            {"stable_window_us",
             config.initialization.trajectory.stable_window_us},
            {"deadline_us", config.initialization.trajectory.deadline_us}}}}},
        {"supervision",
         {{"target_period_us", config.supervision.target_period_us},
          {"heartbeat_period_us", config.supervision.heartbeat_period_us},
          {"request_retry_us", config.supervision.request_retry_us},
          {"request_deadline_us", config.supervision.request_deadline_us},
          {"state_timeout_us", config.supervision.state_timeout_us}}},
        {"policy",
         {{"model_path", config.policy.model_path.empty()
                             ? Json(nullptr)
                             : Json(config.policy.model_path.string())},
          {"inference_timeout_us", config.policy.inference_timeout_us}}},
        {"external_producer",
         {{"prepare_timeout_us", config.external_producer.prepare_timeout_us},
          {"registration_timeout_us",
           config.external_producer.registration_timeout_us}}},
        {"policy_overrides", overrides}}},
      {"input",
       {{"intent_timeout_us", config.input.intent_timeout_us},
        {"repeat_guard_us", config.input.repeat_guard_us},
        {"bindings", bindings}}}};
}

}  // namespace

void ValidateSimulationPolicy(const ApplicationConfig &config,
                              const std::string &source,
                              protocol::TimeUs policy_period_us) {
  if (!config.runtime.simulation) return;
  if (source != "local")
    Fail("application.locomotion_source",
         "simulation requires local ONNX policy");
  if (policy_period_us == 0 ||
      policy_period_us % config.runtime.control_period_us != 0)
    Fail("application.policy.policy_period_us",
         "must be a positive multiple of the control period");
}

void ValidateRealLocomotionImu(const ApplicationConfig &config,
                               const std::string &source) {
  // The source is what this run actually executes. A configuration may carry a
  // model while the operator explicitly selects none/external: that run never
  // builds an observation from the model, so it does not need the IMU. Only a
  // local selection that will run a configured model needs it; an explicit
  // local without a model is refused later by the model check, which keeps that
  // more precise error.
  if (config.runtime.deployment == "real" && source == "local" &&
      !config.policy.model_path.empty() && !config.runtime.imu_required) {
    Fail("runtime.imu_required",
         "must be true for a Real deployment that runs the local policy: "
         "projected_gravity and base_ang_vel need IMU feedback");
  }
}

ApplicationConfig LoadApplicationConfig(const std::filesystem::path &path,
                                        const ConfigOverrides &overrides) {
  ApplicationConfig config;
  // The runtime snapshot comes from the phase-1 loader, so config_id/layout_id
  // are byte-identical to what the runtime publishes. The application sections
  // are read from a second parse of the same file, because LoadConfig keeps its
  // document private: startup-only cost, and the runtime digest still comes
  // from LoadConfig's own canonical form.
  config.runtime = LoadConfig(path, overrides);
  const Json document = detail::LoadDocument(path);
  // The runtime loader applied the same resolution before parsing its
  // sections; the application must read the document that profile produced,
  // not the raw base maps.
  const Json effective = detail::ResolveParallelControlProfiles(document);
  const std::string application_path = "application";
  const Json &application = ObjectMember(effective, "application", "");
  ReadInitialization(
      ObjectMember(application, "initialization", application_path),
      application_path + ".initialization", config.runtime,
      config.initialization);
  ReadSupervision(ObjectMember(application, "supervision", application_path),
                  application_path + ".supervision", config.runtime,
                  config.supervision);
  ReadPolicy(application, application_path, path, config.runtime.joint_names,
             config.policy);
  ReadExternalProducer(application, application_path, config.supervision,
                       config.external_producer);
  ReadInput(ObjectMember(effective, "input", ""), "input",
            config.runtime.bench_key, config.input);
  if (config.runtime.simulation) {
    // The loop wakes each control tick; periodic work must land on that grid.
    const std::pair<const char *, protocol::TimeUs> periods[] = {
        {"application.supervision.target_period_us",
         config.supervision.target_period_us},
        {"application.supervision.heartbeat_period_us",
         config.supervision.heartbeat_period_us},
        {"application.supervision.request_retry_us",
         config.supervision.request_retry_us}};
    for (const auto &period : periods)
      if (period.second % config.runtime.control_period_us != 0)
        Fail(period.first,
             "must be an integer multiple of the simulation control period");
  }
  config.application_config_id = Sha256(CanonicalApplication(config).dump());
  return config;
}

}  // namespace irmv::configuration
