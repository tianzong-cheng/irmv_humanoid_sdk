#pragma once

#include <filesystem>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "irmv/configuration/config.hpp"

namespace irmv::configuration::detail {

struct RobotLayers {
  // The effective run document after any matching parallel control profile has
  // replaced its named sections. Both the runtime and the application parse
  // this document, so they never disagree about the active layout.
  nlohmann::json run;
  nlohmann::json robot;
  nlohmann::json model;
  nlohmann::json simulation;
  std::vector<std::string> actuator_names;
  std::vector<std::string> logical_joint_names;
  std::vector<ParallelBindingConfig> parallel_bindings;
  JointArray velocity_limit{};
  JointArray torque_limit{};
  std::string backend;
  std::string deployment;
};

// Applies the optional `parallel_control_profiles` array to the run document.
// A selection that is not all logical joints must match exactly one declared
// profile, whose overrides replace the named sections wholesale. The returned
// document is otherwise a copy of the input, so callers that never declare a
// profile hash the same bytes they always did.
nlohmann::json ResolveParallelControlProfiles(const nlohmann::json &run);

// Resolves run -> instance -> model (and, for Sim, the instance's simulation
// document). The backend and deployment tokens are facts of the instance, not
// of the run, so the returned layers carry the derived values. The run document
// is first passed through ResolveParallelControlProfiles.
RobotLayers ReadRobotLayers(const nlohmann::json &run,
                            const std::filesystem::path &run_path);

}  // namespace irmv::configuration::detail
