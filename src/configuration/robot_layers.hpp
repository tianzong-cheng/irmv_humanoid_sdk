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
  std::filesystem::path urdf_path;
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

// Resolve the model through the instance even when simulation bypasses all
// physical device bindings.
RobotLayers ReadRobotLayers(const nlohmann::json &run,
                            const std::filesystem::path &run_path,
                            const ConfigOverrides &overrides = {});

}  // namespace irmv::configuration::detail
