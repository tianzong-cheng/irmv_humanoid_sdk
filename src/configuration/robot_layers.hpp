#pragma once

#include <filesystem>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "irmv/configuration/config.hpp"

namespace irmv::configuration::detail {

struct RobotLayers {
  nlohmann::json robot;
  nlohmann::json model;
  nlohmann::json simulation;
  std::vector<std::string> actuator_names;
  std::vector<ParallelAnkleConfig> parallel_ankles;
  JointArray velocity_limit{};
  JointArray torque_limit{};
  std::string backend;
  std::string deployment;
};

// Resolves run -> instance -> model (and, for Sim, the instance's simulation
// document). The backend and deployment tokens are facts of the instance, not
// of the run, so the returned layers carry the derived values.
RobotLayers ReadRobotLayers(const nlohmann::json &run,
                            const std::filesystem::path &run_path);

}  // namespace irmv::configuration::detail
