#pragma once

#include "parse_helpers.hpp"

namespace irmv::configuration::detail {

struct RobotLayers {
  Json robot;
  Json model;
  Json simulation;
  std::vector<std::string> actuator_names;
  std::vector<ParallelAnkleConfig> parallel_ankles;
  JointArray velocity_limit{};
  JointArray torque_limit{};
};

RobotLayers ReadRobotLayers(const Json &deployment,
                            const std::filesystem::path &deployment_path,
                            const std::string &backend);

}  // namespace irmv::configuration::detail
