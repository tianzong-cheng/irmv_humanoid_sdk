#pragma once

#include <array>
#include <cstdio>

#include "irmv/configuration/config.hpp"

namespace irmv::configuration {

// A logical pair fault implicates the binding, not one arbitrary motor.
// The runtime can also report a specific physical actuator before projection.
struct FaultLocation {
  const char *joint = nullptr;
  const char *binding = nullptr;
  const char *sim_actuator = nullptr;
  std::array<const HardwareJointConfig *, 2> motors{};

  using Text = std::array<char, 640>;
  Text Format() const {
    Text text{};
    std::size_t used = 0;
    auto append = [&](const char *format, auto... values) {
      if (used >= text.size()) return;
      const int n = std::snprintf(text.data() + used, text.size() - used,
                                  format, values...);
      if (n > 0) used += static_cast<std::size_t>(n);
    };
    if (joint) append(" joint=%s", joint);
    if (binding) append(" binding=%s", binding);
    if (sim_actuator) append(" actuator=%s", sim_actuator);
    for (const auto *motor : motors) {
      if (motor) {
        append(" motor=%s bus=%s motor_id=%u", motor->name.c_str(),
               motor->bus.c_str(), motor->motor_id);
      }
    }
    return text;
  }
};

enum class FaultCoordinate { Axis, Actuator, Binding };

inline FaultLocation ResolveFaultLocation(
    const RuntimeConfig &config, std::size_t index,
    FaultCoordinate coordinate = FaultCoordinate::Axis) {
  FaultLocation result;
  auto motor = [&](std::size_t slot) -> const HardwareJointConfig * {
    if (!config.hardware || slot >= config.hardware->joints.size())
      return nullptr;
    return &config.hardware->joints[slot];
  };
  auto pair = [&](const ParallelBindingConfig &binding) {
    result.binding = binding.name.c_str();
    result.motors = {motor(binding.active_slots[0]),
                     motor(binding.active_slots[1])};
  };
  if (coordinate == FaultCoordinate::Binding) {
    if (index < config.parallel_bindings.size()) {
      pair(config.parallel_bindings[index]);
    }
    return result;
  }
  if (index >= config.joint_count()) return result;
  result.joint = config.joint_names[index].c_str();
  if (config.simulation && index < config.simulation->joint_mapping.size()) {
    result.sim_actuator =
        config.simulation->joint_mapping[index].actuator.c_str();
  }
  for (const auto &binding : config.parallel_bindings) {
    if (binding.control_space != ParallelControlSpace::LogicalJoint ||
        (binding.active_slots[0] != index &&
         binding.active_slots[1] != index)) {
      continue;
    }
    if (coordinate == FaultCoordinate::Axis) {
      pair(binding);
      return result;
    }
    result.joint = nullptr;
    result.binding = binding.name.c_str();
    break;
  }
  result.motors[0] = motor(index);
  return result;
}

}  // namespace irmv::configuration
