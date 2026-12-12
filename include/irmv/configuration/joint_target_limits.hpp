#pragma once

#include <cstddef>

#include "irmv/configuration/config.hpp"
#include "irmv/protocol/types.hpp"

namespace irmv::configuration {

struct JointTargetViolation {
  std::size_t joint{0};
  const char *field{nullptr};
  double value{0.0};
  double lower{0.0};
  double upper{0.0};
};

// The caller has validated shape, count and finite values. Admission and the
// runtime gate share the same configured position, velocity and effort bounds.
inline bool WithinJointTargetLimits(const RuntimeConfig &config,
                                    const protocol::JointVector &joints,
                                    JointTargetViolation *failure = nullptr) {
  for (std::size_t i = 0; i < config.joint_count(); ++i) {
    const auto within = [&](const char *field, double value, double lower,
                            double upper) {
      if (lower <= value && value <= upper) return true;
      if (failure) *failure = {i, field, value, lower, upper};
      return false;
    };
    if ((config.enforce_target_position_limits &&
         !within("q", joints.q[i], config.position_min[i],
                 config.position_max[i])) ||
        !within("dq", joints.dq[i], -config.target_velocity_limits[i],
                config.target_velocity_limits[i]) ||
        !within("kp", joints.kp[i], 0.0, config.max_kp[i]) ||
        !within("kd", joints.kd[i], 0.0, config.max_kd[i]) ||
        !within("tau_ff", joints.tau_ff[i], -config.max_tau_ff[i],
                config.max_tau_ff[i])) {
      return false;
    }
  }
  return true;
}

}  // namespace irmv::configuration
