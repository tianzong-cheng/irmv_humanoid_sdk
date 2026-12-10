#pragma once

#include <cmath>
#include <cstddef>

#include "irmv/configuration/config.hpp"
#include "irmv/protocol/types.hpp"

namespace irmv::configuration {

// The caller has validated shape, count and finite values. Admission and the
// runtime gate share the same configured position, velocity and effort bounds.
inline bool WithinJointTargetLimits(const RuntimeConfig &config,
                                    const protocol::JointVector &joints) {
  for (std::size_t i = 0; i < config.joint_count(); ++i) {
    if (joints.q[i] < config.position_min[i] ||
        joints.q[i] > config.position_max[i] ||
        !(std::abs(joints.dq[i]) <= config.target_velocity_limits[i]) ||
        joints.kp[i] < 0.0 || joints.kp[i] > config.max_kp[i] ||
        joints.kd[i] < 0.0 || joints.kd[i] > config.max_kd[i] ||
        !(std::abs(joints.tau_ff[i]) <= config.max_tau_ff[i])) {
      return false;
    }
  }
  return true;
}

}  // namespace irmv::configuration
