#include <cmath>
#include <limits>

#include "irmv/kinematics/parallel_joint.hpp"
#include "support/check.hpp"

using namespace irmv::kinematics;

int main() {
  // Neutral rods are vertical. A roll moves the attachment heights in
  // opposite directions; a pitch moves both along the same direction.
  for (double length : {0.15, 0.18}) {
    TwoRodAnkleGeometry geometry;
    geometry.rods = {{{{0.03, -0.02, length},
                       {0.01, 0, 0},
                       {0, 0, 0.01},
                       {0.04, -0.02, 0},
                       length,
                       1},
                      {{0.03, 0.02, length},
                       {0.01, 0, 0},
                       {0, 0, 0.01},
                       {0.04, 0.02, 0},
                       length,
                       1}}};
    geometry.minimum = {-0.4, -0.3};
    geometry.maximum = {0.4, 0.3};
    const auto neutral = SolveActuators(geometry, {0, 0});
    CHECK(neutral);
    CHECK(std::abs(neutral->actuators[0]) < 1e-10);
    CHECK(std::abs(neutral->actuators[1]) < 1e-10);
    CHECK(std::abs(neutral->jacobian[0][0] + 4) < 1e-9);
    CHECK(std::abs(neutral->jacobian[0][1] + 2) < 1e-9);
    CHECK(std::abs(neutral->jacobian[1][1] - 2) < 1e-9);
    const auto pose = SolveActuators(geometry, {0.06, -0.03});
    CHECK(pose);
    const auto recovered =
        SolveLogicalJoints(geometry, pose->actuators, {0, 0});
    CHECK(recovered);
    CHECK(std::abs(recovered->logical_joints[0] - 0.06) < 1e-8);
    CHECK(std::abs(recovered->logical_joints[1] + 0.03) < 1e-8);
    for (int axis = 0; axis < 2; ++axis) {
      auto plus = pose->logical_joints;
      auto minus = pose->logical_joints;
      plus[axis] += 1e-6;
      minus[axis] -= 1e-6;
      const auto a = SolveActuators(geometry, plus);
      const auto b = SolveActuators(geometry, minus);
      CHECK(a && b);
      for (int rod = 0; rod < 2; ++rod) {
        CHECK(std::abs((a->actuators[rod] - b->actuators[rod]) / 2e-6 -
                       pose->jacobian[rod][axis]) < 1e-6);
      }
    }
    CHECK(!SolveActuators(geometry, {0.5, 0}));
    CHECK(!SolveLogicalJoints(geometry, {3.141592653589793, 0}, {0, 0}));
    geometry.rods[1] = geometry.rods[0];
    CHECK(!SolveActuators(geometry, {0, 0}));
  }

  // J maps logical velocity to actuator velocity (rows: actuator, columns:
  // logical) and J^T maps actuator torque to logical torque. The matrix is
  // deliberately non-diagonal so an omitted transpose is visible.
  const Jacobian jacobian{{{2, 1}, {0, 3}}};
  const auto actuator_velocity = ActuatorVelocityFromLogical(jacobian, {1, 2});
  CHECK(actuator_velocity);
  CHECK(std::abs((*actuator_velocity)[0] - 4) < 1e-12);
  CHECK(std::abs((*actuator_velocity)[1] - 6) < 1e-12);

  const auto logical_torque = LogicalTorqueFromActuator(jacobian, {2, 3});
  CHECK(logical_torque);
  CHECK(std::abs((*logical_torque)[0] - 4) < 1e-12);
  CHECK(std::abs((*logical_torque)[1] - 11) < 1e-12);

  const auto recovered_velocity =
      LogicalVelocityFromActuator(jacobian, *actuator_velocity);
  CHECK(recovered_velocity);
  CHECK(std::abs((*recovered_velocity)[0] - 1) < 1e-12);
  CHECK(std::abs((*recovered_velocity)[1] - 2) < 1e-12);

  const auto recovered_torque =
      ActuatorTorqueFromLogical(jacobian, *logical_torque);
  CHECK(recovered_torque);
  CHECK(std::abs((*recovered_torque)[0] - 2) < 1e-12);
  CHECK(std::abs((*recovered_torque)[1] - 3) < 1e-12);

  // A singular Jacobian has no inverse velocity or torque transform.
  const Jacobian singular{{{1, 2}, {2, 4}}};
  CHECK(!LogicalVelocityFromActuator(singular, {1, 2}));
  CHECK(!ActuatorTorqueFromLogical(singular, {1, 2}));

  // No transform may manufacture a nonfinite result.
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  CHECK(!ActuatorVelocityFromLogical(jacobian, {kInfinity, 0}));
  CHECK(!LogicalTorqueFromActuator(jacobian, {kInfinity, 0}));
  CHECK(!LogicalVelocityFromActuator(jacobian, {kInfinity, 0}));
  CHECK(!ActuatorTorqueFromLogical(jacobian, {kInfinity, 0}));

  // Finite entries can still produce an infinite determinant. Both inverse
  // transforms must refuse that closure instead of dividing by infinity.
  const Jacobian overflowing{{{1e155, 0}, {0, 1e155}}};
  CHECK(!LogicalVelocityFromActuator(overflowing, {1, 1}));
  CHECK(!ActuatorTorqueFromLogical(overflowing, {1, 1}));
}
