#pragma once

#include <array>
#include <optional>

namespace irmv::kinematics {

// A pair of joint coordinates: actuator angles on one side, logical joint
// angles on the other.
using AxisPair = std::array<double, 2>;
// Rows are actuators, columns are logical joints. This is d(actuators)/d
// (logical joints), so J maps logical velocity to actuator velocity and J^T
// maps actuator torque to logical torque.
using Jacobian = std::array<AxisPair, 2>;
using AnklePoint = std::array<double, 3>;

struct AnkleRod {
  AnklePoint pivot{};
  AnklePoint crank_cos{};
  AnklePoint crank_sin{};
  AnklePoint foot_attachment{};
  double length{0};
  int branch{0};
};

// Metres and radians. In the neutral ankle frame the origin is the pitch
// pivot, and roll_origin is the offset to the roll pivot before pitch.
// Crank vectors are equal-length orthogonal bases in each motor plane.
struct TwoRodAnkleGeometry {
  std::array<AnkleRod, 2> rods{};
  AnklePoint roll_origin{};
  AxisPair minimum{};
  AxisPair maximum{};
};

struct ParallelSolution {
  AxisPair actuators{};
  AxisPair logical_joints{};
  Jacobian jacobian{};  // Row: actuator; column: logical joint.
};

// Closure from logical joints to actuator angles on the configured assembly
// branch. The logical pose must lie inside the geometry's working bounds.
std::optional<ParallelSolution> SolveActuators(
    const TwoRodAnkleGeometry &geometry,
    const AxisPair &logical_joints) noexcept;

// Local solve on the selected assembly branch, seeded in the working region.
// Actuator angles are not wrapped in the residual.
std::optional<ParallelSolution> SolveLogicalJoints(
    const TwoRodAnkleGeometry &geometry, const AxisPair &actuators,
    const AxisPair &logical_seed) noexcept;

// Allocation-free velocity and torque transforms around a closure Jacobian.
// Each returns no value when the input or the result is nonfinite; the inverse
// transforms also refuse a singular Jacobian.
std::optional<AxisPair> ActuatorVelocityFromLogical(
    const Jacobian &jacobian, const AxisPair &logical_velocity) noexcept;
std::optional<AxisPair> LogicalVelocityFromActuator(
    const Jacobian &jacobian, const AxisPair &actuator_velocity) noexcept;
std::optional<AxisPair> LogicalTorqueFromActuator(
    const Jacobian &jacobian, const AxisPair &actuator_torque) noexcept;
std::optional<AxisPair> ActuatorTorqueFromLogical(
    const Jacobian &jacobian, const AxisPair &logical_torque) noexcept;

}  // namespace irmv::kinematics
