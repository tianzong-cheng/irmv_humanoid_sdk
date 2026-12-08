#include "irmv/kinematics/parallel_joint.hpp"

#include <algorithm>
#include <cmath>

namespace irmv::kinematics {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kTolerance = 1e-10;

AnklePoint Subtract(const AnklePoint &a, const AnklePoint &b) noexcept {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

double Dot(const AnklePoint &a, const AnklePoint &b) noexcept {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool IsFinitePair(const AxisPair &value) noexcept {
  return std::isfinite(value[0]) && std::isfinite(value[1]);
}

bool InWorkspace(const TwoRodAnkleGeometry &geometry,
                 const AxisPair &logical_joints) noexcept {
  for (int i = 0; i < 2; ++i) {
    if (!std::isfinite(geometry.minimum[i]) ||
        !std::isfinite(geometry.maximum[i]) ||
        !(geometry.minimum[i] <= logical_joints[i] &&
          logical_joints[i] <= geometry.maximum[i])) {
      return false;
    }
  }
  return true;
}

double Determinant(const Jacobian &j) noexcept {
  return j[0][0] * j[1][1] - j[0][1] * j[1][0];
}

// A closure Jacobian is invertible when its determinant is significant
// relative to its largest entry. This is the gate shared by the solver and
// the inverse transforms.
bool IsInvertible(const Jacobian &j) noexcept {
  const double scale = std::max({std::abs(j[0][0]), std::abs(j[0][1]),
                                 std::abs(j[1][0]), std::abs(j[1][1])});
  return std::isfinite(scale) &&
         std::abs(Determinant(j)) > kTolerance * scale * scale;
}

// A closure with finite entries can still overflow its determinant. The
// solver's relative gate does not require a finite determinant, but a
// division does: return one only when both the determinant and its relative
// magnitude are usable.
std::optional<double> FiniteInverseDeterminant(const Jacobian &j) noexcept {
  const double det = Determinant(j);
  const double scale = std::max({std::abs(j[0][0]), std::abs(j[0][1]),
                                 std::abs(j[1][0]), std::abs(j[1][1])});
  if (!std::isfinite(det) || !std::isfinite(scale) ||
      !(std::abs(det) > kTolerance * scale * scale)) {
    return std::nullopt;
  }
  return det;
}

struct RodTerms {
  AnklePoint attachment;
  double radius_squared;
  double length_squared;
  double minimum_projection;
};

using GeometryTerms = std::array<RodTerms, 2>;

std::optional<GeometryTerms> PrepareTerms(
    const TwoRodAnkleGeometry &geometry) noexcept {
  GeometryTerms result;
  for (std::size_t i = 0; i < result.size(); ++i) {
    const auto &rod = geometry.rods[i];
    const double radius_squared = Dot(rod.crank_cos, rod.crank_cos);
    const double tolerance = kTolerance * radius_squared;
    if (!std::isfinite(rod.length) || !(rod.length > 0) ||
        (rod.branch != -1 && rod.branch != 1) ||
        !std::isfinite(radius_squared) || !(radius_squared > 0) ||
        !(std::abs(Dot(rod.crank_sin, rod.crank_sin) - radius_squared) <=
          tolerance) ||
        !(std::abs(Dot(rod.crank_cos, rod.crank_sin)) <= tolerance)) {
      return std::nullopt;
    }
    result[i] = {Subtract(rod.foot_attachment, geometry.roll_origin),
                 radius_squared, rod.length * rod.length,
                 kTolerance * rod.length * std::sqrt(radius_squared)};
  }
  return result;
}

std::optional<ParallelSolution> SolveInverse(
    const TwoRodAnkleGeometry &geometry, const GeometryTerms &terms,
    const AxisPair &logical_joints) noexcept {
  if (!InWorkspace(geometry, logical_joints)) {
    return std::nullopt;
  }
  ParallelSolution result;
  result.logical_joints = logical_joints;
  const double cp = std::cos(logical_joints[0]);
  const double sp = std::sin(logical_joints[0]);
  const double cr = std::cos(logical_joints[1]);
  const double sr = std::sin(logical_joints[1]);
  for (std::size_t i = 0; i < terms.size(); ++i) {
    const auto &rod = geometry.rods[i];
    const auto &term = terms[i];
    const auto &attachment = term.attachment;
    const double ry = cr * attachment[1] - sr * attachment[2];
    const double rz = sr * attachment[1] + cr * attachment[2];
    const double x = rod.foot_attachment[0];
    const double z = rz + geometry.roll_origin[2];
    const AnklePoint foot{cp * x + sp * z, ry + geometry.roll_origin[1],
                          -sp * x + cp * z};
    const auto d = Subtract(foot, rod.pivot);
    // The rod closure reduces to a*cos(AB) + b*sin(AB) = c.
    const double a = Dot(d, rod.crank_cos);
    const double b = Dot(d, rod.crank_sin);
    const double c =
        (Dot(d, d) + term.radius_squared - term.length_squared) / 2;
    const double ratio = c / std::hypot(a, b);
    if (!(std::abs(ratio) < 1 - kTolerance)) {
      return std::nullopt;
    }
    const double angle = std::remainder(
        std::atan2(b, a) + rod.branch * std::acos(ratio), kTwoPi);
    const double ca = std::cos(angle);
    const double sa = std::sin(angle);
    AnklePoint link;
    AnklePoint crank_derivative;
    for (int k = 0; k < 3; ++k) {
      link[k] = d[k] - ca * rod.crank_cos[k] - sa * rod.crank_sin[k];
      crank_derivative[k] = -sa * rod.crank_cos[k] + ca * rod.crank_sin[k];
    }
    const double denominator = Dot(link, crank_derivative);
    if (!(std::abs(denominator) > term.minimum_projection)) {
      return std::nullopt;
    }
    result.actuators[i] = angle;
    result.jacobian[i] = {Dot(link, {foot[2], 0, -foot[0]}) / denominator,
                          Dot(link, {sp * ry, -rz, cp * ry}) / denominator};
  }
  if (!IsInvertible(result.jacobian)) {
    return std::nullopt;
  }
  return result;
}

}  // namespace

std::optional<ParallelSolution> SolveActuators(
    const TwoRodAnkleGeometry &geometry,
    const AxisPair &logical_joints) noexcept {
  const auto terms = PrepareTerms(geometry);
  return terms ? SolveInverse(geometry, *terms, logical_joints) : std::nullopt;
}

std::optional<ParallelSolution> SolveLogicalJoints(
    const TwoRodAnkleGeometry &geometry, const AxisPair &actuators,
    const AxisPair &logical_seed) noexcept {
  if (!IsFinitePair(actuators)) {
    return std::nullopt;
  }
  const auto terms = PrepareTerms(geometry);
  if (!terms) return std::nullopt;
  auto solution = SolveInverse(geometry, *terms, logical_seed);
  for (int iteration = 0; solution && iteration < 20; ++iteration) {
    const double a = actuators[0] - solution->actuators[0];
    const double b = actuators[1] - solution->actuators[1];
    const double error = std::hypot(a, b);
    if (error <= kTolerance) {
      return solution;
    }
    const auto &j = solution->jacobian;
    const double det = Determinant(j);
    const double dp = (j[1][1] * a - j[0][1] * b) / det;
    const double dr = (j[0][0] * b - j[1][0] * a) / det;
    const auto logical = solution->logical_joints;
    solution.reset();
    for (double step = 1; step >= 1.0 / 128; step *= 0.5) {
      auto next = SolveInverse(
          geometry, *terms, {logical[0] + step * dp, logical[1] + step * dr});
      if (next && std::hypot(actuators[0] - next->actuators[0],
                             actuators[1] - next->actuators[1]) < error) {
        solution = next;
        break;
      }
    }
  }
  return std::nullopt;
}

std::optional<AxisPair> ActuatorVelocityFromLogical(
    const Jacobian &jacobian, const AxisPair &logical_velocity) noexcept {
  const AxisPair result{jacobian[0][0] * logical_velocity[0] +
                            jacobian[0][1] * logical_velocity[1],
                        jacobian[1][0] * logical_velocity[0] +
                            jacobian[1][1] * logical_velocity[1]};
  return IsFinitePair(result) ? std::optional<AxisPair>(result) : std::nullopt;
}

std::optional<AxisPair> LogicalVelocityFromActuator(
    const Jacobian &jacobian, const AxisPair &actuator_velocity) noexcept {
  const auto det = FiniteInverseDeterminant(jacobian);
  if (!det) {
    return std::nullopt;
  }
  const AxisPair result{(jacobian[1][1] * actuator_velocity[0] -
                         jacobian[0][1] * actuator_velocity[1]) /
                            *det,
                        (jacobian[0][0] * actuator_velocity[1] -
                         jacobian[1][0] * actuator_velocity[0]) /
                            *det};
  return IsFinitePair(result) ? std::optional<AxisPair>(result) : std::nullopt;
}

std::optional<AxisPair> LogicalTorqueFromActuator(
    const Jacobian &jacobian, const AxisPair &actuator_torque) noexcept {
  const AxisPair result{
      jacobian[0][0] * actuator_torque[0] + jacobian[1][0] * actuator_torque[1],
      jacobian[0][1] * actuator_torque[0] +
          jacobian[1][1] * actuator_torque[1]};
  return IsFinitePair(result) ? std::optional<AxisPair>(result) : std::nullopt;
}

std::optional<AxisPair> ActuatorTorqueFromLogical(
    const Jacobian &jacobian, const AxisPair &logical_torque) noexcept {
  const auto det = FiniteInverseDeterminant(jacobian);
  if (!det) {
    return std::nullopt;
  }
  const AxisPair result{(jacobian[1][1] * logical_torque[0] -
                         jacobian[1][0] * logical_torque[1]) /
                            *det,
                        (jacobian[0][0] * logical_torque[1] -
                         jacobian[0][1] * logical_torque[0]) /
                            *det};
  return IsFinitePair(result) ? std::optional<AxisPair>(result) : std::nullopt;
}

}  // namespace irmv::kinematics
