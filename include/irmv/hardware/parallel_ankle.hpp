#pragma once

#include <array>
#include <optional>

namespace irmv::hardware {

using AnklePair = std::array<double, 2>;
using AnkleJacobian = std::array<AnklePair, 2>;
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
struct ParallelAnkleGeometry {
  std::array<AnkleRod, 2> rods{};
  AnklePoint roll_origin{};
  AnklePair minimum{};
  AnklePair maximum{};
};

struct AnkleSolution {
  AnklePair pr{};
  AnklePair ab{};
  AnkleJacobian jacobian{};  // Row: actuator; column: pitch, roll.
};

std::optional<AnkleSolution> SolveAnkleInverse(
    const ParallelAnkleGeometry &geometry, const AnklePair &pr) noexcept;

// Local solve on the selected assembly branch, seeded in the working region.
// Actuator angles are not wrapped in the residual.
std::optional<AnkleSolution> SolveAnkleForward(
    const ParallelAnkleGeometry &geometry, const AnklePair &ab,
    const AnklePair &seed) noexcept;

}  // namespace irmv::hardware
