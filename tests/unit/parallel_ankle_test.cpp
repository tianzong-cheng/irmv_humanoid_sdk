#include "irmv/hardware/parallel_ankle.hpp"

#include <cmath>

#include "support/check.hpp"

using namespace irmv::hardware;

int main() {
  // Neutral rods are vertical. A roll moves the attachment heights in
  // opposite directions; a pitch moves both along the same direction.
  for (double length : {0.15, 0.18}) {
    ParallelAnkleGeometry geometry;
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
    const auto neutral = SolveAnkleInverse(geometry, {0, 0});
    CHECK(neutral);
    CHECK(std::abs(neutral->ab[0]) < 1e-10);
    CHECK(std::abs(neutral->ab[1]) < 1e-10);
    CHECK(std::abs(neutral->jacobian[0][0] + 4) < 1e-9);
    CHECK(std::abs(neutral->jacobian[0][1] + 2) < 1e-9);
    CHECK(std::abs(neutral->jacobian[1][1] - 2) < 1e-9);
    const auto pose = SolveAnkleInverse(geometry, {0.06, -0.03});
    CHECK(pose);
    const auto recovered = SolveAnkleForward(geometry, pose->ab, {0, 0});
    CHECK(recovered);
    CHECK(std::abs(recovered->pr[0] - 0.06) < 1e-8);
    CHECK(std::abs(recovered->pr[1] + 0.03) < 1e-8);
    for (int axis = 0; axis < 2; ++axis) {
      auto plus = pose->pr;
      auto minus = pose->pr;
      plus[axis] += 1e-6;
      minus[axis] -= 1e-6;
      const auto a = SolveAnkleInverse(geometry, plus);
      const auto b = SolveAnkleInverse(geometry, minus);
      CHECK(a && b);
      for (int rod = 0; rod < 2; ++rod) {
        CHECK(std::abs((a->ab[rod] - b->ab[rod]) / 2e-6 -
                       pose->jacobian[rod][axis]) < 1e-6);
      }
    }
    CHECK(!SolveAnkleInverse(geometry, {0.5, 0}));
    CHECK(!SolveAnkleForward(geometry, {3.141592653589793, 0}, {0, 0}));
    geometry.rods[1] = geometry.rods[0];
    CHECK(!SolveAnkleInverse(geometry, {0, 0}));
  }
}
