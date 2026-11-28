#include "irmv/hardware/parallel_ankle.hpp"

#include <algorithm>
#include <cmath>

namespace irmv::hardware {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kTolerance = 1e-10;

AnklePoint Subtract(const AnklePoint &a, const AnklePoint &b) noexcept {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

double Dot(const AnklePoint &a, const AnklePoint &b) noexcept {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

bool InWorkspace(const ParallelAnkleGeometry &geometry,
                 const AnklePair &pr) noexcept {
  for (int i = 0; i < 2; ++i) {
    if (!std::isfinite(geometry.minimum[i]) ||
        !std::isfinite(geometry.maximum[i]) ||
        !(geometry.minimum[i] <= pr[i] && pr[i] <= geometry.maximum[i])) {
      return false;
    }
  }
  return true;
}

double Determinant(const AnkleJacobian &j) noexcept {
  return j[0][0] * j[1][1] - j[0][1] * j[1][0];
}

struct RodTerms {
  AnklePoint attachment;
  double radius_squared;
  double length_squared;
  double minimum_projection;
};

using GeometryTerms = std::array<RodTerms, 2>;

std::optional<GeometryTerms> PrepareTerms(
    const ParallelAnkleGeometry &geometry) noexcept {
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

std::optional<AnkleSolution> SolveInverse(const ParallelAnkleGeometry &geometry,
                                          const GeometryTerms &terms,
                                          const AnklePair &pr) noexcept {
  if (!InWorkspace(geometry, pr)) {
    return std::nullopt;
  }
  AnkleSolution result;
  result.pr = pr;
  const double cp = std::cos(pr[0]);
  const double sp = std::sin(pr[0]);
  const double cr = std::cos(pr[1]);
  const double sr = std::sin(pr[1]);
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
    result.ab[i] = angle;
    result.jacobian[i] = {Dot(link, {foot[2], 0, -foot[0]}) / denominator,
                          Dot(link, {sp * ry, -rz, cp * ry}) / denominator};
  }
  const auto &j = result.jacobian;
  const double scale = std::max({std::abs(j[0][0]), std::abs(j[0][1]),
                                 std::abs(j[1][0]), std::abs(j[1][1])});
  if (!std::isfinite(scale) ||
      !(std::abs(Determinant(j)) > kTolerance * scale * scale)) {
    return std::nullopt;
  }
  return result;
}

}  // namespace

std::optional<AnkleSolution> SolveAnkleInverse(
    const ParallelAnkleGeometry &geometry, const AnklePair &pr) noexcept {
  const auto terms = PrepareTerms(geometry);
  return terms ? SolveInverse(geometry, *terms, pr) : std::nullopt;
}

std::optional<AnkleSolution> SolveAnkleForward(
    const ParallelAnkleGeometry &geometry, const AnklePair &ab,
    const AnklePair &seed) noexcept {
  if (!std::isfinite(ab[0]) || !std::isfinite(ab[1])) {
    return std::nullopt;
  }
  const auto terms = PrepareTerms(geometry);
  if (!terms) return std::nullopt;
  auto solution = SolveInverse(geometry, *terms, seed);
  for (int iteration = 0; solution && iteration < 20; ++iteration) {
    const double a = ab[0] - solution->ab[0];
    const double b = ab[1] - solution->ab[1];
    const double error = std::hypot(a, b);
    if (error <= kTolerance) {
      return solution;
    }
    const auto &j = solution->jacobian;
    const double det = Determinant(j);
    const double dp = (j[1][1] * a - j[0][1] * b) / det;
    const double dr = (j[0][0] * b - j[1][0] * a) / det;
    const auto pr = solution->pr;
    solution.reset();
    for (double step = 1; step >= 1.0 / 128; step *= 0.5) {
      auto next = SolveInverse(geometry, *terms,
                               {pr[0] + step * dp, pr[1] + step * dr});
      if (next &&
          std::hypot(ab[0] - next->ab[0], ab[1] - next->ab[1]) < error) {
        solution = next;
        break;
      }
    }
  }
  return std::nullopt;
}

}  // namespace irmv::hardware
