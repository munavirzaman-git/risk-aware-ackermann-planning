#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include "av_core/cubic_spline.hpp"
#include "av_core/reference_path.hpp"

using av_core::CubicSpline1D;
using av_core::ReferencePath;
using Vec = Eigen::Vector2d;

namespace
{
// S-shaped road: a sine wave sampled every 2.5 m (curvature varies in sign and magnitude).
std::vector<Vec> sRoad()
{
  std::vector<Vec> wp;
  for (double x = 0.0; x <= 150.0 + 1e-9; x += 2.5) {
    wp.emplace_back(x, 8.0 * std::sin(2.0 * M_PI * x / 100.0));
  }
  return wp;
}
}  // namespace

TEST(CubicSpline, InterpolatesAndIsC2)
{
  const std::vector<double> t{0.0, 1.0, 2.5, 4.0, 4.5, 7.0};
  const std::vector<double> y{1.0, 3.0, -1.0, 0.5, 2.0, 0.0};
  CubicSpline1D sp(t, y);
  for (std::size_t i = 0; i < t.size(); ++i) {
    EXPECT_NEAR(sp.value(t[i]), y[i], 1e-12);
  }
  EXPECT_NEAR(sp.d2(t.front()), 0.0, 1e-12);   // natural ends
  EXPECT_NEAR(sp.d2(t.back()), 0.0, 1e-12);
  for (std::size_t i = 1; i + 1 < t.size(); ++i) {   // continuity of y, y', y'' at knots
    const double e = 1e-9;
    EXPECT_NEAR(sp.value(t[i] - e), sp.value(t[i] + e), 1e-7);
    EXPECT_NEAR(sp.d1(t[i] - e), sp.d1(t[i] + e), 1e-6);
    EXPECT_NEAR(sp.d2(t[i] - e), sp.d2(t[i] + e), 1e-6);
  }
}

TEST(CubicSpline, RejectsBadInput)
{
  EXPECT_THROW(CubicSpline1D({0.0}, {1.0}), std::invalid_argument);
  EXPECT_THROW(CubicSpline1D({0.0, 0.0}, {1.0, 2.0}), std::invalid_argument);
}

TEST(ReferencePath, StraightLineIsExact)
{
  ReferencePath p({Vec(1.0, 2.0), Vec(4.0, 6.0), Vec(7.0, 10.0)});   // 3-4-5 direction
  EXPECT_NEAR(p.length(), 10.0, 1e-9);
  const auto r = p.at(5.0);
  EXPECT_NEAR(r.x, 4.0, 1e-9);
  EXPECT_NEAR(r.y, 6.0, 1e-9);
  EXPECT_NEAR(r.theta, std::atan2(4.0, 3.0), 1e-12);
  EXPECT_NEAR(r.kappa, 0.0, 1e-12);
}

// Waypoints on a circle: interior curvature ~ 1/R, length ~ R * angle.
TEST(ReferencePath, CircleCurvatureAndLength)
{
  const double R = 30.0, span = 1.5 * M_PI;
  std::vector<Vec> wp;
  for (int i = 0; i <= 96; ++i) {
    const double a = span * i / 96.0;
    wp.emplace_back(R * std::sin(a), R * (1.0 - std::cos(a)));
  }
  ReferencePath p(wp);
  EXPECT_NEAR(p.length(), R * span, 1e-3 * R * span);
  // A cubic spline through points on a circle is not exactly a circle: with ~1.5 m waypoint
  // spacing the curvature ripples by ~0.02 %. The ends also feel the natural (zero-curvature)
  // boundary conditions, so only the middle 60 % is checked.
  double worst = 0.0;
  for (double s = 0.2 * p.length(); s <= 0.8 * p.length(); s += 0.5) {
    worst = std::max(worst, std::abs(p.at(s).kappa * R - 1.0));
  }
  std::printf("[ info ] circle R=%.0f m: max relative curvature error %.2e\n", R, worst);
  EXPECT_LT(worst, 1e-3);
}

// s is true arc length: |dr/ds| = 1, and dkappa/ds matches a numerical derivative.
TEST(ReferencePath, ArcLengthParametrisationAndDkappa)
{
  ReferencePath p(sRoad());
  const double h = 1e-4;
  for (double s = 1.0; s < p.length() - 1.0; s += 1.7) {
    const auto a = p.at(s - h), b = p.at(s + h), c = p.at(s);
    EXPECT_NEAR(std::hypot(b.x - a.x, b.y - a.y) / (2.0 * h), 1.0, 1e-6) << "s=" << s;
    EXPECT_NEAR((b.kappa - a.kappa) / (2.0 * h), c.dkappa, 1e-5) << "s=" << s;
    EXPECT_NEAR(std::atan2(b.y - a.y, b.x - a.x), c.theta, 1e-7) << "s=" << s;
  }
}

// Points placed at known (s, d) project back to s.
TEST(ReferencePath, ProjectionRecoversArcLength)
{
  ReferencePath p(sRoad());
  std::mt19937 rng(4);
  std::uniform_real_distribution<double> us(2.0, p.length() - 2.0), ud(-4.0, 4.0);
  for (int i = 0; i < 2000; ++i) {
    const double s = us(rng), d = ud(rng);
    const auto r = p.at(s);
    const double x = r.x - std::sin(r.theta) * d, y = r.y + std::cos(r.theta) * d;
    EXPECT_NEAR(p.project(x, y), s, 1e-6) << "s=" << s << " d=" << d;
    EXPECT_NEAR(p.project(x, y, s + 3.0, 10.0), s, 1e-6);   // windowed search
  }
}
