#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

#include "av_core/frenet.hpp"
#include "av_core/kinematic_bicycle.hpp"
#include "av_core/polynomial.hpp"
#include "av_core/reference_path.hpp"

using namespace av_core;
using Vec = Eigen::Vector2d;

namespace
{
ReferencePath sRoad()
{
  std::vector<Vec> wp;
  for (double x = 0.0; x <= 150.0 + 1e-9; x += 2.5) {
    wp.emplace_back(x, 8.0 * std::sin(2.0 * M_PI * x / 100.0));
  }
  return ReferencePath(wp);
}
}  // namespace

// Frenet -> Cartesian -> (projection) -> Frenet recovers every component.
TEST(Frenet, RoundTrip)
{
  const auto path = sRoad();
  std::mt19937 rng(21);
  std::uniform_real_distribution<double> us(5.0, path.length() - 5.0), ud(-3.5, 3.5),
  udp(-0.3, 0.3), udpp(-0.05, 0.05), usd(0.5, 20.0), usdd(-3.0, 3.0);
  for (int i = 0; i < 3000; ++i) {
    FrenetState f{us(rng), usd(rng), usdd(rng), ud(rng), udp(rng), udpp(rng)};
    const CartesianState c = frenetToCartesian(path.at(f.s), f);
    const double s_proj = path.project(c.x, c.y, f.s, 5.0);
    const FrenetState g = cartesianToFrenet(path.at(s_proj), c);
    ASSERT_NEAR(g.s, f.s, 1e-6);
    ASSERT_NEAR(g.d, f.d, 1e-6);
    ASSERT_NEAR(g.d_p, f.d_p, 1e-6);
    ASSERT_NEAR(g.d_pp, f.d_pp, 1e-6);
    ASSERT_NEAR(g.s_d, f.s_d, 1e-6);
    ASSERT_NEAR(g.s_dd, f.s_dd, 1e-6);
  }
}

// The curvature, speed and acceleration given by the conversion formulas agree with the
// geometry of the resulting Cartesian trajectory, computed numerically.
TEST(Frenet, CurvatureSpeedAccelerationMatchNumerics)
{
  const auto path = sRoad();
  const QuarticPolynomial lon(20.0, 8.0, 0.5, 12.0, 0.0, 5.0);
  const QuinticPolynomial lat(-0.5, 0.0, 0.0, 3.0, 0.0, 0.0, 5.0);   // lane change, d(t)
  auto state = [&](double t) {
      FrenetState f;
      f.s = lon.p(t);
      f.s_d = lon.dp(t);
      f.s_dd = lon.ddp(t);
      f.d = lat.p(t);
      lateralTimeToSpatial(f.s_d, f.s_dd, lat.dp(t), lat.ddp(t), f.d_p, f.d_pp);
      return frenetToCartesian(path.at(f.s), f);
    };
  const double h = 1e-4;
  for (double t = 0.2; t < 4.8; t += 0.3) {
    const auto a = state(t - h), b = state(t), c = state(t + h);
    const double vx = (c.x - a.x) / (2 * h), vy = (c.y - a.y) / (2 * h);
    const double ax = (c.x - 2 * b.x + a.x) / (h * h), ay = (c.y - 2 * b.y + a.y) / (h * h);
    const double v = std::hypot(vx, vy);
    EXPECT_NEAR(b.v, v, 1e-5) << "t=" << t;
    EXPECT_NEAR(b.theta, std::atan2(vy, vx), 1e-6) << "t=" << t;
    EXPECT_NEAR(b.kappa, (vx * ay - vy * ax) / (v * v * v), 1e-4) << "t=" << t;
    EXPECT_NEAR(b.a, (vx * ax + vy * ay) / v, 1e-3) << "t=" << t;
  }
}

TEST(Frenet, SingularityGuard)
{
  // Circle of radius 20 m turning left: the centre of curvature is at d = +20.
  std::vector<Vec> wp;
  for (int i = 0; i <= 40; ++i) {
    const double a = M_PI * i / 40.0;
    wp.emplace_back(20.0 * std::sin(a), 20.0 * (1.0 - std::cos(a)));
  }
  ReferencePath p(wp);
  FrenetState f;
  f.s = 0.5 * p.length();
  f.s_d = 5.0;
  f.d = 20.5;
  EXPECT_THROW(frenetToCartesian(p.at(f.s), f), std::domain_error);
  CartesianState c;
  const auto r = p.at(10.0);
  c.x = r.x;
  c.y = r.y;
  c.theta = r.theta + M_PI;   // driving against the road direction
  c.v = 3.0;
  EXPECT_THROW(cartesianToFrenet(r, c), std::domain_error);
}

TEST(Polynomial, QuinticBoundaryConditions)
{
  std::mt19937 rng(8);
  std::uniform_real_distribution<double> u(-5.0, 5.0), uT(0.5, 8.0);
  for (int i = 0; i < 1000; ++i) {
    const double x0 = u(rng), v0 = u(rng), a0 = u(rng), x1 = u(rng), v1 = u(rng), a1 = u(rng);
    const double T = uT(rng);
    QuinticPolynomial q(x0, v0, a0, x1, v1, a1, T);
    ASSERT_NEAR(q.p(0), x0, 1e-9);
    ASSERT_NEAR(q.dp(0), v0, 1e-9);
    ASSERT_NEAR(q.ddp(0), a0, 1e-9);
    ASSERT_NEAR(q.p(T), x1, 1e-9);
    ASSERT_NEAR(q.dp(T), v1, 1e-9);
    ASSERT_NEAR(q.ddp(T), a1, 1e-9);
  }
}

TEST(Polynomial, QuarticBoundaryConditions)
{
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> u(-5.0, 5.0), uT(0.5, 8.0);
  for (int i = 0; i < 1000; ++i) {
    const double x0 = u(rng), v0 = u(rng), a0 = u(rng), v1 = u(rng), a1 = u(rng), T = uT(rng);
    QuarticPolynomial q(x0, v0, a0, v1, a1, T);
    ASSERT_NEAR(q.p(0), x0, 1e-9);
    ASSERT_NEAR(q.dp(0), v0, 1e-9);
    ASSERT_NEAR(q.ddp(0), a0, 1e-9);
    ASSERT_NEAR(q.dp(T), v1, 1e-9);
    ASSERT_NEAR(q.ddp(T), a1, 1e-9);
  }
}

// Analytic jerk integral equals numerical quadrature, and the quintic is jerk-optimal:
// perturbing it while keeping the boundary conditions only increases integral jerk^2.
TEST(Polynomial, JerkIntegralAndOptimality)
{
  const QuinticPolynomial q(0.0, 1.0, 0.5, 3.5, 0.0, 0.0, 4.0);
  double num = 0.0;
  const int n = 20000;
  for (int i = 0; i < n; ++i) {
    const double t = (i + 0.5) * 4.0 / n;
    num += q.dddp(t) * q.dddp(t) * 4.0 / n;
  }
  EXPECT_NEAR(q.jerkSquaredIntegral(), num, 1e-6 * num);
  // Perturbation phi(t) = t^3 (T - t)^3 vanishes with its first two derivatives at both ends.
  const double T = 4.0;
  for (double eps : {-0.01, 0.01}) {
    double pert = 0.0;
    for (int i = 0; i < n; ++i) {
      const double t = (i + 0.5) * T / n;
      // third derivative of t^3 (T-t)^3
      const double phi3 = 6.0 * std::pow(T - t, 3) - 54.0 * t * std::pow(T - t, 2) +
        54.0 * t * t * (T - t) - 6.0 * t * t * t;
      const double j = q.dddp(t) + eps * phi3;
      pert += j * j * T / n;
    }
    EXPECT_GT(pert, q.jerkSquaredIntegral());
  }
  const QuarticPolynomial r(0.0, 5.0, 0.0, 10.0, 0.0, 6.0);
  double numr = 0.0;
  for (int i = 0; i < n; ++i) {
    const double t = (i + 0.5) * 6.0 / n;
    numr += r.dddp(t) * r.dddp(t) * 6.0 / n;
  }
  EXPECT_NEAR(r.jerkSquaredIntegral(), numr, 1e-6 * numr);
}
