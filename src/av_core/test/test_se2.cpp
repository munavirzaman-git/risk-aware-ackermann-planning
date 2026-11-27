#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "av_core/gauss_markov.hpp"
#include "av_core/kinematic_bicycle.hpp"
#include "av_core/se2.hpp"

using av_core::Pose2;

TEST(SE2, ComposeWithInverseIsIdentity)
{
  const Pose2 a{3.0, -1.5, 2.2};
  const Pose2 i1 = av_core::compose(a, av_core::inverse(a));
  const Pose2 i2 = av_core::compose(av_core::inverse(a), a);
  for (const auto & i : {i1, i2}) {
    EXPECT_NEAR(i.x, 0.0, 1e-12);
    EXPECT_NEAR(i.y, 0.0, 1e-12);
    EXPECT_NEAR(i.yaw, 0.0, 1e-12);
  }
}

TEST(SE2, ComposeKnownCase)
{
  const Pose2 a{1.0, 2.0, M_PI / 2.0};
  const Pose2 c = av_core::compose(a, Pose2{1.0, 0.0, 0.0});  // 1 m "forward" in a
  EXPECT_NEAR(c.x, 1.0, 1e-12);
  EXPECT_NEAR(c.y, 3.0, 1e-12);
}

TEST(SE2, IntegrateArcStraight)
{
  const Pose2 p = av_core::integrateArc(Pose2{0, 0, 0.4}, 2.0, 0.0, 3.0);
  EXPECT_NEAR(p.x, 6.0 * std::cos(0.4), 1e-12);
  EXPECT_NEAR(p.y, 6.0 * std::sin(0.4), 1e-12);
}

// Odometry integration and the planning model must agree on the same motion.
TEST(SE2, IntegrateArcMatchesKinematicBicycle)
{
  av_core::VehicleParams vp;
  av_core::KinematicBicycle model(vp);
  const double v = 4.0, steer = 0.25;
  const double omega = v * std::tan(steer) / vp.wheelbase;

  av_core::KinematicState s{0.0, 0.0, 0.1, v, steer};
  s = model.propagate(s, {}, 7.0, 0.01);

  Pose2 p{0.0, 0.0, 0.1};
  for (int i = 0; i < 70; ++i) {   // coarse 0.1 s steps: still exact for an arc
    p = av_core::integrateArc(p, v, omega, 0.1);
  }
  EXPECT_NEAR(p.x, s.x, 1e-6);
  EXPECT_NEAR(p.y, s.y, 1e-6);
  EXPECT_NEAR(av_core::normalizeAngle(p.yaw - s.yaw), 0.0, 1e-9);
}

TEST(GaussMarkov, StationaryVarianceAndCorrelation)
{
  const double sigma = 0.3, tau = 2.0, dt = 0.5;
  av_core::GaussMarkov gm(sigma, tau, 7u);
  const int n = 400000;
  std::vector<double> x(n);
  for (int i = 0; i < n; ++i) {
    x[i] = gm.step(dt);
  }
  double m = 0.0, v = 0.0, c1 = 0.0;
  for (double xi : x) {
    m += xi;
  }
  m /= n;
  for (int i = 0; i < n; ++i) {
    v += (x[i] - m) * (x[i] - m);
    if (i > 0) {
      c1 += (x[i] - m) * (x[i - 1] - m);
    }
  }
  v /= n;
  c1 /= (n - 1);
  EXPECT_NEAR(std::sqrt(v), sigma, 0.03 * sigma);
  EXPECT_NEAR(c1 / v, std::exp(-dt / tau), 0.01);
}

TEST(GaussMarkov, WhiteWhenTauNonPositive)
{
  av_core::GaussMarkov gm(1.0, 0.0, 3u);
  const int n = 200000;
  double prev = gm.value(), c1 = 0.0, v = 0.0;
  for (int i = 0; i < n; ++i) {
    const double x = gm.step(0.01);
    c1 += x * prev;
    v += x * x;
    prev = x;
  }
  EXPECT_NEAR(std::sqrt(v / n), 1.0, 0.02);
  EXPECT_NEAR(c1 / v, 0.0, 0.01);
}

TEST(GaussMarkov, ZeroSigmaIsZero)
{
  av_core::GaussMarkov gm(0.0, 1.0, 1u);
  for (int i = 0; i < 100; ++i) {
    EXPECT_DOUBLE_EQ(gm.step(0.1), 0.0);
  }
}
