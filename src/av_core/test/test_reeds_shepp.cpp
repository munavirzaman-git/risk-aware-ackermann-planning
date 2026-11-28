#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <random>
#include <stdexcept>

#include "av_core/kinematic_bicycle.hpp"
#include "av_core/reeds_shepp.hpp"
#include "av_core/se2.hpp"

using av_core::Pose2;
using av_core::ReedsShepp;

namespace
{
constexpr double kRho = 4.67;  // ~ L / tan(max_steer) of the vehicle

double angDiff(double a, double b) {return av_core::normalizeAngle(a - b);}

Pose2 randomPose(std::mt19937 & rng, double span)
{
  std::uniform_real_distribution<double> pos(-span, span), ang(-M_PI, M_PI);
  return Pose2{pos(rng), pos(rng), ang(rng)};
}
}  // namespace

TEST(ReedsShepp, StraightAhead)
{
  ReedsShepp rs(kRho);
  EXPECT_NEAR(rs.distance(Pose2{0, 0, 0}, Pose2{5.0, 0, 0}), 5.0, 1e-9);
  EXPECT_NEAR(rs.distance(Pose2{1, 2, 0.7}, Pose2{1 - 3 * std::cos(0.7), 2 - 3 * std::sin(0.7), 0.7}),
    3.0, 1e-9);  // straight reverse
}

TEST(ReedsShepp, QuarterCircle)
{
  ReedsShepp rs(kRho);
  // Left quarter circle: ends at (rho, rho) facing +90 deg.
  EXPECT_NEAR(rs.distance(Pose2{0, 0, 0}, Pose2{kRho, kRho, M_PI / 2}), kRho * M_PI / 2, 1e-9);
}

TEST(ReedsShepp, IdentityIsZero)
{
  ReedsShepp rs(kRho);
  EXPECT_NEAR(rs.distance(Pose2{3, 4, 1}, Pose2{3, 4, 1}), 0.0, 1e-9);
}

TEST(ReedsShepp, RejectsBadRadius)
{
  EXPECT_THROW(ReedsShepp(0.0), std::invalid_argument);
}

// Core correctness check: EVERY candidate word, integrated segment by segment,
// must land exactly on the goal; the shortest must be no longer than any candidate and
// no shorter than the straight-line distance; distance must be symmetric.
TEST(ReedsShepp, AllCandidatesReachGoalRandom)
{
  ReedsShepp rs(kRho);
  std::mt19937 rng(12345);
  std::map<int, int> type_count;
  int checked = 0;
  for (int q = 0; q < 10000; ++q) {
    const Pose2 a = randomPose(rng, 20.0), b = randomPose(rng, 20.0);
    const auto cands = rs.candidates(a, b);
    ASSERT_FALSE(cands.empty()) << "query " << q;
    for (const auto & c : cands) {
      const auto smp = rs.sample(a, c, 0.5);
      const Pose2 & end = smp.back().pose;
      ASSERT_NEAR(end.x, b.x, 1e-6) << "type " << c.type_index << " query " << q;
      ASSERT_NEAR(end.y, b.y, 1e-6) << "type " << c.type_index << " query " << q;
      ASSERT_NEAR(angDiff(end.yaw, b.yaw), 0.0, 1e-6) << "type " << c.type_index;
      ++checked;
    }
    const auto best = rs.shortest(a, b);
    ++type_count[best.type_index];
    const double d = kRho * best.normalizedLength();
    for (const auto & c : cands) {
      ASSERT_LE(d, kRho * c.normalizedLength() + 1e-9);
    }
    ASSERT_GE(d + 1e-9, std::hypot(b.x - a.x, b.y - a.y));
    ASSERT_NEAR(d, rs.distance(b, a), 1e-6) << "symmetry, query " << q;
  }
  std::printf("[ info ] %d candidate paths verified; shortest-path word types used: %zu of 18\n",
    checked, type_count.size());
  EXPECT_GE(type_count.size(), 10u);
}

// Samples are consistent with the vehicle model: consecutive samples are related by an
// exact arc of the stated curvature and direction (av_core::integrateArc).
TEST(ReedsShepp, SamplesMatchKinematicArcs)
{
  ReedsShepp rs(kRho);
  std::mt19937 rng(7);
  for (int q = 0; q < 500; ++q) {
    const Pose2 a = randomPose(rng, 15.0), b = randomPose(rng, 15.0);
    const auto smp = rs.sample(a, rs.shortest(a, b), 0.3);
    for (std::size_t i = 1; i < smp.size(); ++i) {
      const double ds = smp[i].s - smp[i - 1].s;
      ASSERT_LE(ds, 0.3 + 1e-9);
      ASSERT_GE(ds, 0.0);
      const double k = smp[i].curvature;
      ASSERT_TRUE(k == 0.0 || std::abs(std::abs(k) - 1.0 / kRho) < 1e-12);
      const int dir = smp[i].direction;
      const Pose2 p = av_core::integrateArc(smp[i - 1].pose, dir, dir * k, ds);
      ASSERT_NEAR(p.x, smp[i].pose.x, 1e-9);
      ASSERT_NEAR(p.y, smp[i].pose.y, 1e-9);
      ASSERT_NEAR(angDiff(p.yaw, smp[i].pose.yaw), 0.0, 1e-9);
    }
    EXPECT_NEAR(smp.back().s, rs.distance(a, b), 1e-9);
  }
}
