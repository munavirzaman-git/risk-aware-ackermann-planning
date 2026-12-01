#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "av_trajectory_optimization/trajectory_refiner.hpp"

using namespace av_trajectory_optimization;

namespace
{
// Straight braking candidate with a harsh (step) deceleration profile.
RefineInput harshBraking(const RefinerConfig & cfg)
{
  RefineInput in;
  double x = 0.0, v = 12.0;
  for (int k = 0; k <= cfg.N; ++k) {
    const double a = (k >= 10 && v > 0.0) ? -5.0 : 0.0;
    in.x.push_back(x);
    in.y.push_back(0.0);
    in.yaw.push_back(0.0);
    in.v.push_back(v);
    in.a.push_back(a);
    in.kappa.push_back(0.0);
    v = std::max(0.0, v + a * cfg.dt);
    x += v * cfg.dt;
  }
  return in;
}
}  // namespace

// A feasible candidate is refined successfully, the initial state is kept, limits and the trust
// region hold, and a harsh braking profile becomes smoother (lower peak jerk).
TEST(TrajectoryRefiner, SmoothsHarshBrakingWithinLimits)
{
  const RefinerConfig cfg;
  const TrajectoryRefiner ref(cfg);
  const auto in = harshBraking(cfg);
  const auto r = ref.refine(in);
  ASSERT_TRUE(r.solved) << r.status;
  EXPECT_NEAR(r.x[0], in.x[0], 1e-9);
  EXPECT_NEAR(r.v[0], in.v[0], 1e-9);
  double jerk_cand = 0.0, jerk_ref = 0.0;
  for (int k = 1; k < cfg.N; ++k) {
    jerk_cand = std::max(jerk_cand, std::abs(in.a[k] - in.a[k - 1]) / cfg.dt);
    jerk_ref = std::max(jerk_ref, std::abs(r.a[k] - r.a[k - 1]) / cfg.dt);
  }
  std::printf("[ info ] peak jerk candidate %.1f -> refined %.2f m/s^3, %d iterations, %.1f ms\n",
    jerk_cand, jerk_ref, r.iterations, r.solve_ms);
  EXPECT_LT(jerk_ref, 0.5 * jerk_cand);
  for (int k = 0; k <= cfg.N; ++k) {
    EXPECT_LE(std::abs(r.x[k] - in.x[k]), cfg.tr_lon + 1e-6);
    EXPECT_LE(std::abs(r.y[k] - in.y[k]), cfg.tr_lat + 1e-6);
    EXPECT_GE(r.v[k], -1e-6);
  }
  for (int k = 0; k < cfg.N; ++k) {
    EXPECT_LE(r.a[k], cfg.a_max + 1e-6);
    EXPECT_GE(r.a[k], -cfg.b_max - 1e-6);
  }
}

TEST(TrajectoryRefiner, RejectsShortCandidate)
{
  const TrajectoryRefiner ref;
  RefineInput in;
  in.x = in.y = in.yaw = in.v = in.a = in.kappa = std::vector<double>(10, 0.0);
  EXPECT_THROW(ref.refine(in), std::invalid_argument);
}
