#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "av_prediction/kalman_tracker.hpp"
#include "av_core/polynomial.hpp"
#include "av_prediction/predictor.hpp"

using namespace av_prediction;

namespace
{
// Simulates the continuous model the filter assumes (white acceleration / white jerk, discretised
// exactly with the filter's own Q), so a correct filter must be consistent: mean NEES = dim.
double meanNees(MotionModel model, double sigma_p, double sigma_m, int runs, int steps, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> n01(0.0, 1.0);
  const double dt = 0.1;
  double sum = 0.0;
  int count = 0;
  for (int r = 0; r < runs; ++r) {
    KalmanTracker trk(model, sigma_p, sigma_m);
    const int n = trk.dim();
    Eigen::VectorXd x = Eigen::VectorXd::Zero(n);
    x(2) = 10.0;
    const Eigen::MatrixXd F = trk.F(dt);
    const Eigen::MatrixXd L = trk.Q(dt).llt().matrixL();
    for (int k = 0; k < steps; ++k) {
      Eigen::VectorXd w(n);
      for (int i = 0; i < n; ++i) {
        w(i) = n01(rng);
      }
      x = F * x + L * w;
      const double zx = x(0) + sigma_m * n01(rng), zy = x(1) + sigma_m * n01(rng);
      if (!trk.initialised()) {
        trk.initialise(zx, zy);
        continue;
      }
      trk.predict(dt);
      trk.update(zx, zy);
      if (k > 50) {   // after convergence from the uninformative start
        const Eigen::VectorXd e = x - trk.state();
        sum += e.dot(trk.covariance().ldlt().solve(e));
        ++count;
      }
    }
  }
  return sum / count;
}
}  // namespace

// A consistent filter has mean NEES equal to its state dimension (chi-square). With ~29,000 samples
// (correlated in time) a +-10 % band is a meaningful but not flaky test.
TEST(KalmanTracker, CvFilterIsConsistent)
{
  const double nees = meanNees(MotionModel::CV, 1.0, 0.15, 200, 200, 1);
  std::printf("[ info ] CV mean NEES %.3f (expected 4)\n", nees);
  EXPECT_NEAR(nees, 4.0, 0.4);
}

TEST(KalmanTracker, CaFilterIsConsistent)
{
  const double nees = meanNees(MotionModel::CA, 2.0, 0.15, 200, 200, 2);
  std::printf("[ info ] CA mean NEES %.3f (expected 6)\n", nees);
  EXPECT_NEAR(nees, 6.0, 0.6);
}

TEST(KalmanTracker, RejectsBadNoise)
{
  EXPECT_THROW(KalmanTracker(MotionModel::CV, 0.0, 0.1), std::invalid_argument);
}

// Converges on a noise-free constant-velocity target.
TEST(KalmanTracker, EstimatesVelocity)
{
  KalmanTracker trk(MotionModel::CV, 0.5, 0.1);
  for (int k = 0; k < 100; ++k) {
    const double t = 0.1 * k;
    if (k) {
      trk.predict(0.1);
    }
    trk.update(5.0 + 12.0 * t, 2.0 - 3.0 * t);
  }
  EXPECT_NEAR(trk.state()(2), 12.0, 1e-3);
  EXPECT_NEAR(trk.state()(3), -3.0, 1e-3);
}

// Prediction covariance must not shrink with the horizon, and its mean must follow the model.
TEST(Predictor, LinearCovarianceGrowsAndMeanFollowsModel)
{
  KalmanTracker trk(MotionModel::CV, 1.0, 0.15);
  trk.initialise(0.0, 0.0);
  for (int k = 1; k < 50; ++k) {
    trk.predict(0.1);
    trk.update(10.0 * 0.1 * k, 0.0);
  }
  const auto p = predictLinear(trk, 6.0, 0.1);
  ASSERT_EQ(p.size(), 61u);
  for (std::size_t i = 1; i < p.size(); ++i) {
    EXPECT_GE(p[i].cov.trace(), p[i - 1].cov.trace() - 1e-12);
  }
  EXPECT_NEAR(p.back().pos.x(), trk.state()(0) + 6.0 * trk.state()(2), 1e-9);
}

// CA prediction of a braking car stops it instead of reversing.
TEST(Predictor, CaBrakingStopsDoesNotReverse)
{
  KalmanTracker trk(MotionModel::CA, 1.0, 0.05);
  double v = 12.0, x = 0.0;
  trk.initialise(x, 0.0);
  for (int k = 1; k < 30; ++k) {
    v -= 0.1 * 4.0;   // braking at 4 m/s^2
    x += 0.1 * v;
    trk.predict(0.1);
    trk.update(x, 0.0);
  }
  const auto p = predictLinear(trk, 6.0, 0.1);
  double max_x = -1e9;
  for (const auto & s : p) {
    max_x = std::max(max_x, s.pos.x());
  }
  EXPECT_NEAR(p.back().pos.x(), max_x, 1e-9);   // never moves backwards
  EXPECT_NEAR(p.back().vel.norm(), 0.0, 1e-12);
}

// On a curved road the lane-following prediction stays on the lane; straight-line CV leaves it.
TEST(Predictor, LaneFollowingBeatsStraightLineOnCurve)
{
  const double R = 50.0, v = 12.0;
  std::vector<Eigen::Vector2d> wp;
  for (int i = 0; i <= 200; ++i) {
    const double a = 0.01 * i;
    wp.emplace_back(R * std::sin(a), R * (1.0 - std::cos(a)));
  }
  av_core::ReferencePath ref(wp);
  KalmanTracker trk(MotionModel::CV, 1.0, 0.05);
  double s = 5.0;
  const double dt = 0.1;
  for (int k = 0; k < 30; ++k) {
    s += v * dt;
    const auto r = ref.at(s);
    if (k == 0) {
      trk.initialise(r.x, r.y);
    } else {
      trk.predict(dt);
      trk.update(r.x, r.y);
    }
  }
  const auto lin = predictLinear(trk, 3.0, dt);
  const auto lane = predictLaneFollowing(trk, ref, 3.0, dt);
  const auto truth = ref.at(s + 3.0 * v);
  const Eigen::Vector2d tp(truth.x, truth.y);
  const double e_lin = (lin.back().pos - tp).norm(), e_lane = (lane.back().pos - tp).norm();
  std::printf("[ info ] 3 s ahead on R=50 m: straight-line CV error %.2f m, lane-following %.2f m\n",
    e_lin, e_lane);
  EXPECT_GT(e_lin, 5.0);
  EXPECT_LT(e_lane, 0.5);
}

// During a lane change, lateral velocity keeps the lane-following prediction calibrated.
TEST(Predictor, LateralVelocityCapturesLaneChange)
{
  std::vector<Eigen::Vector2d> wp;
  for (double x = 0; x <= 400.0; x += 5.0) {
    wp.emplace_back(x, 0.0);
  }
  av_core::ReferencePath ref(wp);
  KalmanTracker trk(MotionModel::CV, 1.0, 0.05);
  const av_core::QuinticPolynomial lat(0, 0, 0, 3.5, 0, 0, 4.0);
  const double v = 12.0, dt = 0.1;
  for (int k = 0; k <= 20; ++k) {   // 2 s into a 4 s lane change
    const double t = k * dt;
    if (k == 0) {
      trk.initialise(20.0, 0.0);
      continue;
    }
    trk.predict(dt);
    trk.update(20.0 + v * t, lat.p(t));
  }
  const Eigen::Vector2d truth(20.0 + v * 3.0, lat.p(3.0));   // 1 s ahead
  const auto keep = predictLaneFollowing(trk, ref, 1.0, dt);
  const auto withlat = predictLaneFollowing(trk, ref, 1.0, dt, 0.05, 2.0);
  EXPECT_LT((withlat.back().pos - truth).norm(), (keep.back().pos - truth).norm());
}

// Lane-following CA prediction of a braking car: stops after v^2 / (2 b) and never reverses, stays on
// its lane offset (no lateral drift from the slowing velocity's noisy direction).
TEST(Predictor, LaneFollowingCaStopsInLane)
{
  std::vector<Eigen::Vector2d> wp;
  for (double x = 0; x <= 400.0; x += 5.0) {
    wp.emplace_back(x, 0.0);
  }
  av_core::ReferencePath ref(wp);
  KalmanTracker cv(MotionModel::CV, 1.0, 0.05), ca(MotionModel::CA, 2.0, 0.05);
  double x = 20.0, v = 12.0;
  const double b = 4.0, dt = 0.1, lane = 3.5;
  for (int k = 0; k <= 15; ++k) {   // 1.5 s of steady braking, observed
    if (k) {
      v -= b * dt;
      x += v * dt;
      cv.predict(dt);
      ca.predict(dt);
    }
    cv.update(x, lane);
    ca.update(x, lane);
  }
  const auto p = predictLaneFollowingCA(cv, ca, ref, 6.0, dt, 0.05, 2.0, 2.0);
  const double stop_x = x + v * v / (2 * b);
  EXPECT_NEAR(p.back().pos.x(), stop_x, 1.0);
  double prev = -1e9;
  for (const auto & st : p) {
    EXPECT_GE(st.pos.x(), prev - 1e-9);   // never reverses
    prev = st.pos.x();
    EXPECT_NEAR(st.pos.y(), lane, 0.2);   // stays in its lane
  }
  EXPECT_NEAR(p.back().vel.norm(), 0.0, 1e-9);
}
