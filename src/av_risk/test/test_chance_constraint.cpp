#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "av_risk/chance_constraint.hpp"

using namespace av_risk;

TEST(ChanceConstraint, InverseNormalCdfReferenceValues)
{
  EXPECT_NEAR(inverseNormalCdf(0.975), 1.959963984540054, 1e-12);
  EXPECT_NEAR(inverseNormalCdf(0.95), 1.6448536269514722, 1e-12);
  EXPECT_NEAR(inverseNormalCdf(0.999), 3.090232306167814, 1e-12);
  EXPECT_NEAR(inverseNormalCdf(1e-6), -4.753424308822899, 1e-10);
  EXPECT_NEAR(inverseNormalCdf(0.3) + inverseNormalCdf(0.7), 0.0, 1e-14);
  EXPECT_THROW(inverseNormalCdf(0.0), std::domain_error);
}

namespace
{
Eigen::Matrix2d randomSpd(std::mt19937 & rng)
{
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const double th = 2 * M_PI * u(rng), s1 = 0.1 + 2.0 * u(rng), s2 = 0.05 + 0.5 * u(rng);
  Eigen::Matrix2d R;
  R << std::cos(th), -std::sin(th), std::sin(th), std::cos(th);
  return R * Eigen::Vector2d(s1 * s1, s2 * s2).asDiagonal() * R.transpose();
}
}  // namespace

// Monte Carlo: with the mean placed exactly at d_geom + margin along n, the half-plane violation
// rate equals eps, and the actual disc collision rate is at most eps (the constraint is conservative).
TEST(ChanceConstraint, MonteCarloViolationRateEqualsEps)
{
  std::mt19937 rng(11);
  std::normal_distribution<double> n01(0.0, 1.0);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const int samples = 200000;
  for (double eps : {0.1, 0.05, 0.01}) {
    for (int trial = 0; trial < 5; ++trial) {
      const Eigen::Matrix2d cov = randomSpd(rng);
      const double a = 2 * M_PI * u(rng);
      const Eigen::Vector2d n(std::cos(a), std::sin(a));
      const double d = 2.5;   // geometric clearance (sum of circle radii)
      const Eigen::Vector2d mu = n * (d + chanceMargin(eps, cov, n));
      const Eigen::Matrix2d L = cov.llt().matrixL();
      int half = 0, disc = 0;
      for (int i = 0; i < samples; ++i) {
        const Eigen::Vector2d r = mu + L * Eigen::Vector2d(n01(rng), n01(rng));
        half += n.dot(r) < d;
        disc += r.norm() < d;
      }
      const double rate = static_cast<double>(half) / samples;
      const double tol = 4.0 * std::sqrt(eps * (1 - eps) / samples);   // 4 binomial sigmas
      EXPECT_NEAR(rate, eps, tol) << "eps " << eps << " trial " << trial;
      EXPECT_LE(static_cast<double>(disc) / samples, eps + tol);
    }
  }
}

// Union bound: per-step risk eps/N keeps the probability of ANY violation over N correlated steps
// (a random walk of the relative position) at or below eps.
TEST(ChanceConstraint, UnionBoundOverHorizon)
{
  std::mt19937 rng(5);
  std::normal_distribution<double> n01(0.0, 1.0);
  const int N = 30, runs = 40000;
  const double eps = 0.05, eps_k = perStepRisk(eps, N), d = 2.0;
  const Eigen::Vector2d n(1.0, 0.0);
  int any = 0;
  for (int r = 0; r < runs; ++r) {
    Eigen::Vector2d w = Eigen::Vector2d::Zero();
    bool viol = false;
    for (int k = 1; k <= N; ++k) {
      w += 0.3 * Eigen::Vector2d(n01(rng), n01(rng));   // cov(k) = 0.09 k I
      const Eigen::Matrix2d cov = 0.09 * k * Eigen::Matrix2d::Identity();
      const Eigen::Vector2d mu = n * (d + chanceMargin(eps_k, cov, n));
      viol = viol || n.dot(mu + w) < d;
    }
    any += viol;
  }
  const double rate = static_cast<double>(any) / runs;
  std::printf("[ info ] any-violation rate over %d steps: %.4f (bound %.2f)\n", N, rate, eps);
  EXPECT_LE(rate, eps);
}

// Calibration recovers a known covariance under-estimate (true errors 2x / 3x larger in variance
// along / across) and restores the target coverage.
TEST(ChanceConstraint, CalibrationRecoversKnownScale)
{
  std::mt19937 rng(3);
  std::normal_distribution<double> n01(0.0, 1.0);
  const std::vector<double> h{1.0, 3.0};
  std::vector<std::vector<double>> zl(2), zt(2);
  for (int i = 0; i < 100000; ++i) {
    for (int k = 0; k < 2; ++k) {
      const double el = std::sqrt(2.0) * n01(rng), et = std::sqrt(3.0) * n01(rng);   // model sigma = 1
      zl[k].push_back(el * el);
      zt[k].push_back(et * et);
    }
  }
  const auto cal = CovarianceCalibration::fit(h, zl, zt, 0.98);
  EXPECT_NEAR(cal.scaleLon(1.0), 2.0, 0.08);
  EXPECT_NEAR(cal.scaleLat(3.0), 3.0, 0.12);
  EXPECT_NEAR(cal.scaleLon(2.0), 0.5 * (cal.scaleLon(1.0) + cal.scaleLon(3.0)), 1e-12);
  // apply() scales along/across the motion direction: heading 90 deg swaps x and y
  const Eigen::Matrix2d c = cal.apply(Eigen::Matrix2d::Identity(), 1.0, M_PI / 2);
  EXPECT_NEAR(c(1, 1), cal.scaleLon(1.0), 1e-12);
  EXPECT_NEAR(c(0, 0), cal.scaleLat(1.0), 1e-12);
}

TEST(ChanceConstraint, EgoCovarianceCombinesSources)
{
  EgoUncertainty eu;
  eu.sigma_loc = 0.1;
  eu.sigma_track_lon = 0.2;
  eu.sigma_track_lat = 0.3;
  const Eigen::Matrix2d c = eu.covariance(0.0);
  EXPECT_NEAR(c(0, 0), 0.01 + 0.04, 1e-12);
  EXPECT_NEAR(c(1, 1), 0.01 + 0.09, 1e-12);
  EXPECT_NEAR(c(0, 1), 0.0, 1e-12);
}

// RSS distance: hand-computed values and the property it encodes (the rear car can always stop).
TEST(ChanceConstraint, RssDistance)
{
  // v_r = 12, v_f = 12, rho = 0.5, a = 2.5, b_min = 4, b_max = 8:
  // 6 + 0.3125 + 13.25^2 / 8 - 144 / 16 = 19.2578125
  EXPECT_NEAR(rssDistance(12, 12, 0.5, 2.5, 4, 8), 19.2578125, 1e-9);
  EXPECT_NEAR(rssDistance(0, 0, 0.5, 2.5, 4, 8), 0.3125 + 1.25 * 1.25 / 8, 1e-12);
  EXPECT_DOUBLE_EQ(rssDistance(5, 30, 0.5, 2.5, 4, 8), 0.0);   // fast lead: no constraint
  // Property: starting exactly at the RSS distance, the worst case (lead brakes at b_max now; rear
  // accelerates for rho, then brakes at b_min) ends without contact.
  const double vr = 14.0, vf = 10.0, rho = 0.5, a = 2.5, bmin = 4.0, bmax = 8.0;
  double gap = rssDistance(vr, vf, rho, a, bmin, bmax), sr = 0.0, sf = gap, v1 = vr, v2 = vf;
  double min_gap = gap;
  for (double t = 0.0; t < 20.0; t += 1e-3) {
    const double ar = t < rho ? a : -bmin;
    v1 = std::max(0.0, v1 + ar * 1e-3);
    v2 = std::max(0.0, v2 - bmax * 1e-3);
    sr += v1 * 1e-3;
    sf += v2 * 1e-3;
    min_gap = std::min(min_gap, sf - sr);
  }
  EXPECT_GT(min_gap, -0.05);   // >= 0 up to integration error
  EXPECT_THROW(rssDistance(1, 1, 0.5, 2.5, 0.0, 8), std::invalid_argument);
}

#include "av_risk/maneuver_calibration.hpp"

// Lane-keeping cap: applied only without lateral evidence, only to the across-motion variance, and
// it keeps the along-motion variance and the correlation coefficient.
TEST(ManeuverCalibration, LateralCapOnlyWithoutLateralEvidence)
{
  const std::vector<double> h{1.0, 6.0};
  std::vector<std::vector<double>> zl[2] = {{{1.0}, {1.0}}, {{1.0}, {1.0}}};
  std::vector<std::vector<double>> zt[2] = {{{1.0}, {1.0}}, {{1.0}, {1.0}}};
  auto cal = ManeuverCalibration::fit(h, zl, zt, 0.5);   // factors ~ 1 / chi2_1(0.5)
  cal.setLateralCap(h, {0.1, 0.3});
  Eigen::Matrix2d cov;
  cov << 4.0, 0.6, 0.6, 1.0;   // motion along +x: along var 4, across var 1, rho 0.3
  const double s_l = cal.scaleLon(3.5, false), s_t = cal.scaleLat(3.5, false);
  ManeuverEvidence steady, lane_change;
  lane_change.lat = true;
  const Eigen::Matrix2d a = cal.apply(cov, 3.5, 0.0, steady);
  EXPECT_NEAR(a(1, 1), 0.2 * 0.2, 1e-12);                  // capped at the interpolated 0.2 m
  EXPECT_NEAR(a(0, 0), 4.0 * s_l, 1e-9);                   // along untouched by the cap
  EXPECT_NEAR(a(0, 1) / std::sqrt(a(0, 0) * a(1, 1)), 0.3, 1e-9);   // correlation kept
  const Eigen::Matrix2d b = cal.apply(cov, 3.5, 0.0, lane_change);
  EXPECT_NEAR(b(1, 1), 1.0 * s_t, 1e-9);                   // no cap with lateral evidence
}

// A calibration rebuilt from its exported tables (as the planner node does from the parameter file)
// behaves exactly like the fitted one.
TEST(ManeuverCalibration, FromScalesRoundTrip)
{
  const std::vector<double> h{1.0, 3.0, 6.0};
  std::vector<std::vector<double>> zl[2] = {{{1.0, 2.0}, {3.0}, {4.0}}, {{5.0}, {6.0}, {7.0}}};
  std::vector<std::vector<double>> zt[2] = {{{0.5}, {1.5}, {2.5}}, {{3.5}, {4.5}, {5.5}}};
  auto fitted = ManeuverCalibration::fit(h, zl, zt, 0.98);
  fitted.setLateralCap(h, {0.1, 0.2, 0.4});
  std::vector<double> sl, st, ml, mt;
  for (double t : h) {
    sl.push_back(fitted.scaleLon(t, false));
    st.push_back(fitted.scaleLat(t, false));
    ml.push_back(fitted.scaleLon(t, true));
    mt.push_back(fitted.scaleLat(t, true));
  }
  const auto rebuilt = ManeuverCalibration::fromScales(h, sl, st, ml, mt, {0.1, 0.2, 0.4});
  Eigen::Matrix2d cov;
  cov << 3.0, 0.4, 0.4, 2.0;
  for (double t : {0.5, 2.0, 4.5, 7.0}) {
    for (bool lon : {false, true}) {
      for (bool lat : {false, true}) {
        ManeuverEvidence ev;
        ev.lon = lon;
        ev.lat = lat;
        EXPECT_TRUE(fitted.apply(cov, t, 0.3, ev).isApprox(rebuilt.apply(cov, t, 0.3, ev), 1e-12));
      }
    }
  }
}
