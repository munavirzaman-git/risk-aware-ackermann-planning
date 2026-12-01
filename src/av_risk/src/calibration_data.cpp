#include "av_risk/calibration_data.hpp"

#include <algorithm>
#include <cmath>
#include <random>

#include "av_prediction/eval_scenarios.hpp"
#include "av_prediction/kalman_tracker.hpp"
#include "av_prediction/predictor.hpp"

namespace av_risk
{

using namespace av_prediction;
using namespace av_prediction::eval;

std::vector<Sample> collectSamples(const std::string & sc, int seed, bool ca_when_braking)
{
  std::vector<Sample> out;
  std::mt19937 rng(1000 * seed + static_cast<unsigned>(sc.size()));
  const Truth truth = makeTruth(sc, rng);
  std::normal_distribution<double> noise(0.0, kSigmaMeas);
  KalmanTracker cv(MotionModel::CV, 1.0, kSigmaMeas), ca(MotionModel::CA, 2.0, kSigmaMeas);
  const int n = static_cast<int>(truth.pos.size());
  const int h_max = static_cast<int>(std::round(kHorizons.back() / kDt));
  for (int k = 0; k < n; ++k) {
    const Vec z = truth.pos[k] + Vec(noise(rng), noise(rng));
    if (k) {
      cv.predict(kDt);
      ca.predict(kDt);
    }
    cv.update(z.x(), z.y());
    ca.update(z.x(), z.y());
    if (k * kDt < 3.0 || k + h_max >= n) {
      continue;
    }
    auto pred = predictLaneFollowing(cv, truth.road, kHorizons.back(), kDt, 0.05, 2.0, 2.0);
    const auto ev = detectManeuver(cv, ca, pred[0].yaw);
    if (ca_when_braking && ev.lon) {
      pred = predictLaneFollowingCA(cv, ca, truth.road, kHorizons.back(), kDt, 0.05, 2.0, 2.0);
    }
    for (std::size_t hi = 0; hi < kHorizons.size(); ++hi) {
      const int idx = static_cast<int>(std::round(kHorizons[hi] / kDt));
      const Vec e = truth.pos[k + idx] - pred[idx].pos;
      const double c = std::cos(pred[idx].yaw), s = std::sin(pred[idx].yaw);
      out.push_back(Sample{static_cast<int>(hi), c * e.x() + s * e.y(), -s * e.x() + c * e.y(),
          pred[idx].cov, pred[idx].yaw, ev,
          truth.onset_time > k * kDt && truth.onset_time <= (k + idx) * kDt});
    }
  }
  return out;
}

ManeuverCalibration fitManeuverCalibration(
  int seed_from, int seed_to, double q, bool exclude_onset, bool lateral_cap, bool ca_when_braking)
{
  std::vector<std::vector<double>> zl[2] = {std::vector<std::vector<double>>(kHorizons.size()),
    std::vector<std::vector<double>>(kHorizons.size())};
  std::vector<std::vector<double>> zt[2] = {std::vector<std::vector<double>>(kHorizons.size()),
    std::vector<std::vector<double>>(kHorizons.size())};
  for (const auto & sc : scenarios()) {
    for (int seed = seed_from; seed <= seed_to; ++seed) {
      for (const auto & s : collectSamples(sc, seed, ca_when_braking)) {
        if (exclude_onset && s.onset) {
          continue;
        }
        const Eigen::Vector2d t(std::cos(s.yaw), std::sin(s.yaw)), n(-t.y(), t.x());
        const double sl = directionalSigma(s.cov, t), st = directionalSigma(s.cov, n);
        zl[s.ev.lon ? 1 : 0][s.h].push_back(s.e_lon * s.e_lon / (sl * sl));
        zt[s.ev.lat ? 1 : 0][s.h].push_back(s.e_lat * s.e_lat / (st * st));
      }
    }
  }
  ManeuverCalibration m = ManeuverCalibration::fit(kHorizons, zl, zt, q);
  if (lateral_cap) {
    // The cap must hold in EVERY lane-keeping context and at every horizon: per context and horizon
    // the quantile_q of |e_across| / Phi^-1((1+q)/2), then the largest over contexts.
    std::vector<double> cap(kHorizons.size(), 0.0);
    for (const std::string sc : {"cruise", "curve"}) {
      std::vector<std::vector<double>> e(kHorizons.size());
      for (int seed = seed_from; seed <= seed_to; ++seed) {
        for (const auto & s : collectSamples(sc, seed, ca_when_braking)) {
          if (!s.ev.lat) {
            e[s.h].push_back(std::abs(s.e_lat));
          }
        }
      }
      for (std::size_t h = 0; h < kHorizons.size(); ++h) {
        std::sort(e[h].begin(), e[h].end());
        const double qe = e[h][std::min(e[h].size() - 1, static_cast<std::size_t>(q * (e[h].size() - 1)))];
        cap[h] = std::max(cap[h], qe / inverseNormalCdf(0.5 * (1.0 + q)));
      }
    }
    m.setLateralCap(kHorizons, cap);
  }
  return m;
}

}  // namespace av_risk
