// Prediction evaluation: realistic (model-MISMATCHED) traffic motion, noisy position measurements
// (sigma 0.15 m, 10 Hz), three predictors. For every prediction made after a 3 s warm-up, the
// predicted position at horizons 1..6 s is compared with the truth:
//   RMSE      accuracy
//   mean NEES calibration (2 for a calibrated 2-D position covariance; >2 = overconfident)
//   coverage  fraction of truths inside the 95 % ellipse (95 % if calibrated)
//
// Models: cv / ca = straight-line with the tracker's model; lane_cv = lane-following, constant lateral
// offset; lane_cv_lat = lane-following with decaying lateral velocity (tau 2 s).
//
//   ros2 run av_prediction prediction_eval [--seeds N] [--csv file.csv]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "av_core/polynomial.hpp"
#include "av_core/reference_path.hpp"
#include "av_prediction/kalman_tracker.hpp"
#include "av_prediction/predictor.hpp"

using namespace av_prediction;
using Vec = Eigen::Vector2d;

namespace
{
constexpr double kDt = 0.1;
constexpr double kDuration = 25.0;
constexpr double kSigmaMeas = 0.15;
const std::vector<double> kHorizons{1, 2, 3, 4, 5, 6};

// Road: straight, clothoid in, arc, clothoid out, straight (heading change pi/2, left).
av_core::ReferencePath curvedRoad(double R)
{
  const double l0 = 120.0, sp = 25.0, arc = R * M_PI / 2 - sp, l1 = 300.0;
  const double total = l0 + sp + arc + sp + l1;
  auto kap = [&](double s) {
      if (s < l0) {return 0.0;}
      s -= l0;
      if (s < sp) {return s / (sp * R);}
      s -= sp;
      if (s < arc) {return 1.0 / R;}
      s -= arc;
      if (s < sp) {return (1.0 - s / sp) / R;}
      return 0.0;
    };
  std::vector<Vec> wp{Vec(0, 0)};
  double x = 0, y = 0, th = 0, next = 1.0;
  const double h = 0.05;
  for (double s = 0; s < total - 1e-9; s += h) {
    const double km = kap(s + 0.5 * h), thm = th + 0.5 * h * km;
    x += h * std::cos(thm);
    y += h * std::sin(thm);
    th += h * km;
    if (s + h >= next - 1e-9) {
      wp.emplace_back(x, y);
      next += 1.0;
    }
  }
  return av_core::ReferencePath(wp);
}

av_core::ReferencePath straightRoad()
{
  std::vector<Vec> wp;
  for (double x = 0; x <= 600.0; x += 5.0) {
    wp.emplace_back(x, 0.0);
  }
  return av_core::ReferencePath(wp);
}

struct Truth
{
  std::vector<Vec> pos;
  av_core::ReferencePath road;
};

// Speed with gentle Ornstein-Uhlenbeck acceleration fluctuations (sigma 0.3 m/s^2, tau 3 s).
std::vector<double> cruiseSpeeds(std::mt19937 & rng, double v0, int n)
{
  std::normal_distribution<double> n01(0.0, 1.0);
  std::vector<double> v(n);
  double a = 0.0, vel = v0;
  const double tau = 3.0, sig = 0.3, phi = std::exp(-kDt / tau);
  for (int i = 0; i < n; ++i) {
    a = phi * a + sig * std::sqrt(1 - phi * phi) * n01(rng);
    vel = std::max(0.0, vel + a * kDt);
    v[i] = vel;
  }
  return v;
}

Truth makeTruth(const std::string & sc, std::mt19937 & rng)
{
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const int n = static_cast<int>(kDuration / kDt) + 1;
  if (sc == "curve") {
    Truth t{{}, curvedRoad(40.0 + 20.0 * u(rng))};
    auto v = cruiseSpeeds(rng, 10.0 + 4.0 * u(rng), n);
    double s = 20.0 + 40.0 * u(rng);
    for (int i = 0; i < n; ++i) {
      s += v[i] * kDt;
      const auto r = t.road.at(s);
      t.pos.emplace_back(r.x, r.y);
    }
    return t;
  }
  Truth t{{}, straightRoad()};
  if (sc == "cruise") {
    auto v = cruiseSpeeds(rng, 10.0 + 5.0 * u(rng), n);
    double s = 20.0;
    for (int i = 0; i < n; ++i) {
      s += v[i] * kDt;
      t.pos.emplace_back(s, 0.0);
    }
  } else if (sc == "braking") {
    const double tb = 8.0 + 4.0 * u(rng), b = 3.0 + 3.0 * u(rng);
    double v = 12.0 + 3.0 * u(rng), s = 20.0;
    for (int i = 0; i < n; ++i) {
      if (i * kDt >= tb) {
        v = std::max(0.0, v - b * kDt);
      }
      s += v * kDt;
      t.pos.emplace_back(s, 0.0);
    }
  } else {   // lane_change: 3.5 m quintic over 4 s at constant speed
    const double tl = 8.0 + 4.0 * u(rng), v = 11.0 + 3.0 * u(rng);
    const av_core::QuinticPolynomial d(0, 0, 0, 3.5, 0, 0, 4.0);
    for (int i = 0; i < n; ++i) {
      const double tt = i * kDt;
      const double lat = tt < tl ? 0.0 : (tt < tl + 4.0 ? d.p(tt - tl) : 3.5);
      t.pos.emplace_back(20.0 + v * tt, lat);
    }
  }
  return t;
}

struct Acc
{
  double se{0}, nees{0};
  int n{0}, inside{0};
};
}  // namespace

int main(int argc, char ** argv)
{
  int seeds = 50;
  std::string csv_path = "prediction_eval.csv";
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--csv file.csv]\n", argv[0]);
      return 2;
    }
  }
  const std::vector<std::string> scenarios{"cruise", "braking", "curve", "lane_change"};
  const std::vector<std::string> models{"cv", "ca", "lane_cv", "lane_cv_lat"};
  const double chi2_95 = 5.991;   // 2 dof
  std::map<std::tuple<std::string, std::string, int>, Acc> acc;

  for (const auto & sc : scenarios) {
    for (int seed = 1; seed <= seeds; ++seed) {
      std::mt19937 rng(1000 * seed + static_cast<unsigned>(sc.size()));
      const Truth truth = makeTruth(sc, rng);
      std::normal_distribution<double> noise(0.0, kSigmaMeas);
      KalmanTracker cv(MotionModel::CV, 1.0, kSigmaMeas), ca(MotionModel::CA, 2.0, kSigmaMeas);
      const int n = static_cast<int>(truth.pos.size());
      const int h_max = static_cast<int>(std::round(kHorizons.back() / kDt));
      for (int k = 0; k < n; ++k) {
        const Vec z = truth.pos[k] + Vec(noise(rng), noise(rng));
        for (auto * trk : {&cv, &ca}) {
          if (k) {
            trk->predict(kDt);
          }
          trk->update(z.x(), z.y());
        }
        if (k * kDt < 3.0 || k + h_max >= n) {
          continue;
        }
        for (const auto & m : models) {
          const auto pred = m == "cv" ? predictLinear(cv, kHorizons.back(), kDt) :
            m == "ca" ? predictLinear(ca, kHorizons.back(), kDt) :
            m == "lane_cv" ? predictLaneFollowing(cv, truth.road, kHorizons.back(), kDt) :
            predictLaneFollowing(cv, truth.road, kHorizons.back(), kDt, 0.05, 2.0);
          for (std::size_t hi = 0; hi < kHorizons.size(); ++hi) {
            const int idx = static_cast<int>(std::round(kHorizons[hi] / kDt));
            const Vec e = truth.pos[k + idx] - pred[idx].pos;
            const double ne = positionNees(e, pred[idx].cov);
            auto & a = acc[{sc, m, static_cast<int>(hi)}];
            a.se += e.squaredNorm();
            a.nees += ne;
            a.inside += ne <= chi2_95;
            ++a.n;
          }
        }
      }
    }
    std::fprintf(stderr, "finished %s\n", sc.c_str());
  }

  std::ofstream csv(csv_path);
  csv << "scenario,model,horizon_s,rmse_m,mean_nees,coverage95,samples\n";
  std::printf("\n%-12s %-8s %21s   %21s   %9s\n", "scenario", "model", "RMSE [m] @ 1/3/6 s",
    "mean NEES @ 1/3/6 s", "cov95@3s");
  for (const auto & sc : scenarios) {
    for (const auto & m : models) {
      double rm[6], ne[6], cov[6];
      for (int hi = 0; hi < 6; ++hi) {
        const auto & a = acc[{sc, m, hi}];
        rm[hi] = std::sqrt(a.se / a.n);
        ne[hi] = a.nees / a.n;
        cov[hi] = 100.0 * a.inside / a.n;
        csv << sc << ',' << m << ',' << kHorizons[hi] << ',' << rm[hi] << ',' << ne[hi] << ','
            << cov[hi] / 100.0 << ',' << a.n << '\n';
      }
      std::printf("%-12s %-8s %6.2f %6.2f %7.2f   %6.2f %6.2f %7.1f   %8.1f%%\n", sc.c_str(),
        m.c_str(), rm[0], rm[2], rm[5], ne[0], ne[2], ne[5], cov[2]);
    }
  }
  std::printf("\nNEES: 2 = calibrated; > 2 overconfident (covariance too small); < 2 conservative.\n"
    "cov95: share of true positions inside the predicted 95 %% ellipse (95 %% if calibrated).\n"
    "CSV written to %s\n", csv_path.c_str());
  return 0;
}
