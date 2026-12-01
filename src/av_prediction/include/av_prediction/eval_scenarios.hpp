#pragma once

// Traffic-motion generators for prediction evaluation (Phase 5 M1), shared by prediction_eval and
// av_risk's risk_eval. Realistic, model-MISMATCHED motion: cruise with Ornstein-Uhlenbeck speed
// fluctuations, hard braking, lane-following on a curved road (clothoids + arc), lane change.

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "av_core/polynomial.hpp"
#include "av_core/reference_path.hpp"

namespace av_prediction
{
namespace eval
{
using Vec = Eigen::Vector2d;

inline constexpr double kDt = 0.1;
inline constexpr double kDuration = 25.0;
inline constexpr double kSigmaMeas = 0.15;
inline const std::vector<double> kHorizons{1, 2, 3, 4, 5, 6};

// Road: straight, clothoid in, arc, clothoid out, straight (heading change pi/2, left).
inline av_core::ReferencePath curvedRoad(double R)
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

inline av_core::ReferencePath straightRoad()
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
  double onset_time{std::numeric_limits<double>::infinity()};   // braking / lane-change start
};

// Speed with gentle Ornstein-Uhlenbeck acceleration fluctuations (sigma 0.3 m/s^2, tau 3 s).
inline std::vector<double> cruiseSpeeds(std::mt19937 & rng, double v0, int n)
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

inline Truth makeTruth(const std::string & sc, std::mt19937 & rng)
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
    t.onset_time = tb;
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
    t.onset_time = tl;
    const av_core::QuinticPolynomial d(0, 0, 0, 3.5, 0, 0, 4.0);
    for (int i = 0; i < n; ++i) {
      const double tt = i * kDt;
      const double lat = tt < tl ? 0.0 : (tt < tl + 4.0 ? d.p(tt - tl) : 3.5);
      t.pos.emplace_back(20.0 + v * tt, lat);
    }
  }
  return t;
}

inline std::vector<std::string> scenarios() {return {"cruise", "braking", "curve", "lane_change"};}

}  // namespace eval
}  // namespace av_prediction
