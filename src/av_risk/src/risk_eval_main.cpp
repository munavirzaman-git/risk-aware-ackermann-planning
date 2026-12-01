// Phase 7 M1: does the chance-constraint margin deliver its promised violation rate on realistic,
// model-MISMATCHED traffic motion (Phase 5 generators), before and after calibration?
//
// Prediction pipeline = the planner's: noisy positions (0.15 m, 10 Hz) -> CV Kalman filter ->
// lane-following prediction with gated lateral velocity. Errors are split ALONG / ACROSS the
// predicted direction of motion. Calibration factors are FITTED on seeds 1..S/2 (pooled over all
// scenarios, tail quantile q) and EVALUATED on the held-out seeds S/2+1..S.
//
//   ros2 run av_risk risk_eval [--seeds S] [--q 0.98] [--csv file.csv]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "av_prediction/eval_scenarios.hpp"
#include "av_prediction/kalman_tracker.hpp"
#include "av_prediction/predictor.hpp"
#include "av_risk/chance_constraint.hpp"
#include "av_risk/calibration_data.hpp"
#include "av_risk/maneuver_calibration.hpp"

using namespace av_prediction;
using namespace av_prediction::eval;
using av_risk::CovarianceCalibration;

namespace
{
struct Acc
{
  long n{0}, cov95{0};
  // one-sided exceedances per side: [0] = positive side, [1] = negative side
  long lon5[2]{0, 0}, lat5[2]{0, 0}, lon1[2]{0, 0}, lat1[2]{0, 0};
  double margin_lon1{0}, margin_lat1{0};   // kappa(1 %) sigma at 3 s
  long n3{0};
  long man_lon{0}, man_lat{0};
};
}  // namespace

int main(int argc, char ** argv)
{
  int seeds = 50;
  double q = 0.98;
  std::string csv_path = "risk_eval.csv";
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--q") && i + 1 < argc) {
      q = std::atof(argv[++i]);
    } else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds S] [--q 0.98] [--csv file.csv]\n", argv[0]);
      return 2;
    }
  }
  const int fit_seeds = seeds / 2;
  // ---- fit (pooled over scenarios) ----
  std::vector<std::vector<double>> zl(kHorizons.size()), zt(kHorizons.size());
  std::vector<std::vector<double>> zlr[2] = {std::vector<std::vector<double>>(kHorizons.size()),
    std::vector<std::vector<double>>(kHorizons.size())};
  std::vector<std::vector<double>> ztr[2] = {std::vector<std::vector<double>>(kHorizons.size()),
    std::vector<std::vector<double>>(kHorizons.size())};
  for (const auto & sc : scenarios()) {
    for (int seed = 1; seed <= fit_seeds; ++seed) {
      for (const av_risk::Sample & smp : av_risk::collectSamples(sc, seed)) {
        const Eigen::Vector2d t(std::cos(smp.yaw), std::sin(smp.yaw)), nrm(-t.y(), t.x());
        const double sl = av_risk::directionalSigma(smp.cov, t), st = av_risk::directionalSigma(smp.cov, nrm);
        zl[smp.h].push_back(smp.e_lon * smp.e_lon / (sl * sl));
        zt[smp.h].push_back(smp.e_lat * smp.e_lat / (st * st));
        zlr[smp.ev.lon ? 1 : 0][smp.h].push_back(smp.e_lon * smp.e_lon / (sl * sl));
        ztr[smp.ev.lat ? 1 : 0][smp.h].push_back(smp.e_lat * smp.e_lat / (st * st));
      }
    }
    std::fprintf(stderr, "fitted on %s\n", sc.c_str());
  }
  const auto cal = CovarianceCalibration::fit(kHorizons, zl, zt, q);
  const auto mcal = av_risk::ManeuverCalibration::fit(kHorizons, zlr, ztr, q);
  const auto hcal = av_risk::fitManeuverCalibration(1, fit_seeds, q, true, true);   // onset excluded + lateral cap
  const auto ccal = av_risk::fitManeuverCalibration(1, fit_seeds, q, true, true, true);   // + CA when braking
  // ---- evaluate on held-out seeds ----
  const double k5 = av_risk::kappa(0.05), k1 = av_risk::kappa(0.01), chi2_95 = 5.991;
  std::map<std::string, Acc> acc;   // key: scenario|variant
  for (const auto & sc : scenarios()) {
    for (int seed = fit_seeds + 1; seed <= seeds; ++seed) {
      for (const av_risk::Sample & smp : av_risk::collectSamples(sc, seed)) {
        const double hval = kHorizons[smp.h];
        for (const std::string var : {"raw", "calibrated", "conditional", "hybrid"}) {
          // hybrid: Gaussian part of the hybrid design, judged on what it must cover (no onset);
          // onset windows are RSS's / the responsibility rule's job (reported separately)
          if (var == "hybrid" && smp.onset) {
            continue;
          }
          const Eigen::Matrix2d cov = var == "raw" ? smp.cov :
            (var == "calibrated" ? cal.apply(smp.cov, hval, smp.yaw) :
            (var == "conditional" ? mcal.apply(smp.cov, hval, smp.yaw, smp.ev) : hcal.apply(smp.cov, hval, smp.yaw, smp.ev)));
          const Eigen::Vector2d t(std::cos(smp.yaw), std::sin(smp.yaw)), nrm(-t.y(), t.x());
          const double sl = av_risk::directionalSigma(cov, t), st = av_risk::directionalSigma(cov, nrm);
          const Eigen::Vector2d e = smp.e_lon * t + smp.e_lat * nrm;
          for (const std::string & key : {sc + "|" + var, std::string("ALL|") + var}) {
            Acc & a = acc[key];
            ++a.n;
            a.man_lon += smp.ev.lon;
            a.man_lat += smp.ev.lat;
            a.cov95 += e.dot(cov.ldlt().solve(e)) <= chi2_95;
            // one-sided exceedance per side; which side is dangerous depends on the geometry (e.g. a
            // braking lead is dangerous when it is BEHIND its prediction), so the worst side is reported
            a.lon5[0] += smp.e_lon > k5 * sl;
            a.lon5[1] += -smp.e_lon > k5 * sl;
            a.lat5[0] += smp.e_lat > k5 * st;
            a.lat5[1] += -smp.e_lat > k5 * st;
            a.lon1[0] += smp.e_lon > k1 * sl;
            a.lon1[1] += -smp.e_lon > k1 * sl;
            a.lat1[0] += smp.e_lat > k1 * st;
            a.lat1[1] += -smp.e_lat > k1 * st;
            if (std::abs(hval - 3.0) < 1e-9) {
              a.margin_lon1 += k1 * sl;
              a.margin_lat1 += k1 * st;
              ++a.n3;
            }
          }
        }
      }
    }
    // hybrid_ca: CA prediction for vehicles with longitudinal evidence (separate pass: other predictions)
    for (int seed = fit_seeds + 1; seed <= seeds; ++seed) {
      for (const av_risk::Sample & smp : av_risk::collectSamples(sc, seed, true)) {
        if (smp.onset) {
          continue;
        }
        const double hval = kHorizons[smp.h];
        const Eigen::Matrix2d cov = ccal.apply(smp.cov, hval, smp.yaw, smp.ev);
        const Eigen::Vector2d t(std::cos(smp.yaw), std::sin(smp.yaw)), nrm(-t.y(), t.x());
        const double sl = av_risk::directionalSigma(cov, t), st = av_risk::directionalSigma(cov, nrm);
        const Eigen::Vector2d e = smp.e_lon * t + smp.e_lat * nrm;
        for (const std::string & key : {sc + "|hybrid_ca", std::string("ALL|hybrid_ca")}) {
          Acc & a = acc[key];
          ++a.n;
          a.man_lon += smp.ev.lon;
          a.man_lat += smp.ev.lat;
          a.cov95 += e.dot(cov.ldlt().solve(e)) <= chi2_95;
          a.lon5[0] += smp.e_lon > k5 * sl;
          a.lon5[1] += -smp.e_lon > k5 * sl;
          a.lat5[0] += smp.e_lat > k5 * st;
          a.lat5[1] += -smp.e_lat > k5 * st;
          a.lon1[0] += smp.e_lon > k1 * sl;
          a.lon1[1] += -smp.e_lon > k1 * sl;
          a.lat1[0] += smp.e_lat > k1 * st;
          a.lat1[1] += -smp.e_lat > k1 * st;
          if (std::abs(hval - 3.0) < 1e-9) {
            a.margin_lon1 += k1 * sl;
            a.margin_lat1 += k1 * st;
            ++a.n3;
          }
        }
      }
    }
    std::fprintf(stderr, "evaluated %s\n", sc.c_str());
  }
  std::printf("\nCalibration (fitted on seeds 1-%d, q = %.2f): scale of variance along / across motion\n",
    fit_seeds, q);
  for (double h : kHorizons) {
    std::printf("  %.0f s: pooled along x%.2f across x%.2f | steady along x%.2f across x%.2f | "
      "manoeuvre along x%.2f across x%.2f\n", h, cal.scaleLon(h), cal.scaleLat(h), mcal.scaleLon(h, false),
      mcal.scaleLat(h, false), mcal.scaleLon(h, true), mcal.scaleLat(h, true));
  }
  for (double h : kHorizons) {
    std::printf("  %.0f s: hybrid_ca manoeuvre along x%.2f across x%.2f\n", h, ccal.scaleLon(h, true), ccal.scaleLat(h, true));
  }
  for (double h : kHorizons) {
    std::printf("  %.0f s: hybrid (onset excluded) steady along x%.2f across x%.2f | manoeuvre along x%.2f across x%.2f\n",
      h, hcal.scaleLon(h, false), hcal.scaleLat(h, false), hcal.scaleLon(h, true), hcal.scaleLat(h, true));
  }
  std::printf("  hybrid lane-keeping lateral cap (no lateral evidence), sigma [m] at 1..6 s:");
  for (double h : kHorizons) {
    std::printf(" %.3f", hcal.lateralCap(h));
  }
  std::printf("\n");
  std::printf("\nHeld-out seeds %d-%d. Violation = one-sided exceedance of kappa(eps)*sigma, WORST side (ideal = eps).\n",
    fit_seeds + 1, seeds);
  std::printf("%-12s %-11s %7s %9s %9s %9s %9s %16s\n", "scenario", "covariance", "cov95", "lon@5%",
    "lat@5%", "lon@1%", "lat@1%", "margin@1%,3s lon/lat");
  std::ofstream csv(csv_path);
  csv << "scenario,variant,samples,cov95,viol_lon_5,viol_lat_5,viol_lon_1,viol_lat_1,margin1_lon_3s,margin1_lat_3s\n";
  auto names = scenarios();
  names.push_back("ALL");
  for (const auto & sc : names) {
    for (const std::string var : {"raw", "calibrated", "conditional", "hybrid", "hybrid_ca"}) {
      const Acc & a = acc[sc + "|" + var];
      const double n1 = static_cast<double>(a.n);
      auto worst = [n1](const long v[2]) {return std::max(v[0], v[1]) / n1;};
      std::printf("%-12s %-11s %6.1f%% %8.2f%% %8.2f%% %8.2f%% %8.2f%% %8.2f / %.2f m\n", sc.c_str(), var.c_str(),
        100.0 * a.cov95 / n1, 100.0 * worst(a.lon5), 100.0 * worst(a.lat5), 100.0 * worst(a.lon1),
        100.0 * worst(a.lat1), a.margin_lon1 / a.n3, a.margin_lat1 / a.n3);
      csv << sc << ',' << var << ',' << a.n << ',' << a.cov95 / n1 << ',' << worst(a.lon5) << ','
          << worst(a.lat5) << ',' << worst(a.lon1) << ',' << worst(a.lat1) << ',' << a.margin_lon1 / a.n3
          << ',' << a.margin_lat1 / a.n3 << '\n';
    }
  }
  std::printf("\nManoeuvre detected (share of predictions):");
  for (const auto & sc : scenarios()) {
    const Acc & a = acc[sc + "|raw"];
    std::printf("  %s along %.0f%% across %.0f%%;", sc.c_str(), 100.0 * a.man_lon / a.n, 100.0 * a.man_lat / a.n);
  }
  std::printf("\nCSV written to %s\n", csv_path.c_str());
  return 0;
}
