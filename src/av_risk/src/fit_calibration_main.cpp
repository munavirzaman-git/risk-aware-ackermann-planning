// Fits the hybrid (Phase 7) calibration once and writes it as a ROS 2 parameter file for the planner
// node: onset-excluded, manoeuvre-conditioned scale factors (along/across motion, per horizon), the
// lane-keeping lateral cap, and CA prediction for vehicles with braking evidence.
//
//   ros2 run av_risk fit_calibration [--seeds-from 1] [--seeds-to 25] [--q 0.98] --out file.yaml

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "av_prediction/eval_scenarios.hpp"
#include "av_risk/calibration_data.hpp"

int main(int argc, char ** argv)
{
  int from = 1, to = 25;
  double q = 0.98;
  std::string out;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--seeds-from" && i + 1 < argc) {
      from = std::atoi(argv[++i]);
    } else if (a == "--seeds-to" && i + 1 < argc) {
      to = std::atoi(argv[++i]);
    } else if (a == "--q" && i + 1 < argc) {
      q = std::atof(argv[++i]);
    } else if (a == "--out" && i + 1 < argc) {
      out = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds-from A] [--seeds-to B] [--q Q] --out file.yaml\n", argv[0]);
      return 2;
    }
  }
  if (out.empty()) {
    std::fprintf(stderr, "--out is required\n");
    return 2;
  }
  const auto cal = av_risk::fitManeuverCalibration(from, to, q, true, true, true);
  const auto & h = av_prediction::eval::kHorizons;
  auto list = [&](auto f) {
      std::string s = "[";
      for (std::size_t i = 0; i < h.size(); ++i) {
        char b[32];
        std::snprintf(b, sizeof(b), "%.6g", static_cast<double>(f(h[i])));
        std::string v = b;
        if (v.find_first_of(".eE") == std::string::npos) {   // ROS would read "1" as an integer
          v += ".0";
        }
        s += (i ? ", " : "") + v;
      }
      return s + "]";
    };
  std::ofstream f(out);
  f << "# Hybrid risk-aware calibration (Phase 7), fitted by av_risk fit_calibration on the Phase 5\n"
    << "# prediction generators, seeds " << from << "-" << to << ", q = " << q
    << ", onset excluded, lane-keeping cap, CA when braking.\n"
    << "/**:\n  ros__parameters:\n    risk:\n      calibration:\n"
    << "        horizons: " << list([](double t) {return t;}) << "\n"
    << "        steady_lon: " << list([&](double t) {return cal.scaleLon(t, false);}) << "\n"
    << "        steady_lat: " << list([&](double t) {return cal.scaleLat(t, false);}) << "\n"
    << "        maneuver_lon: " << list([&](double t) {return cal.scaleLon(t, true);}) << "\n"
    << "        maneuver_lat: " << list([&](double t) {return cal.scaleLat(t, true);}) << "\n"
    << "        lat_cap: " << list([&](double t) {return cal.lateralCap(t);}) << "\n";
  std::printf("wrote %s\n", out.c_str());
  return 0;
}
