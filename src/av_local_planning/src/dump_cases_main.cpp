// Dumps planning cycles (chosen candidate + context) from static and traffic closed loops as JSON
// lines, for offline trajectory-optimisation prototyping (Phase 6 M1).
//
//   ros2 run av_local_planning dump_cases [--seeds N] [--every K] [--out file.jsonl]
//
// Line types:  {"type":"road", "run":..., lanes, lane_width, x[], y[]}   (once per run, 1 m spacing)
//              {"type":"case", "run":..., t, degraded, start, candidate{...}, static[], dynamic[]}

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "av_local_planning/closed_loop.hpp"
#include "av_local_planning/road_scenarios.hpp"
#include "av_local_planning/traffic.hpp"

using namespace av_local_planning;

namespace
{
std::string arr(const std::vector<double> & v)
{
  std::ostringstream os;
  os.precision(9);
  os << '[';
  for (std::size_t i = 0; i < v.size(); ++i) {
    os << (i ? "," : "") << v[i];
  }
  os << ']';
  return os.str();
}

void writeRoad(std::ofstream & f, const std::string & run, const Road & road)
{
  std::vector<double> x, y;
  for (double s = 0.0; s <= road.ref.length() + 1e-9; s += 1.0) {
    const auto r = road.ref.at(s);
    x.push_back(r.x);
    y.push_back(r.y);
  }
  f << "{\"type\":\"road\",\"run\":\"" << run << "\",\"lanes\":" << road.lanes << ",\"lane_width\":"
    << road.lane_width << ",\"x\":" << arr(x) << ",\"y\":" << arr(y) << "}\n";
}

void writeCase(std::ofstream & f, const std::string & run, const PlanRecord & rec)
{
  const auto & c = *rec.chosen;
  std::vector<double> t, x, y, yaw, v, a, k, s, d;
  for (const auto & p : c.points) {
    t.push_back(p.t);
    x.push_back(p.x);
    y.push_back(p.y);
    yaw.push_back(p.yaw);
    v.push_back(p.v);
    a.push_back(p.a);
    k.push_back(p.kappa);
    s.push_back(p.s);
    d.push_back(p.d);
  }
  f << "{\"type\":\"case\",\"run\":\"" << run << "\",\"t\":" << rec.t << ",\"degraded\":"
    << (rec.degraded ? "true" : "false") << ",\"candidate\":{\"t\":" << arr(t) << ",\"x\":" << arr(x)
    << ",\"y\":" << arr(y) << ",\"yaw\":" << arr(yaw) << ",\"v\":" << arr(v) << ",\"a\":" << arr(a)
    << ",\"kappa\":" << arr(k) << ",\"s\":" << arr(s) << ",\"d\":" << arr(d) << "},\"static\":[";
  for (std::size_t i = 0; i < rec.static_obstacles->size(); ++i) {
    const auto & o = (*rec.static_obstacles)[i];
    f << (i ? "," : "") << "{\"x\":" << o.center.x() << ",\"y\":" << o.center.y() << ",\"yaw\":" << o.yaw
      << ",\"hl\":" << o.half_length << ",\"hw\":" << o.half_width << "}";
  }
  f << "],\"dynamic\":[";
  for (std::size_t i = 0; i < rec.dynamic->size(); ++i) {
    const auto & o = (*rec.dynamic)[i];
    std::vector<double> px, py, pyaw;
    for (const auto & st : o.pred) {
      px.push_back(st.pos.x());
      py.push_back(st.pos.y());
      pyaw.push_back(st.yaw);
    }
    f << (i ? "," : "") << "{\"length\":" << o.length << ",\"width\":" << o.width << ",\"x\":" << arr(px)
      << ",\"y\":" << arr(py) << ",\"yaw\":" << arr(pyaw) << "}";
  }
  f << "]}\n";
}
}  // namespace

int main(int argc, char ** argv)
{
  int seeds = 5, every = 5;
  std::string out = "phase6_cases.jsonl";
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seeds") && i + 1 < argc) {
      seeds = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--every") && i + 1 < argc) {
      every = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--out") && i + 1 < argc) {
      out = argv[++i];
    } else {
      std::fprintf(stderr, "usage: %s [--seeds N] [--every K] [--out file.jsonl]\n", argv[0]);
      return 2;
    }
  }
  av_core::VehicleParams vp;
  vp.wheelbase = 2.865;
  vp.track_width = 1.54;
  vp.length = 4.62;
  vp.width = 1.82;
  vp.rear_overhang = 0.90;
  std::ofstream f(out);
  int cases = 0;
  for (const auto & name : roadScenarioNames()) {
    for (int seed = 1; seed <= seeds; ++seed) {
      const auto sc = makeRoadScenario(name, seed, vp, 300.0);
      const std::string run = name + "_" + std::to_string(seed);
      writeRoad(f, run, sc.road);
      ClosedLoopConfig cl;
      int n = 0;
      cl.on_plan = [&](const PlanRecord & rec) {
          if (n++ % every == 0) {
            writeCase(f, run, rec);
            ++cases;
          }
        };
      runClosedLoop(sc, vp, FrenetPlannerConfig{}, cl);
    }
  }
  for (const auto & name : trafficScenarioNames()) {
    for (int seed = 1; seed <= seeds; ++seed) {
      const auto sc = makeTrafficScenario(name, seed);
      const std::string run = name + "_" + std::to_string(seed);
      writeRoad(f, run, sc.road);
      TrafficLoopConfig cfg;
      cfg.seed = static_cast<unsigned>(seed);
      int n = 0;
      cfg.on_plan = [&](const PlanRecord & rec) {
          if (n++ % every == 0) {
            writeCase(f, run, rec);
            ++cases;
          }
        };
      runTrafficLoop(sc, vp, FrenetPlannerConfig{}, cfg);
    }
  }
  std::printf("wrote %d cases to %s\n", cases, out.c_str());
  return 0;
}
