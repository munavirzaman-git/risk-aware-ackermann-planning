#include "av_trajectory_optimization/refinement.hpp"

#include <algorithm>
#include <cmath>

namespace av_trajectory_optimization
{

RefinementOutcome refineAndValidate(
  const TrajectoryRefiner & refiner, const av_local_planning::PlanRecord & rec,
  std::vector<av_local_planning::TrajPoint> & out, double min_candidate_jerk)
{
  RefinementOutcome o;
  const auto & cand = rec.chosen->points;
  const int N = refiner.config().N;
  if (rec.degraded) {
    o.reason = "degraded cycle";
    return o;
  }
  if (static_cast<int>(cand.size()) != N + 1 || !rec.planner || !rec.map) {
    o.reason = "unsuitable candidate";
    return o;
  }
  if (min_candidate_jerk > 0.0) {
    double jmax = 0.0;
    for (std::size_t k = 1; k < cand.size(); ++k) {
      jmax = std::max(jmax, std::abs(cand[k].a - cand[k - 1].a) / (cand[k].t - cand[k - 1].t));
    }
    if (jmax <= min_candidate_jerk) {
      o.reason = "smooth candidate (not refined)";
      return o;
    }
  }
  RefineInput in;
  for (const auto & p : cand) {
    in.x.push_back(p.x);
    in.y.push_back(p.y);
    in.yaw.push_back(p.yaw);
    in.v.push_back(p.v);
    in.a.push_back(p.a);
    in.kappa.push_back(p.kappa);
  }
  o.attempted = true;
  const RefineResult r = refiner.refine(in);
  o.solve_ms = r.solve_ms;
  o.solved = r.solved;
  if (!r.solved) {
    o.reason = "solver: " + r.status;
    return o;
  }
  std::vector<av_local_planning::TrajPoint> pts(cand.size());
  const double L = refiner.config().wheelbase;
  for (int k = 0; k <= N; ++k) {
    auto & p = pts[k];
    p.t = cand[k].t;
    p.x = r.x[k];
    p.y = r.y[k];
    p.yaw = r.yaw[k];
    p.v = r.v[k];
    p.a = k < static_cast<int>(r.a.size()) ? r.a[k] : r.a.back();   // v2: state (N+1); v1: input (N)
    p.kappa = std::tan(r.delta[k]) / L;
    p.s = cand[k].s;   // initial guess; fillFrenet projects
    p.d = cand[k].d;
  }
  rec.planner->fillFrenet(pts);
  static const std::vector<av_local_planning::DynamicObstacle> kNone;
  o.reason = rec.planner->validate(pts, *rec.map, rec.start, rec.dynamic ? *rec.dynamic : kNone);
  if (o.reason.empty()) {
    o.accepted = true;
    out = std::move(pts);
  }
  return o;
}

}  // namespace av_trajectory_optimization
