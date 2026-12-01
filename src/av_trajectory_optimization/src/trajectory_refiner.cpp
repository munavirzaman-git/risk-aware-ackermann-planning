#include "av_trajectory_optimization/trajectory_refiner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace av_trajectory_optimization
{

using casadi::SX;

TrajectoryRefiner::TrajectoryRefiner(const RefinerConfig & cfg)
: cfg_(cfg)
{
  const int N = cfg_.N;
  const bool v2 = cfg_.jerk_as_input;
  const int nx = v2 ? 6 : 5;
  const double dt = cfg_.dt, L = cfg_.wheelbase;
  const SX xs = SX::sym("x", nx), us = SX::sym("u", 2);
  const casadi::Function f("f", {xs, us}, {v2 ?
      SX::vertcat({xs(3) * cos(xs(2)), xs(3) * sin(xs(2)), xs(3) * tan(xs(4)) / L, xs(5), us(1), us(0)}) :
      SX::vertcat({xs(3) * cos(xs(2)), xs(3) * sin(xs(2)), xs(3) * tan(xs(4)) / L, us(0), us(1)})});
  auto rk4 = [&](const SX & xk, const SX & uk) {
      const SX k1 = f(std::vector<SX>{xk, uk})[0];
      const SX k2 = f(std::vector<SX>{xk + dt / 2 * k1, uk})[0];
      const SX k3 = f(std::vector<SX>{xk + dt / 2 * k2, uk})[0];
      const SX k4 = f(std::vector<SX>{xk + dt * k3, uk})[0];
      return xk + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
    };
  const SX X = SX::sym("X", nx, N + 1), U = SX::sym("U", 2, N);
  const SX P = SX::sym("P", 5 + 5 * (N + 1) + 1);   // x0 (5), refs, a0 (current acceleration)
  const SX R = SX::reshape(P(casadi::Slice(5, 5 + 5 * (N + 1))), 5, N + 1);
  const SX a_prev = P(5 + 5 * (N + 1));
  const SX x0 = v2 ? SX::vertcat({P(casadi::Slice(0, 5)), a_prev}) : P(casadi::Slice(0, 5));
  std::vector<SX> g{X(casadi::Slice(), 0) - x0};
  lbg_.assign(nx, 0.0);
  ubg_.assign(nx, 0.0);
  SX J = 0;
  for (int k = 0; k < N; ++k) {
    g.push_back(X(casadi::Slice(), k + 1) - rk4(X(casadi::Slice(), k), U(casadi::Slice(), k)));
    lbg_.insert(lbg_.end(), nx, 0.0);
    ubg_.insert(ubg_.end(), nx, 0.0);
    if (v2) {
      J += cfg_.w_jerk * pow(U(0, k), 2) + cfg_.w_sr * pow(U(1, k), 2);
    } else {
      const SX a_last = k == 0 ? a_prev : U(0, k - 1);
      J += cfg_.w_jerk * pow((U(0, k) - a_last) / dt, 2) + cfg_.w_sr * pow(U(1, k), 2);
    }
    if (k > 0) {
      J += cfg_.w_sa * pow((U(1, k) - U(1, k - 1)) / dt, 2);
    }
  }
  for (int k = 1; k <= N; ++k) {
    const SX dx = X(0, k) - R(0, k), dy = X(1, k) - R(1, k);
    const SX c = R(3, k), s = R(4, k);
    const SX lat = -s * dx + c * dy, lon = c * dx + s * dy;
    const SX ay = pow(X(3, k), 2) * tan(X(4, k)) / L;
    J += cfg_.w_track * (dx * dx + dy * dy) + cfg_.w_v * pow(X(3, k) - R(2, k), 2) + cfg_.w_lat * ay * ay;
    g.push_back(SX::vertcat({lat, lon, ay}));
    lbg_.insert(lbg_.end(), {-cfg_.tr_lat, -cfg_.tr_lon, -cfg_.ay_lim});
    ubg_.insert(ubg_.end(), {cfg_.tr_lat, cfg_.tr_lon, cfg_.ay_lim});
  }
  const SX w = SX::vertcat({SX::reshape(X, -1, 1), SX::reshape(U, -1, 1)});
  const double inf = std::numeric_limits<double>::infinity();
  for (int k = 0; k <= N; ++k) {
    lbx_.insert(lbx_.end(), {-inf, -inf, -inf, 0.0, -cfg_.delta_max});
    ubx_.insert(ubx_.end(), {inf, inf, inf, cfg_.v_max, cfg_.delta_max});
    if (v2) {
      lbx_.push_back(-cfg_.b_max);
      ubx_.push_back(cfg_.a_max);
    }
  }
  for (int k = 0; k < N; ++k) {
    if (v2) {
      lbx_.insert(lbx_.end(), {-cfg_.jerk_max, -cfg_.rate_max});
      ubx_.insert(ubx_.end(), {cfg_.jerk_max, cfg_.rate_max});
    } else {
      lbx_.insert(lbx_.end(), {-cfg_.b_max, -cfg_.rate_max});
      ubx_.insert(ubx_.end(), {cfg_.a_max, cfg_.rate_max});
    }
  }
  const casadi::SXDict nlp{{"x", w}, {"f", J}, {"g", SX::vertcat(g)}, {"p", P}};
  const casadi::Dict opts{{"print_time", false}, {"ipopt.print_level", 0}, {"ipopt.sb", "yes"},
    {"ipopt.max_iter", cfg_.max_iter}, {"ipopt.tol", cfg_.tol}, {"ipopt.max_cpu_time", cfg_.max_cpu_time}};
  solver_ = casadi::nlpsol("refine", "ipopt", nlp, opts);
}

RefineResult TrajectoryRefiner::refine(const RefineInput & in) const
{
  const int N = cfg_.N;
  const std::size_t n = static_cast<std::size_t>(N) + 1;
  if (in.x.size() < n || in.y.size() < n || in.yaw.size() < n || in.v.size() < n || in.a.size() < n ||
    in.kappa.size() < n)
  {
    throw std::invalid_argument("TrajectoryRefiner: candidate needs N + 1 samples");
  }
  const double L = cfg_.wheelbase, dt = cfg_.dt;
  std::vector<double> delta(n);
  for (std::size_t k = 0; k < n; ++k) {
    delta[k] = std::atan(L * in.kappa[k]);
  }
  // parameters: x0, per-step reference [x, y, v, cos(yaw), sin(yaw)], previous acceleration
  std::vector<double> p{in.x[0], in.y[0], in.yaw[0], in.v[0], delta[0]};
  for (std::size_t k = 0; k < n; ++k) {
    p.insert(p.end(), {in.x[k], in.y[k], in.v[k], std::cos(in.yaw[k]), std::sin(in.yaw[k])});
  }
  p.push_back(in.a[0]);
  // warm start from the candidate
  const bool v2 = cfg_.jerk_as_input;
  const std::size_t nx = v2 ? 6 : 5;
  std::vector<double> w0;
  w0.reserve(nx * n + 2 * N);
  for (std::size_t k = 0; k < n; ++k) {
    w0.insert(w0.end(), {in.x[k], in.y[k], in.yaw[k], in.v[k], delta[k]});
    if (v2) {
      w0.push_back(std::clamp(in.a[k], -cfg_.b_max, cfg_.a_max));
    }
  }
  for (int k = 0; k < N; ++k) {
    w0.push_back(v2 ? std::clamp((in.a[k + 1] - in.a[k]) / dt, -cfg_.jerk_max, cfg_.jerk_max) : in.a[k]);
    w0.push_back(std::clamp((delta[k + 1] - delta[k]) / dt, -cfg_.rate_max, cfg_.rate_max));
  }
  const auto t0 = std::chrono::steady_clock::now();
  const casadi::DMDict sol = solver_(casadi::DMDict{{"x0", w0}, {"p", p}, {"lbx", lbx_}, {"ubx", ubx_},
        {"lbg", lbg_}, {"ubg", ubg_}});
  RefineResult r;
  r.solve_ms = 1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const casadi::Dict stats = solver_.stats();
  r.status = stats.at("return_status").as_string();
  r.iterations = stats.count("iter_count") ? static_cast<int>(stats.at("iter_count")) : 0;
  r.solved = r.status == "Solve_Succeeded" || r.status == "Solved_To_Acceptable_Level";
  r.objective = static_cast<double>(sol.at("f"));
  const std::vector<double> w = sol.at("x").nonzeros();
  for (std::size_t k = 0; k < n; ++k) {
    r.x.push_back(w[nx * k + 0]);
    r.y.push_back(w[nx * k + 1]);
    r.yaw.push_back(w[nx * k + 2]);
    r.v.push_back(w[nx * k + 3]);
    r.delta.push_back(w[nx * k + 4]);
    if (v2) {
      r.a.push_back(w[nx * k + 5]);
    }
  }
  for (int k = 0; k < N; ++k) {
    if (!v2) {
      r.a.push_back(w[nx * n + 2 * k]);
    }
    r.delta_dot.push_back(w[nx * n + 2 * k + 1]);
  }
  return r;
}

}  // namespace av_trajectory_optimization
