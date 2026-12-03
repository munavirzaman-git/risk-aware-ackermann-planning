#include "av_control/mpc_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>

namespace av_control
{

namespace cs = casadi;

namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();

std::mutex & casadiSymbolicMutex()   // guards ALL CasADi use (see compute())
{
  static std::mutex m;
  return m;
}

cs::SX bicycle(const cs::SX & X, const cs::SX & U, double L)
{
  return cs::SX::vertcat({
      X(3) * cos(X(2)),
      X(3) * sin(X(2)),
      X(3) * tan(X(4)) / L,
      X(5),
      U(0),
      U(1)});
}

cs::SX rk4(const cs::SX & X, const cs::SX & U, double L, double h)
{
  const cs::SX k1 = bicycle(X, U, L);
  const cs::SX k2 = bicycle(X + 0.5 * h * k1, U, L);
  const cs::SX k3 = bicycle(X + 0.5 * h * k2, U, L);
  const cs::SX k4 = bicycle(X + h * k3, U, L);
  return X + h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4);
}
}  // namespace

MpcController::MpcController(const ControlLimits & lim, const MpcConfig & cfg,
  const PurePursuitConfig & fallback_cfg)
: lim_(lim), cfg_(cfg), fallback_(lim, fallback_cfg)
{
  std::lock_guard<std::mutex> lock(casadiSymbolicMutex());
  const int N = cfg_.N, nx = nx_, nu = nu_;
  const double L = lim_.wheelbase;
  const int nw = N * (nx + nu) + nx + N;   // X_0 U_0 ... X_{N-1} U_{N-1} X_N | slacks s_1..s_N
  const cs::SX w = cs::SX::sym("w", nw);
  const int np = 6;   // per step: x_r, y_r, yaw_r, v_r, a_r, delta_r
  const cs::SX p = cs::SX::sym("p", nx + np * (N + 1));   // x0 | reference per k
  auto Xk = [&](int k) {return w(cs::Slice(k * (nx + nu), k * (nx + nu) + nx));};
  auto Uk = [&](int k) {return w(cs::Slice(k * (nx + nu) + nx, k * (nx + nu) + nx + nu));};
  auto Sk = [&](int k) {return w(N * (nx + nu) + nx + (k - 1));};   // k = 1..N

  cs::SX J = 0;
  std::vector<cs::SX> g;
  g.push_back(Xk(0) - p(cs::Slice(0, nx)));
  for (int k = 0; k <= N; ++k) {
    const cs::SX X = Xk(k);
    const int r = nx + np * k;
    const cs::SX xr = p(r), yr = p(r + 1), yawr = p(r + 2), vr = p(r + 3), ar = p(r + 4), dr = p(r + 5);
    const cs::SX dx = X(0) - xr, dy = X(1) - yr;
    const cs::SX e_lat = -sin(yawr) * dx + cos(yawr) * dy;
    const cs::SX e_lon = cos(yawr) * dx + sin(yawr) * dy;
    const double wt = k == N ? cfg_.w_terminal : 1.0;
    if (k > 0) {   // X_0 is fixed: its errors are constants
      J += wt * (cfg_.w_lat * e_lat * e_lat + cfg_.w_lon * e_lon * e_lon +
        cfg_.w_yaw * (X(2) - yawr) * (X(2) - yawr) + cfg_.w_v * (X(3) - vr) * (X(3) - vr));
      // feed-forward: follow the plan's own acceleration and steering (the planner chose them)
      J += cfg_.w_accel_ff * (X(5) - ar) * (X(5) - ar) + cfg_.w_steer_ff * (X(4) - dr) * (X(4) - dr);
      const cs::SX ay = X(3) * X(3) * tan(X(4)) / L;
      g.push_back(ay - Sk(k));
      g.push_back(-ay - Sk(k));
      J += cfg_.w_slack * (Sk(k) + Sk(k) * Sk(k));
    }
    if (k < N) {
      const cs::SX U = Uk(k);
      J += cfg_.w_steer_rate * U(0) * U(0) + cfg_.w_jerk * U(1) * U(1);
      g.push_back(Xk(k + 1) - rk4(X, U, L, cfg_.dt));
    }
  }
  cs::Dict opts;
  opts["ipopt.print_level"] = 0;
  opts["print_time"] = false;
  opts["ipopt.sb"] = "yes";
  opts["ipopt.max_iter"] = cfg_.max_iter;
  opts["ipopt.max_cpu_time"] = cfg_.max_cpu_time;
  opts["ipopt.tol"] = cfg_.tol;
  opts["ipopt.acceptable_tol"] = 1e-4;
  opts["error_on_fail"] = false;
  solver_ = cs::nlpsol("mpc", "ipopt", cs::SXDict{{"x", w}, {"p", p}, {"f", J}, {"g", cs::SX::vertcat(g)}},
      opts);

  lbx_.assign(nw, -kInf);
  ubx_.assign(nw, kInf);
  for (int k = 0; k <= N; ++k) {
    const int i = k * (nx + nu);
    lbx_[i + 3] = 0.0;
    ubx_[i + 3] = lim_.max_speed;
    lbx_[i + 4] = -lim_.max_steer;
    ubx_[i + 4] = lim_.max_steer;
    lbx_[i + 5] = -lim_.max_decel;
    ubx_[i + 5] = lim_.max_accel;
    if (k < N) {
      lbx_[i + nx] = -lim_.max_steer_rate;
      ubx_[i + nx] = lim_.max_steer_rate;
      lbx_[i + nx + 1] = -lim_.max_jerk;
      ubx_[i + nx + 1] = lim_.max_jerk;
    }
  }
  for (int k = 1; k <= N; ++k) {
    lbx_[N * (nx + nu) + nx + k - 1] = 0.0;
  }
  // g: initial (nx) then per k: [ay+, ay-] (k >= 1) followed by dynamics (nx) (k < N)
  for (int k = 0; k <= N; ++k) {
    if (k == 0) {
      for (int j = 0; j < nx; ++j) {lbg_.push_back(0.0); ubg_.push_back(0.0);}
    } else {
      for (int j = 0; j < 2; ++j) {lbg_.push_back(-kInf); ubg_.push_back(lim_.max_lat_accel);}
    }
    if (k < N) {
      for (int j = 0; j < nx; ++j) {lbg_.push_back(0.0); ubg_.push_back(0.0);}
    }
  }
}

MpcController::~MpcController()
{
  std::lock_guard<std::mutex> lock(casadiSymbolicMutex());
  solver_ = casadi::Function();   // release the expression graph under the lock
}

void MpcController::reset()
{
  have_prev_ = false;
  have_last_cmd_ = false;
  plan_.clear();
}

std::vector<double> MpcController::warmGuess(
  const std::vector<double> & x0, const std::vector<RefPoint> & refk, double stamp) const
{
  const int N = cfg_.N, nx = nx_, nu = nu_, stride = nx + nu;
  const int nw = N * stride + nx + N;
  std::vector<double> w(nw, 0.0);
  const double elapsed = stamp - prev_stamp_;
  if (cfg_.warm_start && have_prev_ && elapsed >= 0.0 && elapsed <= 0.5 * N * cfg_.dt) {
    // Previous solution evaluated at t = k dt + elapsed (linear between knots, held at the end).
    auto prevAt = [&](int offset, int width, double t, std::vector<double> & out, int maxk) {
        const double kf = std::min(t / cfg_.dt, static_cast<double>(maxk));
        const int k0 = std::min(static_cast<int>(std::floor(kf)), maxk);
        const int k1 = std::min(k0 + 1, maxk);
        const double u = kf - k0;
        for (int j = 0; j < width; ++j) {
          out[j] = (1 - u) * prev_w_[k0 * stride + offset + j] + u * prev_w_[k1 * stride + offset + j];
        }
      };
    std::vector<double> xs(nx), us(nu);
    for (int k = 0; k <= N; ++k) {
      const double t = k * cfg_.dt + elapsed;
      prevAt(0, nx, t, xs, N);
      std::copy(xs.begin(), xs.end(), w.begin() + k * stride);
      if (k < N) {
        prevAt(nx, nu, t, us, N - 1);
        std::copy(us.begin(), us.end(), w.begin() + k * stride + nx);
      }
    }
    // keep the yaw guess continuous with the (unwrapped) current yaw
    const double shift = x0[2] - w[2];
    const double turns = 2.0 * M_PI * std::round(shift / (2.0 * M_PI));
    for (int k = 0; k <= N; ++k) {
      w[k * stride + 2] += turns;
    }
  } else {
    // Cold: the reference itself, with feed-forward steering atan(L kappa) and its acceleration.
    for (int k = 0; k <= N; ++k) {
      const RefPoint & r = refk[k];
      double * X = &w[k * stride];
      X[0] = r.x;
      X[1] = r.y;
      X[2] = r.yaw;
      X[3] = std::clamp(r.v, 0.0, lim_.max_speed);
      X[4] = std::clamp(std::atan(lim_.wheelbase * r.kappa), -lim_.max_steer, lim_.max_steer);
      X[5] = std::clamp(r.a, -lim_.max_decel, lim_.max_accel);
    }
  }
  std::copy(x0.begin(), x0.end(), w.begin());
  return w;
}

std::optional<TrackingCommand> MpcController::compute(
  const TrackState & s, double tau, const std::vector<RefPoint> & ref)
{
  if (ref.size() < 2) {
    return std::nullopt;
  }
  const int N = cfg_.N, nx = nx_, stride = nx_ + nu_;
  // Initial state, clamped into the bounds so that X_0 = x0 is always feasible. The acceleration
  // comes from the actuator model and the last speed command when there is one.
  // v1: reconstructed from the last command and the measured speed (needs the lag model to be right);
  // v2: the acceleration last commanded.
  const double a_now = cfg_.absolute_setpoint ? (have_last_cmd_ ? last_accel_cmd_ : s.accel) :
    ((cfg_.speed_tau > 0.0 && have_last_cmd_) ? (last_speed_cmd_ - s.v) / cfg_.speed_tau : s.accel);
  std::vector<double> x0 = {s.x, s.y, s.yaw,
    std::clamp(s.v, 0.0, lim_.max_speed),
    std::clamp(s.steer, -lim_.max_steer, lim_.max_steer),
    std::clamp(a_now, -lim_.max_decel, lim_.max_accel)};
  // Reference at the prediction times, yaw unwrapped continuously starting next to the vehicle yaw.
  std::vector<RefPoint> refk(N + 1);
  std::vector<double> pv(x0);
  double prev_yaw = s.yaw;
  for (int k = 0; k <= N; ++k) {
    refk[k] = sampleReference(ref, tau + k * cfg_.dt);
    refk[k].yaw = prev_yaw + wrapAngle(refk[k].yaw - prev_yaw);
    prev_yaw = refk[k].yaw;
    pv.insert(pv.end(), {refk[k].x, refk[k].y, refk[k].yaw, refk[k].v,
      std::clamp(refk[k].a, -lim_.max_decel, lim_.max_accel),
      std::clamp(std::atan(lim_.wheelbase * refk[k].kappa), -lim_.max_steer, lim_.max_steer)});
  }
  const std::vector<double> w0 = warmGuess(x0, refk, s.stamp);

  // ALL CasADi objects of a solve (argument and result matrices, stats) are created, used and destroyed
  // inside one global lock. CasADi shares sparsity patterns between matrices of the same shape with
  // non-atomic reference counts, so even building a DM argument in parallel threads corrupts them:
  // on cclab, building the arguments outside the lock segfaulted in Sparsity::nnz() under the solve
  // call (gdb, 16 threads). Solve time is measured inside the lock, so waiting is never counted.
  std::vector<double> wopt;
  double ms = 0.0;
  std::string status;
  int iters = 0;
  {
    std::lock_guard<std::mutex> lock(casadiSymbolicMutex());
    cs::DMDict arg = {{"x0", w0}, {"p", pv}, {"lbx", lbx_}, {"ubx", ubx_}, {"lbg", lbg_}, {"ubg", ubg_}};
    const auto t0 = std::chrono::steady_clock::now();
    cs::DMDict res = solver_(arg);
    ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    const cs::Dict st = solver_.stats();
    status = st.at("return_status").get_str();
    iters = st.count("iter_count") ? static_cast<int>(st.at("iter_count")) : 0;
    wopt = std::vector<double>(res.at("x"));
  }   // arg, res, st destroyed here, before the lock is released (reverse declaration order)
  ++solves_;
  const bool ok = status == "Solve_Succeeded" || status == "Solved_To_Acceptable_Level";

  if (!ok) {
    ++fallbacks_;
    have_prev_ = false;
    auto c = fallback_.compute(s, tau, ref);
    if (!c) {
      return std::nullopt;
    }
    c->fallback = true;
    c->status = status;
    c->solve_ms = ms;
    c->iterations = iters;
    last_speed_cmd_ = c->speed;
    last_accel_cmd_ = c->accel;
    have_last_cmd_ = true;
    return c;
  }

  prev_w_ = wopt;
  prev_stamp_ = s.stamp;
  have_prev_ = true;
  plan_.assign(N + 1, std::vector<double>(nx));
  for (int k = 0; k <= N; ++k) {
    for (int j = 0; j < nx; ++j) {
      plan_[k][j] = wopt[k * stride + j];
    }
  }
  // Plan evaluated exactly within an interval: delta and a are piecewise linear, v piecewise quadratic.
  auto at = [&](double t, int comp) {
      const int k = std::clamp(static_cast<int>(std::floor(t / cfg_.dt)), 0, N - 1);
      const double h = std::min(t - k * cfg_.dt, cfg_.dt);
      const double * X = &wopt[k * stride];
      const double * U = &wopt[k * stride + nx];
      if (comp == 4) {return X[4] + U[0] * h;}
      if (comp == 5) {return X[5] + U[1] * h;}
      return X[3] + X[5] * h + 0.5 * U[1] * h * h;   // v
    };
  TrackingCommand c;
  c.steer = std::clamp(at(cfg_.control_period, 4), -lim_.max_steer, lim_.max_steer);
  c.accel = at(cfg_.control_period, 5);
  if (cfg_.absolute_setpoint) {
    const double a0 = x0[5], a1 = c.accel;
    const double u_prev = have_last_cmd_ ? last_speed_cmd_ : s.v;
    const double u = u_prev + cfg_.control_period * 0.5 * (a0 + a1) + cfg_.speed_tau * (a1 - a0);
    c.speed = std::clamp(u, std::max(0.0, s.v - cfg_.setpoint_band),
        std::min(lim_.max_speed, s.v + cfg_.setpoint_band));
  } else {
    c.speed = std::max(0.0, at(cfg_.control_period, 3) + cfg_.speed_tau * c.accel);
  }
  last_speed_cmd_ = c.speed;
  last_accel_cmd_ = c.accel;
  have_last_cmd_ = true;
  if (const auto p = projectOnReference(ref, s.x, s.y)) {
    c.cross_track = p->cross_track;
    c.heading_error = wrapAngle(s.yaw - p->yaw);
  }
  c.solve_ms = ms;
  c.iterations = iters;
  c.status = status;
  return c;
}

}  // namespace av_control
