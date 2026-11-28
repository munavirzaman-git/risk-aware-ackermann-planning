// Reeds-Shepp shortest paths. Formulas follow Reeds & Shepp (1990), section 8, with the
// corrections used by OMPL's ReedsSheppStateSpace. Every candidate produced here is
// verified by forward integration in test/test_reeds_shepp.cpp.

#include "av_core/reeds_shepp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "av_core/kinematic_bicycle.hpp"  // normalizeAngle

namespace av_core
{

namespace
{

constexpr double kZero = 10.0 * std::numeric_limits<double>::epsilon();
constexpr double kPi = M_PI;

using S = RSSegment;
const S kTypes[18][5] = {
  {S::Left, S::Right, S::Left, S::None, S::None},            // 0
  {S::Right, S::Left, S::Right, S::None, S::None},           // 1
  {S::Left, S::Right, S::Left, S::Right, S::None},           // 2
  {S::Right, S::Left, S::Right, S::Left, S::None},           // 3
  {S::Left, S::Right, S::Straight, S::Left, S::None},        // 4
  {S::Right, S::Left, S::Straight, S::Right, S::None},       // 5
  {S::Left, S::Straight, S::Right, S::Left, S::None},        // 6
  {S::Right, S::Straight, S::Left, S::Right, S::None},       // 7
  {S::Left, S::Right, S::Straight, S::Right, S::None},       // 8
  {S::Right, S::Left, S::Straight, S::Left, S::None},        // 9
  {S::Right, S::Straight, S::Right, S::Left, S::None},       // 10
  {S::Left, S::Straight, S::Left, S::Right, S::None},        // 11
  {S::Left, S::Straight, S::Right, S::None, S::None},        // 12
  {S::Right, S::Straight, S::Left, S::None, S::None},        // 13
  {S::Left, S::Straight, S::Left, S::None, S::None},         // 14
  {S::Right, S::Straight, S::Right, S::None, S::None},       // 15
  {S::Left, S::Right, S::Straight, S::Left, S::Right},       // 16
  {S::Right, S::Left, S::Straight, S::Right, S::Left},       // 17
};

double mod2pi(double x)
{
  double v = std::fmod(x, 2.0 * kPi);
  if (v < -kPi) {
    v += 2.0 * kPi;
  } else if (v > kPi) {
    v -= 2.0 * kPi;
  }
  return v;
}

void polar(double x, double y, double & r, double & theta)
{
  r = std::sqrt(x * x + y * y);
  theta = std::atan2(y, x);
}

void tauOmega(double u, double v, double xi, double eta, double phi, double & tau, double & omega)
{
  const double delta = mod2pi(u - v);
  const double A = std::sin(u) - std::sin(delta);
  const double B = std::cos(u) - std::cos(delta) - 1.0;
  const double t1 = std::atan2(eta * A - xi * B, xi * A + eta * B);
  const double t2 = 2.0 * (std::cos(delta) - std::cos(v) - std::cos(u)) + 3.0;
  tau = (t2 < 0.0) ? mod2pi(t1 + kPi) : mod2pi(t1);
  omega = mod2pi(tau - u + v - phi);
}

// ---- base word equations (normalised coordinates, start at origin facing +x) ----

bool LpSpLp(double x, double y, double phi, double & t, double & u, double & v)
{
  polar(x - std::sin(phi), y - 1.0 + std::cos(phi), u, t);
  if (t >= -kZero) {
    v = mod2pi(phi - t);
    if (v >= -kZero) {
      return true;
    }
  }
  return false;
}

bool LpSpRp(double x, double y, double phi, double & t, double & u, double & v)
{
  double t1, u1;
  polar(x + std::sin(phi), y - 1.0 - std::cos(phi), u1, t1);
  u1 = u1 * u1;
  if (u1 >= 4.0) {
    u = std::sqrt(u1 - 4.0);
    const double theta = std::atan2(2.0, u);
    t = mod2pi(t1 + theta);
    v = mod2pi(t - phi);
    return t >= -kZero && v >= -kZero;
  }
  return false;
}

bool LpRmL(double x, double y, double phi, double & t, double & u, double & v)
{
  const double xi = x - std::sin(phi), eta = y - 1.0 + std::cos(phi);
  double u1, theta;
  polar(xi, eta, u1, theta);
  if (u1 <= 4.0) {
    u = -2.0 * std::asin(0.25 * u1);
    t = mod2pi(theta + 0.5 * u + kPi);
    v = mod2pi(phi - t + u);
    return t >= -kZero && u <= kZero;
  }
  return false;
}

bool LpRupLumRm(double x, double y, double phi, double & t, double & u, double & v)
{
  const double xi = x + std::sin(phi), eta = y - 1.0 - std::cos(phi);
  const double rho = 0.25 * (2.0 + std::sqrt(xi * xi + eta * eta));
  if (rho <= 1.0) {
    u = std::acos(rho);
    tauOmega(u, -u, xi, eta, phi, t, v);
    return t >= -kZero && v <= kZero;
  }
  return false;
}

bool LpRumLumRp(double x, double y, double phi, double & t, double & u, double & v)
{
  const double xi = x + std::sin(phi), eta = y - 1.0 - std::cos(phi);
  const double rho = (20.0 - xi * xi - eta * eta) / 16.0;
  if (rho >= 0.0 && rho <= 1.0) {
    u = -std::acos(rho);
    if (u >= -0.5 * kPi) {
      tauOmega(u, u, xi, eta, phi, t, v);
      return t >= -kZero && v >= -kZero;
    }
  }
  return false;
}

bool LpRmSmLm(double x, double y, double phi, double & t, double & u, double & v)
{
  const double xi = x - std::sin(phi), eta = y - 1.0 + std::cos(phi);
  double rho, theta;
  polar(xi, eta, rho, theta);
  if (rho >= 2.0) {
    const double r = std::sqrt(rho * rho - 4.0);
    u = 2.0 - r;
    t = mod2pi(theta + std::atan2(r, -2.0));
    v = mod2pi(phi - 0.5 * kPi - t);
    return t >= -kZero && u <= kZero && v <= kZero;
  }
  return false;
}

bool LpRmSmRm(double x, double y, double phi, double & t, double & u, double & v)
{
  const double xi = x + std::sin(phi), eta = y - 1.0 - std::cos(phi);
  double rho, theta;
  polar(-eta, xi, rho, theta);
  if (rho >= 2.0) {
    t = theta;
    u = 2.0 - rho;
    v = mod2pi(t + 0.5 * kPi - phi);
    return t >= -kZero && u <= kZero && v <= kZero;
  }
  return false;
}

bool LpRmSLmRp(double x, double y, double phi, double & t, double & u, double & v)
{
  const double xi = x + std::sin(phi), eta = y - 1.0 - std::cos(phi);
  double rho, theta;
  polar(xi, eta, rho, theta);
  if (rho >= 2.0) {
    u = 4.0 - std::sqrt(rho * rho - 4.0);
    if (u <= kZero) {
      t = mod2pi(std::atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta));
      v = mod2pi(t - phi);
      return t >= -kZero && v >= -kZero;
    }
  }
  return false;
}

// ---- families with symmetries ----

using Out = std::vector<ReedsSheppPath>;

void add(Out & out, int type, double a, double b, double c, double d = 0.0, double e = 0.0)
{
  ReedsSheppPath p;
  p.type_index = type;
  for (int i = 0; i < 5; ++i) {
    p.types[i] = kTypes[type][i];
  }
  p.lengths = {a, b, c, d, e};
  out.push_back(p);
}

void CSC(double x, double y, double phi, Out & out)
{
  double t, u, v;
  if (LpSpLp(x, y, phi, t, u, v)) {add(out, 14, t, u, v);}
  if (LpSpLp(-x, y, -phi, t, u, v)) {add(out, 14, -t, -u, -v);}   // timeflip
  if (LpSpLp(x, -y, -phi, t, u, v)) {add(out, 15, t, u, v);}      // reflect
  if (LpSpLp(-x, -y, phi, t, u, v)) {add(out, 15, -t, -u, -v);}   // timeflip + reflect
  if (LpSpRp(x, y, phi, t, u, v)) {add(out, 12, t, u, v);}
  if (LpSpRp(-x, y, -phi, t, u, v)) {add(out, 12, -t, -u, -v);}
  if (LpSpRp(x, -y, -phi, t, u, v)) {add(out, 13, t, u, v);}
  if (LpSpRp(-x, -y, phi, t, u, v)) {add(out, 13, -t, -u, -v);}
}

void CCC(double x, double y, double phi, Out & out)
{
  double t, u, v;
  if (LpRmL(x, y, phi, t, u, v)) {add(out, 0, t, u, v);}
  if (LpRmL(-x, y, -phi, t, u, v)) {add(out, 0, -t, -u, -v);}
  if (LpRmL(x, -y, -phi, t, u, v)) {add(out, 1, t, u, v);}
  if (LpRmL(-x, -y, phi, t, u, v)) {add(out, 1, -t, -u, -v);}
  // backwards
  const double xb = x * std::cos(phi) + y * std::sin(phi);
  const double yb = x * std::sin(phi) - y * std::cos(phi);
  if (LpRmL(xb, yb, phi, t, u, v)) {add(out, 0, v, u, t);}
  if (LpRmL(-xb, yb, -phi, t, u, v)) {add(out, 0, -v, -u, -t);}
  if (LpRmL(xb, -yb, -phi, t, u, v)) {add(out, 1, v, u, t);}
  if (LpRmL(-xb, -yb, phi, t, u, v)) {add(out, 1, -v, -u, -t);}
}

void CCCC(double x, double y, double phi, Out & out)
{
  double t, u, v;
  if (LpRupLumRm(x, y, phi, t, u, v)) {add(out, 2, t, u, -u, v);}
  if (LpRupLumRm(-x, y, -phi, t, u, v)) {add(out, 2, -t, -u, u, -v);}
  if (LpRupLumRm(x, -y, -phi, t, u, v)) {add(out, 3, t, u, -u, v);}
  if (LpRupLumRm(-x, -y, phi, t, u, v)) {add(out, 3, -t, -u, u, -v);}
  if (LpRumLumRp(x, y, phi, t, u, v)) {add(out, 2, t, u, u, v);}
  if (LpRumLumRp(-x, y, -phi, t, u, v)) {add(out, 2, -t, -u, -u, -v);}
  if (LpRumLumRp(x, -y, -phi, t, u, v)) {add(out, 3, t, u, u, v);}
  if (LpRumLumRp(-x, -y, phi, t, u, v)) {add(out, 3, -t, -u, -u, -v);}
}

void CCSC(double x, double y, double phi, Out & out)
{
  double t, u, v;
  const double h = 0.5 * kPi;
  if (LpRmSmLm(x, y, phi, t, u, v)) {add(out, 4, t, -h, u, v);}
  if (LpRmSmLm(-x, y, -phi, t, u, v)) {add(out, 4, -t, h, -u, -v);}
  if (LpRmSmLm(x, -y, -phi, t, u, v)) {add(out, 5, t, -h, u, v);}
  if (LpRmSmLm(-x, -y, phi, t, u, v)) {add(out, 5, -t, h, -u, -v);}
  if (LpRmSmRm(x, y, phi, t, u, v)) {add(out, 8, t, -h, u, v);}
  if (LpRmSmRm(-x, y, -phi, t, u, v)) {add(out, 8, -t, h, -u, -v);}
  if (LpRmSmRm(x, -y, -phi, t, u, v)) {add(out, 9, t, -h, u, v);}
  if (LpRmSmRm(-x, -y, phi, t, u, v)) {add(out, 9, -t, h, -u, -v);}
  // backwards
  const double xb = x * std::cos(phi) + y * std::sin(phi);
  const double yb = x * std::sin(phi) - y * std::cos(phi);
  if (LpRmSmLm(xb, yb, phi, t, u, v)) {add(out, 6, v, u, -h, t);}
  if (LpRmSmLm(-xb, yb, -phi, t, u, v)) {add(out, 6, -v, -u, h, -t);}
  if (LpRmSmLm(xb, -yb, -phi, t, u, v)) {add(out, 7, v, u, -h, t);}
  if (LpRmSmLm(-xb, -yb, phi, t, u, v)) {add(out, 7, -v, -u, h, -t);}
  if (LpRmSmRm(xb, yb, phi, t, u, v)) {add(out, 10, v, u, -h, t);}
  if (LpRmSmRm(-xb, yb, -phi, t, u, v)) {add(out, 10, -v, -u, h, -t);}
  if (LpRmSmRm(xb, -yb, -phi, t, u, v)) {add(out, 11, v, u, -h, t);}
  if (LpRmSmRm(-xb, -yb, phi, t, u, v)) {add(out, 11, -v, -u, h, -t);}
}

void CCSCC(double x, double y, double phi, Out & out)
{
  double t, u, v;
  const double h = 0.5 * kPi;
  if (LpRmSLmRp(x, y, phi, t, u, v)) {add(out, 16, t, -h, u, -h, v);}
  if (LpRmSLmRp(-x, y, -phi, t, u, v)) {add(out, 16, -t, h, -u, h, -v);}
  if (LpRmSLmRp(x, -y, -phi, t, u, v)) {add(out, 17, t, -h, u, -h, v);}
  if (LpRmSLmRp(-x, -y, phi, t, u, v)) {add(out, 17, -t, h, -u, h, -v);}
}

}  // namespace

double ReedsSheppPath::normalizedLength() const
{
  double l = 0.0;
  for (double s : lengths) {
    l += std::abs(s);
  }
  return l;
}

ReedsShepp::ReedsShepp(double turning_radius)
: rho_(turning_radius)
{
  if (!(rho_ > 0.0) || !std::isfinite(rho_)) {
    throw std::invalid_argument("ReedsShepp: turning radius must be finite and > 0");
  }
}

std::vector<ReedsSheppPath> ReedsShepp::candidates(const Pose2 & from, const Pose2 & to) const
{
  // Goal expressed in the start frame, normalised by the turning radius.
  const double dx = to.x - from.x, dy = to.y - from.y;
  const double c = std::cos(from.yaw), s = std::sin(from.yaw);
  const double x = (c * dx + s * dy) / rho_;
  const double y = (-s * dx + c * dy) / rho_;
  const double phi = normalizeAngle(to.yaw - from.yaw);

  Out out;
  out.reserve(64);
  CSC(x, y, phi, out);
  CCC(x, y, phi, out);
  CCCC(x, y, phi, out);
  CCSC(x, y, phi, out);
  CCSCC(x, y, phi, out);
  return out;
}

ReedsSheppPath ReedsShepp::shortest(const Pose2 & from, const Pose2 & to) const
{
  ReedsSheppPath best;
  double best_len = std::numeric_limits<double>::infinity();
  for (const auto & p : candidates(from, to)) {
    const double l = p.normalizedLength();
    if (l < best_len) {
      best_len = l;
      best = p;
    }
  }
  return best;
}

double ReedsShepp::distance(const Pose2 & from, const Pose2 & to) const
{
  const auto p = shortest(from, to);
  return p.valid() ? rho_ * p.normalizedLength() : std::numeric_limits<double>::infinity();
}

std::vector<RSSample> ReedsShepp::sample(
  const Pose2 & from, const ReedsSheppPath & path, double step) const
{
  if (!(step > 0.0)) {
    throw std::invalid_argument("ReedsShepp::sample: step must be > 0");
  }
  std::vector<RSSample> out;
  if (!path.valid()) {
    return out;
  }
  // Integrate in the normalised local frame (start at origin, heading 0), then map to world.
  const double c0 = std::cos(from.yaw), s0 = std::sin(from.yaw);
  auto toWorld = [&](double lx, double ly, double lphi) {
      return Pose2{from.x + rho_ * (c0 * lx - s0 * ly), from.y + rho_ * (s0 * lx + c0 * ly),
        normalizeAngle(from.yaw + lphi)};
    };

  double x = 0.0, y = 0.0, phi = 0.0, s_travelled = 0.0;
  const double nstep = step / rho_;
  out.push_back(RSSample{from, 1, 0.0, 0.0});

  for (int i = 0; i < 5; ++i) {
    const RSSegment type = path.types[i];
    const double len = path.lengths[i];
    if (type == RSSegment::None || std::abs(len) < 1e-12) {
      continue;
    }
    const int dir = len >= 0.0 ? 1 : -1;
    const double kappa = type == RSSegment::Left ? 1.0 / rho_ :
      (type == RSSegment::Right ? -1.0 / rho_ : 0.0);
    const int n = std::max(1, static_cast<int>(std::ceil(std::abs(len) / nstep - 1e-9)));
    const double x0 = x, y0 = y, phi0 = phi;
    for (int k = 1; k <= n; ++k) {
      const double v = len * k / n;  // signed normalised distance into this segment
      double px, py, pphi;
      switch (type) {
        case RSSegment::Left:
          px = x0 + std::sin(phi0 + v) - std::sin(phi0);
          py = y0 - std::cos(phi0 + v) + std::cos(phi0);
          pphi = phi0 + v;
          break;
        case RSSegment::Right:
          px = x0 - std::sin(phi0 - v) + std::sin(phi0);
          py = y0 + std::cos(phi0 - v) - std::cos(phi0);
          pphi = phi0 - v;
          break;
        default:
          px = x0 + v * std::cos(phi0);
          py = y0 + v * std::sin(phi0);
          pphi = phi0;
          break;
      }
      out.push_back(RSSample{toWorld(px, py, pphi), dir, kappa,
          s_travelled + rho_ * std::abs(v)});
      if (k == n) {
        x = px;
        y = py;
        phi = pphi;
      }
    }
    s_travelled += rho_ * std::abs(len);
  }
  return out;
}

}  // namespace av_core
