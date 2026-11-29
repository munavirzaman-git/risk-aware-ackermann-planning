#include "av_core/cubic_spline.hpp"

#include <algorithm>
#include <stdexcept>

namespace av_core
{

CubicSpline1D::CubicSpline1D(const std::vector<double> & t, const std::vector<double> & y)
: t_(t), y_(y)
{
  const std::size_t n = t.size();
  if (n < 2 || y.size() != n) {
    throw std::invalid_argument("CubicSpline1D: need >= 2 points and equal-length t, y");
  }
  for (std::size_t i = 1; i < n; ++i) {
    if (!(t[i] > t[i - 1])) {
      throw std::invalid_argument("CubicSpline1D: t must be strictly increasing");
    }
  }
  m_.assign(n, 0.0);
  if (n == 2) {
    return;  // straight segment
  }
  // Tridiagonal system for interior second derivatives (natural end conditions: m0 = mn = 0).
  std::vector<double> a(n, 0.0), b(n, 0.0), c(n, 0.0), r(n, 0.0);
  for (std::size_t i = 1; i + 1 < n; ++i) {
    const double h0 = t[i] - t[i - 1], h1 = t[i + 1] - t[i];
    a[i] = h0;
    b[i] = 2.0 * (h0 + h1);
    c[i] = h1;
    r[i] = 6.0 * ((y[i + 1] - y[i]) / h1 - (y[i] - y[i - 1]) / h0);
  }
  // Thomas algorithm on rows 1..n-2
  for (std::size_t i = 2; i + 1 < n; ++i) {
    const double w = a[i] / b[i - 1];
    b[i] -= w * c[i - 1];
    r[i] -= w * r[i - 1];
  }
  for (std::size_t i = n - 2; i >= 1; --i) {
    m_[i] = (r[i] - (i + 2 < n ? c[i] * m_[i + 1] : 0.0)) / b[i];
    if (i == 1) {
      break;
    }
  }
}

std::size_t CubicSpline1D::segment(double t) const
{
  if (t <= t_.front()) {
    return 0;
  }
  if (t >= t_.back()) {
    return t_.size() - 2;
  }
  const auto it = std::upper_bound(t_.begin(), t_.end(), t);
  return static_cast<std::size_t>(it - t_.begin()) - 1;
}

double CubicSpline1D::value(double t) const
{
  t = std::clamp(t, t_.front(), t_.back());
  const std::size_t i = segment(t);
  const double h = t_[i + 1] - t_[i];
  const double A = (t_[i + 1] - t) / h, B = (t - t_[i]) / h;
  return A * y_[i] + B * y_[i + 1] + ((A * A * A - A) * m_[i] + (B * B * B - B) * m_[i + 1]) * h * h / 6.0;
}

double CubicSpline1D::d1(double t) const
{
  t = std::clamp(t, t_.front(), t_.back());
  const std::size_t i = segment(t);
  const double h = t_[i + 1] - t_[i];
  const double A = (t_[i + 1] - t) / h, B = (t - t_[i]) / h;
  return (y_[i + 1] - y_[i]) / h - (3.0 * A * A - 1.0) / 6.0 * h * m_[i] +
         (3.0 * B * B - 1.0) / 6.0 * h * m_[i + 1];
}

double CubicSpline1D::d2(double t) const
{
  t = std::clamp(t, t_.front(), t_.back());
  const std::size_t i = segment(t);
  const double h = t_[i + 1] - t_[i];
  const double A = (t_[i + 1] - t) / h, B = (t - t_[i]) / h;
  return A * m_[i] + B * m_[i + 1];
}

double CubicSpline1D::d3(double t) const
{
  t = std::clamp(t, t_.front(), t_.back());
  const std::size_t i = segment(t);
  return (m_[i + 1] - m_[i]) / (t_[i + 1] - t_[i]);
}

}  // namespace av_core
