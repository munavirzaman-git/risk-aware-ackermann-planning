#include "av_core/occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace av_core
{

OccupancyGrid::OccupancyGrid(int width, int height, double resolution, double origin_x,
  double origin_y)
: width_(width), height_(height), res_(resolution), ox_(origin_x), oy_(origin_y)
{
  if (width <= 0 || height <= 0 || !(resolution > 0.0)) {
    throw std::invalid_argument("OccupancyGrid: width, height and resolution must be > 0");
  }
  cells_.assign(static_cast<std::size_t>(width) * height, 0);
}

bool OccupancyGrid::worldToCell(double x, double y, int & ix, int & iy) const
{
  const double fx = (x - ox_) / res_, fy = (y - oy_) / res_;
  if (fx < 0.0 || fy < 0.0) {
    return false;
  }
  ix = static_cast<int>(fx);
  iy = static_cast<int>(fy);
  return ix < width_ && iy < height_;
}

Eigen::Vector2d OccupancyGrid::cellCenter(int ix, int iy) const
{
  return {ox_ + (ix + 0.5) * res_, oy_ + (iy + 0.5) * res_};
}

void OccupancyGrid::addBox(const OrientedBox & box)
{
  double xmin = std::numeric_limits<double>::infinity(), ymin = xmin;
  double xmax = -xmin, ymax = -xmin;
  for (const auto & c : box.corners()) {
    xmin = std::min(xmin, c.x());
    xmax = std::max(xmax, c.x());
    ymin = std::min(ymin, c.y());
    ymax = std::max(ymax, c.y());
  }
  const int ix0 = std::max(0, static_cast<int>(std::floor((xmin - ox_) / res_)));
  const int iy0 = std::max(0, static_cast<int>(std::floor((ymin - oy_) / res_)));
  const int ix1 = std::min(width_ - 1, static_cast<int>(std::floor((xmax - ox_) / res_)));
  const int iy1 = std::min(height_ - 1, static_cast<int>(std::floor((ymax - oy_) / res_)));
  OrientedBox cell;
  cell.half_length = 0.5 * res_;
  cell.half_width = 0.5 * res_;
  for (int iy = iy0; iy <= iy1; ++iy) {
    for (int ix = ix0; ix <= ix1; ++ix) {
      cell.center = cellCenter(ix, iy);
      if (intersects(cell, box)) {
        setOccupied(ix, iy);
      }
    }
  }
}

namespace
{
// 1D squared distance transform of f (Felzenszwalb & Huttenlocher), in cell units.
void edt1d(const std::vector<double> & f, std::vector<double> & d, std::vector<int> & v,
  std::vector<double> & z)
{
  const int n = static_cast<int>(f.size());
  const double inf = std::numeric_limits<double>::infinity();
  int k = 0;
  v[0] = 0;
  z[0] = -inf;
  z[1] = inf;
  for (int q = 1; q < n; ++q) {
    if (f[q] == inf) {
      continue;
    }
    while (true) {
      if (f[v[k]] == inf) {   // only reachable when every earlier f was inf
        v[k] = q;
        z[k] = -inf;
        z[k + 1] = inf;
        break;
      }
      const double s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0 * q - 2.0 * v[k]);
      if (s <= z[k]) {
        if (k == 0) {
          v[0] = q;
          z[0] = -inf;
          z[1] = inf;
          break;
        }
        --k;
        continue;
      }
      ++k;
      v[k] = q;
      z[k] = s;
      z[k + 1] = inf;
      break;
    }
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {
      ++k;
    }
    const double dq = q - v[k];
    d[q] = (f[v[k]] == inf) ? inf : dq * dq + f[v[k]];
  }
}
}  // namespace

DistanceMap::DistanceMap(const OccupancyGrid & grid)
: grid_(grid)
{
  const int w = grid.width(), h = grid.height();
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> sq(static_cast<std::size_t>(w) * h);
  for (int iy = 0; iy < h; ++iy) {
    for (int ix = 0; ix < w; ++ix) {
      sq[iy * w + ix] = grid.occupied(ix, iy) ? 0.0 : inf;
    }
  }
  const int n = std::max(w, h);
  std::vector<double> f(n), d(n), z(n + 1);
  std::vector<int> v(n);
  // columns
  f.resize(h); d.resize(h);
  for (int ix = 0; ix < w; ++ix) {
    for (int iy = 0; iy < h; ++iy) {f[iy] = sq[iy * w + ix];}
    edt1d(f, d, v, z);
    for (int iy = 0; iy < h; ++iy) {sq[iy * w + ix] = d[iy];}
  }
  // rows
  f.resize(w); d.resize(w);
  for (int iy = 0; iy < h; ++iy) {
    for (int ix = 0; ix < w; ++ix) {f[ix] = sq[iy * w + ix];}
    edt1d(f, d, v, z);
    for (int ix = 0; ix < w; ++ix) {sq[iy * w + ix] = d[ix];}
  }
  dist_.resize(sq.size());
  for (std::size_t i = 0; i < sq.size(); ++i) {
    dist_[i] = sq[i] == inf ? inf : std::sqrt(sq[i]) * grid.resolution();
  }
}

double DistanceMap::distanceAt(double x, double y) const
{
  int ix, iy;
  if (!grid_.worldToCell(x, y, ix, iy)) {
    return 0.0;
  }
  return cellDistance(ix, iy);
}

double DistanceMap::interpolatedDistance(double x, double y, double cap) const
{
  const double res = grid_.resolution();
  const double fx = (x - grid_.originX()) / res - 0.5, fy = (y - grid_.originY()) / res - 0.5;
  if (fx < -0.5 || fy < -0.5 || fx > grid_.width() - 0.5 || fy > grid_.height() - 0.5) {
    return 0.0;
  }
  const int ix = std::clamp(static_cast<int>(std::floor(fx)), 0, grid_.width() - 2);
  const int iy = std::clamp(static_cast<int>(std::floor(fy)), 0, grid_.height() - 2);
  const double tx = std::clamp(fx - ix, 0.0, 1.0), ty = std::clamp(fy - iy, 0.0, 1.0);
  auto v = [&](int cx, int cy) {return std::min(cap, cellDistance(cx, cy));};
  return (1 - tx) * (1 - ty) * v(ix, iy) + tx * (1 - ty) * v(ix + 1, iy) +
         (1 - tx) * ty * v(ix, iy + 1) + tx * ty * v(ix + 1, iy + 1);
}

}  // namespace av_core
