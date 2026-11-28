#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "av_core/footprint.hpp"

namespace av_core
{

// 2D occupancy grid. Cell (ix, iy) covers [ox + ix*res, ox + (ix+1)*res) x [oy + iy*res, ...).
// Row-major storage, index = iy * width + ix (same layout as nav_msgs/OccupancyGrid).
class OccupancyGrid
{
public:
  OccupancyGrid(int width, int height, double resolution, double origin_x, double origin_y);

  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return res_;}
  double originX() const {return ox_;}
  double originY() const {return oy_;}

  bool inBounds(int ix, int iy) const {return ix >= 0 && iy >= 0 && ix < width_ && iy < height_;}
  bool occupied(int ix, int iy) const {return cells_[index(ix, iy)] != 0;}
  void setOccupied(int ix, int iy, bool occ = true) {cells_[index(ix, iy)] = occ ? 1 : 0;}
  // false if (x, y) lies outside the grid
  bool worldToCell(double x, double y, int & ix, int & iy) const;
  Eigen::Vector2d cellCenter(int ix, int iy) const;

  // Marks every cell that intersects the box (conservative rasterisation, exact SAT per cell).
  void addBox(const OrientedBox & box);
  const std::vector<std::uint8_t> & data() const {return cells_;}

private:
  int index(int ix, int iy) const {return iy * width_ + ix;}
  int width_, height_;
  double res_, ox_, oy_;
  std::vector<std::uint8_t> cells_;
};

// Exact Euclidean distance transform (Felzenszwalb & Huttenlocher, 2012): for every cell,
// the distance [m] from its centre to the centre of the nearest occupied cell.
// Grids without occupied cells give +infinity everywhere.
class DistanceMap
{
public:
  explicit DistanceMap(const OccupancyGrid & grid);

  const OccupancyGrid & grid() const {return grid_;}
  double cellDistance(int ix, int iy) const {return dist_[iy * grid_.width() + ix];}
  // Distance stored for the cell containing (x, y); 0 outside the grid.
  double distanceAt(double x, double y) const;
  // Bilinear interpolation between cell centres (continuous, for gradient-based optimisation).
  // Infinite cell values are capped at `cap`. Outside the grid returns 0.
  double interpolatedDistance(double x, double y, double cap = 1e3) const;

private:
  OccupancyGrid grid_;
  std::vector<double> dist_;
};

}  // namespace av_core
