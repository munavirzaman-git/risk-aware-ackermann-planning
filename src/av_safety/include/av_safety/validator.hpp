#pragma once

#include <string>
#include <vector>

namespace av_safety
{

// Phase 9: an INDEPENDENT safety validator. It checks the planner's output with its own, deliberately
// simple code (no planner, prediction or collision code is shared), so a bug in the planner cannot hide
// in the checker too. It is meant to catch gross failures (frozen planner, corrupted plan, lost or jumping
// localization, lost perception, impossible dynamics), not to redo risk-aware planning: any veto leads to
// an immediate safe stop (safe_stop.hpp).

// --- geometry ---------------------------------------------------------------------------------

struct Vec2 {double x{0.0}, y{0.0};};

// Oriented rectangle: centre, heading, half-length (along heading), half-width.
struct Box
{
  Vec2 c;
  double yaw{0.0}, hl{0.0}, hw{0.0};
};

// Separating-axis test for two oriented rectangles (touching counts as overlap).
bool overlap(const Box & a, const Box & b);

// --- inputs -----------------------------------------------------------------------------------

struct PlanPoint
{
  double t{0.0};      // [s] since the plan's stamp
  double x{0.0}, y{0.0}, yaw{0.0};   // rear axle
  double v{0.0}, a{0.0}, kappa{0.0};
};

struct Vehicle
{
  double length{4.62}, width{1.82}, rear_overhang{0.90}, wheelbase{2.865};
  double max_speed{15.0}, max_accel{2.5}, max_decel{6.0}, max_steer{0.55}, max_lat_accel{4.0};
  double max_jerk{30.0};   // the planner's emergency stop uses 30 m/s^3
};

// Rear-axle pose -> footprint box.
Box footprint(const Vehicle & veh, double x, double y, double yaw, double inflate = 0.0);

struct Object
{
  double x{0.0}, y{0.0}, yaw{0.0};   // box centre
  double vx{0.0}, vy{0.0};           // world frame
  double length{4.5}, width{1.8};
};

// Road as a centre line with constant lateral bounds (left > 0 > right). The validator only needs to know
// where drivable space ends; it projects with its own code.
struct RoadPoint {double x{0.0}, y{0.0};};
struct Road
{
  std::vector<RoadPoint> centre;
  double left{3.5}, right{-3.5};   // [m] lateral limits of drivable space, relative to the centre line
  bool valid() const {return centre.size() >= 2;}
};

// Signed lateral offset of (x, y) from the centre line (left positive), and whether the projection falls
// within the polyline (not beyond its ends).
// With `hint` (the segment index of a nearby earlier projection, updated on return), only segments within
// `window` of it are searched: the road check projects ~4 corners x ~60 plan points, and a full search over
// a 600-segment road cost ~2 ms per validation in Gazebo (Phase 9 M3). Assumes the road does not come back
// within `window` segments of itself near the plan.
struct RoadProjection {double offset{0.0}; bool inside{false}; std::size_t segment{0};};
RoadProjection projectOnRoad(const Road & road, double x, double y, const std::size_t * hint = nullptr,
  std::size_t window = 150);

struct Input
{
  double now{0.0};
  // plan
  std::vector<PlanPoint> plan;
  double plan_stamp{0.0};
  double plan_valid_for{0.0};   // [s] as published by the planner
  // ego (localization)
  double ego_x{0.0}, ego_y{0.0}, ego_yaw{0.0}, ego_v{0.0};
  double loc_stamp{0.0};
  // perception
  std::vector<Object> objects;
  double objects_stamp{0.0};
  bool have_perception{true};   // false: no perception in this configuration (road scenarios); its age is
                                // then not checked, but `objects` (e.g. map obstacles) still are
  Road road;
};

// --- configuration ----------------------------------------------------------------------------

struct Config
{
  Vehicle vehicle;
  // freshness [s]
  double plan_age_margin{0.3};     // plan age must be <= plan_valid_for + margin
  double loc_max_age{0.2};
  double perception_max_age{0.5};
  // consistency: plan at the current time vs the measured pose (the planner itself resets at 0.5 m /
  // 0.1 rad, so these are beyond normal operation)
  double start_max_dist{1.0};
  double start_max_yaw{0.25};
  // dynamic limits: tolerances on top of the vehicle limits
  double tol_speed{0.5}, tol_accel{0.5}, tol_lat_accel{0.5}, tol_jerk{5.0};
  double tol_curvature{0.02};
  // road
  double road_margin{0.0};   // footprint corners must stay this far inside the bounds
  // collision: constant-velocity objects; the footprint is inflated by margin0, plus growth * t for
  // MOVING objects (a stand-in for prediction uncertainty; a static obstacle's position does not grow
  // uncertain). The margins must stay below the planner's own design clearances (static: 0.3 m on a
  // 0.1 m grid; moving, risk-aware: floor 0.1 m + kappa * sigma), or clean plans are vetoed: the validator
  // looks for plans INTO objects, it does not re-impose the planner's clearance.
  double horizon{3.0};
  double collision_dt{0.1};
  double margin0{0.1};
  double margin_growth{0.1};   // [m/s], moving objects only
  double static_speed{0.1};    // [m/s] objects slower than this count as static
};

// --- verdict ----------------------------------------------------------------------------------

enum class Check {None, Freshness, Consistency, Limits, Road, Collision};

struct Verdict
{
  bool ok{true};
  Check check{Check::None};
  std::string reason;   // human-readable, with the numbers that failed
  double t{0.0};        // plan time of the violation (where applicable)
};

const char * name(Check c);

// The five checks, in this order; the first failure is returned.
Verdict checkFreshness(const Input & in, const Config & cfg);
Verdict checkConsistency(const Input & in, const Config & cfg);
Verdict checkLimits(const Input & in, const Config & cfg);
Verdict checkRoad(const Input & in, const Config & cfg);
Verdict checkCollision(const Input & in, const Config & cfg);
Verdict validate(const Input & in, const Config & cfg);

// Plan state at plan time tau (linear interpolation, yaw by the shortest angle; held at the ends).
PlanPoint samplePlan(const std::vector<PlanPoint> & plan, double tau);

}  // namespace av_safety
