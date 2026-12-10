// ROS 2 wrapper around the Frenet planner (10 Hz). Header-only so that executables in other packages
// (e.g. av_trajectory_optimization's refined_local_planner_node) can add a post-processing step
// without this package depending on them.
//
// Road, lanes and obstacles come from the road.* parameters (the road scenario file, which the
// launch file also turns into the Gazebo world). Replanning starts from the previous plan's state at
// the current time; it resets to the measured pose if that deviates by more than reset_lateral /
// reset_heading (the policy validated in milestone 3). If planning fails, a braking trajectory along
// the last good path is published instead (minimal fail-safe; the full safe-stop logic is Phase 9).
//
//   sub  /localization/odom              nav_msgs/Odometry
//   sub  /perception/predicted_objects   av_interfaces/PredictedObjects (moving traffic, optional)
//   pub  /local_planning/trajectory      av_interfaces/Trajectory
//   pub  /local_planning/candidates      visualization_msgs/MarkerArray (best feasible + chosen)
//   pub  /local_planning/road            visualization_msgs/MarkerArray (lanes, obstacles; latched)

#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "av_core/kinematic_bicycle.hpp"
#include "av_core/vehicle_params.hpp"
#include "av_interfaces/msg/predicted_objects.hpp"
#include "av_interfaces/msg/trajectory.hpp"
#include "av_local_planning/fallback.hpp"
#include "av_local_planning/frenet_planner.hpp"
#include "av_local_planning/road.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace av_local_planning
{

namespace detail
{
inline double quatToYaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
inline geometry_msgs::msg::Quaternion yawToQuat(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}
}  // namespace detail

class LocalPlannerNode : public rclcpp::Node
{
public:
  // Optional post-processing of the chosen candidate (e.g. trajectory refinement, see
  // av_trajectory_optimization's refined_local_planner_node). The callee must validate what it
  // returns; returning true publishes `out` (source "frenet_refined") instead of the candidate.
  using PostProcess = std::function<bool(const PlanRecord &, std::vector<TrajPoint> &)>;
  void setPostProcess(PostProcess f) {post_process_ = std::move(f);}

  LocalPlannerNode()
  : Node("local_planner")
  {
    frame_ = declare_parameter("frame_id", std::string("map"));
    loadVehicle();
    loadRoad();
    cfg_.max_lat_accel = declare_parameter("planner.max_lat_accel", cfg_.max_lat_accel);
    // Phase 7: margin policy, geometry, planned emergency stop, calibration (defaults = Phase 5).
    const std::string policy = declare_parameter("planner.margin_policy", std::string("nominal"));
    cfg_.margin_policy = policy == "worstcase" ? MarginPolicy::WorstCase :
      (policy == "risk_aware" ? MarginPolicy::RiskAware : MarginPolicy::Nominal);
    cfg_.dynamic_geometry = declare_parameter("planner.dynamic_geometry", std::string("circles")) == "boxes" ?
      DynamicGeometry::Boxes : DynamicGeometry::Circles;
    cfg_.emergency_stop = declare_parameter("planner.emergency_stop", cfg_.emergency_stop);
    cfg_.risk_eps = declare_parameter("planner.risk_eps", cfg_.risk_eps);
    cfg_.max_plan_jerk = declare_parameter("planner.max_plan_jerk", cfg_.max_plan_jerk);   // 0 = off
    {
      const std::vector<double> none;
      const auto ch = declare_parameter("risk.calibration.horizons", none);
      const auto sl = declare_parameter("risk.calibration.steady_lon", none);
      const auto st = declare_parameter("risk.calibration.steady_lat", none);
      const auto ml = declare_parameter("risk.calibration.maneuver_lon", none);
      const auto mt = declare_parameter("risk.calibration.maneuver_lat", none);
      const auto cap = declare_parameter("risk.calibration.lat_cap", none);
      if (!ch.empty()) {
        cfg_.calibration = std::make_shared<const av_risk::ManeuverCalibration>(
          av_risk::ManeuverCalibration::fromScales(ch, sl, st, ml, mt, cap));
      }
    }
    if (cfg_.margin_policy == MarginPolicy::RiskAware && !cfg_.calibration) {
      RCLCPP_WARN(get_logger(), "risk_aware without risk.calibration.*: using the RAW predicted covariance");
    }
    RCLCPP_INFO(get_logger(), "margins: %s, geometry %s, emergency stop %s, calibration %s", policy.c_str(),
      cfg_.dynamic_geometry == DynamicGeometry::Boxes ? "boxes" : "circles", cfg_.emergency_stop ? "on" : "off",
      cfg_.calibration ? "loaded" : "none");
    reset_lat_ = declare_parameter("reset_lateral", 0.5);
    reset_head_ = declare_parameter("reset_heading", 0.1);
    valid_for_ = declare_parameter("trajectory_valid_for", 0.5);
    fallback_decel_ = declare_parameter("fallback_decel", 4.0);
    const double rate = declare_parameter("rate_hz", 10.0);

    planner_ = std::make_unique<FrenetPlanner>(vp_, *road_, cfg_);
    grid_ = std::make_unique<av_core::OccupancyGrid>(buildRoadGrid(*road_, obstacles_));
    map_ = std::make_unique<av_core::DistanceMap>(*grid_);

    traj_pub_ = create_publisher<av_interfaces::msg::Trajectory>("/local_planning/trajectory", 10);
    cand_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/local_planning/candidates", 10);
    road_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/local_planning/road", rclcpp::QoS(1).transient_local().reliable());
    pred_sub_ = create_subscription<av_interfaces::msg::PredictedObjects>(
      "/perception/predicted_objects", rclcpp::QoS(10),
      [this](av_interfaces::msg::PredictedObjects::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mutex_);
        preds_ = *m;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odom", rclcpp::QoS(10),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mutex_);
        odom_ = *m;
      });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate),
        [this]() {onTimer();});
    publishRoad();
    RCLCPP_INFO(get_logger(), "local_planner: road '%s', %d lanes, %.0f m, %zu obstacles, target %.1f m/s",
      road_name_.c_str(), road_->lanes, road_->ref.length(), obstacles_.size(), target_speed_);
  }

private:
  void loadVehicle()
  {
    vp_.wheelbase = declare_parameter("vehicle.wheelbase", vp_.wheelbase);
    vp_.track_width = declare_parameter("vehicle.track_width", vp_.track_width);
    vp_.length = declare_parameter("vehicle.length", vp_.length);
    vp_.width = declare_parameter("vehicle.width", vp_.width);
    vp_.rear_overhang = declare_parameter("vehicle.rear_overhang", vp_.rear_overhang);
    vp_.max_steer = declare_parameter("vehicle.max_steer", vp_.max_steer);
    vp_.max_steer_rate = declare_parameter("vehicle.max_steer_rate", vp_.max_steer_rate);
    vp_.max_speed = declare_parameter("vehicle.max_speed", vp_.max_speed);
    vp_.max_reverse_speed = declare_parameter("vehicle.max_reverse_speed", vp_.max_reverse_speed);
    vp_.max_accel = declare_parameter("vehicle.max_accel", vp_.max_accel);
    vp_.max_decel = declare_parameter("vehicle.max_decel", vp_.max_decel);
    vp_.max_lat_accel = declare_parameter("vehicle.max_lat_accel", vp_.max_lat_accel);
    vp_.validate();
  }

  void loadRoad()
  {
    const std::vector<double> empty;
    road_name_ = declare_parameter("road.name", std::string("unnamed"));
    const int lanes = static_cast<int>(declare_parameter("road.lanes", 2));
    const double lw = declare_parameter("road.lane_width", 3.5);
    target_speed_ = declare_parameter("road.target_speed", 10.0);
    preferred_lane_ = static_cast<int>(declare_parameter("road.preferred_lane", 0));
    const auto x = declare_parameter("road.x", empty);
    const auto y = declare_parameter("road.y", empty);
    if (x.size() < 2 || x.size() != y.size()) {
      throw std::invalid_argument("road.x / road.y must have equal length >= 2 (road scenario file)");
    }
    std::vector<Eigen::Vector2d> wp;
    for (std::size_t i = 0; i < x.size(); ++i) {
      wp.emplace_back(x[i], y[i]);
    }
    road_ = std::make_unique<Road>(Road{av_core::ReferencePath(wp), lanes, lw});
    const auto ox = declare_parameter("road.obstacles.x", empty);
    const auto oy = declare_parameter("road.obstacles.y", empty);
    const auto oyaw = declare_parameter("road.obstacles.yaw", empty);
    const auto ol = declare_parameter("road.obstacles.length", empty);
    const auto ow = declare_parameter("road.obstacles.width", empty);
    heights_ = declare_parameter("road.obstacles.height", empty);
    for (std::size_t i = 0; i < ox.size() && i < oy.size() && i < oyaw.size() && i < ol.size() && i < ow.size(); ++i) {
      av_core::OrientedBox b;
      b.center = {ox[i], oy[i]};
      b.yaw = oyaw[i];
      b.half_length = 0.5 * ol[i];
      b.half_width = 0.5 * ow[i];
      obstacles_.push_back(b);
    }
  }

  // Previous plan's state at time tau after its start (linear interpolation).
  std::optional<TrajPoint> previousAt(double tau) const
  {
    if (prev_.size() < 2 || tau < 0.0) {
      return std::nullopt;
    }
    const double dt = cfg_.dt;
    const std::size_t i = static_cast<std::size_t>(tau / dt);
    if (i + 1 >= prev_.size()) {
      return std::nullopt;
    }
    const double w = tau / dt - i;
    const TrajPoint & a = prev_[i];
    const TrajPoint & b = prev_[i + 1];
    TrajPoint p = a;
    p.x = a.x + w * (b.x - a.x);
    p.y = a.y + w * (b.y - a.y);
    p.yaw = av_core::normalizeAngle(a.yaw + w * av_core::normalizeAngle(b.yaw - a.yaw));
    p.v = a.v + w * (b.v - a.v);
    p.a = a.a + w * (b.a - a.a);
    p.kappa = a.kappa + w * (b.kappa - a.kappa);
    return p;
  }

  void onTimer()
  {
    nav_msgs::msg::Odometry odom;
    std::optional<av_interfaces::msg::PredictedObjects> preds;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (!odom_) {
        return;
      }
      odom = *odom_;
      preds = preds_;
    }
    const rclcpp::Time now = this->now();
    // Moving obstacles: re-base each prediction to the plan's start time (drop what is already past).
    std::vector<DynamicObstacle> dynamic;
    if (preds) {
      const double age = (now - rclcpp::Time(preds->header.stamp, RCL_ROS_TIME)).seconds();
      if (age > 1.0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "predictions are %.2f s old", age);
      }
      const std::size_t k0 = static_cast<std::size_t>(std::max(0.0, std::round(age / cfg_.dt)));
      for (const auto & o : preds->objects) {
        if (o.states.size() <= k0) {
          continue;
        }
        DynamicObstacle d;
        d.id = static_cast<int>(o.id);
        d.evidence.lon = o.maneuver_lon;
        d.evidence.lat = o.maneuver_lat;
        d.length = o.length;
        d.width = o.width;
        for (std::size_t i = k0; i < o.states.size(); ++i) {
          const auto & st = o.states[i];
          av_prediction::PredictedState ps;
          ps.t = st.t - k0 * cfg_.dt;
          ps.pos = Eigen::Vector2d(st.x, st.y);
          ps.vel = Eigen::Vector2d(st.vx, st.vy);
          ps.yaw = st.yaw;
          ps.cov << st.position_covariance[0], st.position_covariance[1],
            st.position_covariance[1], st.position_covariance[2];
          d.pred.push_back(ps);
        }
        dynamic.push_back(std::move(d));
      }
    }
    av_core::CartesianState meas;
    meas.x = odom.pose.pose.position.x;
    meas.y = odom.pose.pose.position.y;
    meas.theta = detail::quatToYaw(odom.pose.pose.orientation);
    meas.v = std::max(0.0, odom.twist.twist.linear.x);
    meas.kappa = meas.v > 0.5 ? odom.twist.twist.angular.z / meas.v : 0.0;
    meas.a = 0.0;

    av_core::CartesianState start = meas;
    bool reset = true;
    if (prev_stamp_) {
      if (const auto e = previousAt((now - *prev_stamp_).seconds())) {
        const double dx = meas.x - e->x, dy = meas.y - e->y;
        const double lat = std::abs(-std::sin(e->yaw) * dx + std::cos(e->yaw) * dy);
        const double dh = std::abs(av_core::normalizeAngle(meas.theta - e->yaw));
        if (lat <= reset_lat_ && dh <= reset_head_) {
          start = av_core::CartesianState{e->x, e->y, e->yaw, e->kappa, e->v, e->a};
          reset = false;
        }
      }
    }
    if (reset && prev_stamp_) {
      ++resets_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "replanning from the measured state (reset #%d)", resets_);
    }

    const auto r = planner_->plan(start, *map_, obstacles_, target_speed_, preferred_lane_, prev_d1_, dynamic);
    if (r.success && r.degraded) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "degraded: safe distance not achievable");
    }
    if (r.success) {
      prev_ = r.best.points;
      std::string source = "frenet";
      if (post_process_) {
        const PlanRecord rec{now.seconds(), &r.best, &dynamic, &obstacles_, r.degraded, planner_.get(),
          map_.get(), start};
        std::vector<TrajPoint> out;
        if (post_process_(rec, out)) {
          prev_ = std::move(out);
          source = "frenet_refined";
        }
      }
      prev_stamp_ = now;
      prev_d1_ = r.best.d1;
      publishTrajectory(prev_, now, r.emergency ? std::string("frenet_emergency") : source);
      publishCandidates(r);
    } else {
      ++failures_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "planning failed (%s): braking fallback",
        r.message.c_str());
      publishFallback(meas, now);
    }
  }

  // Braking along the part of the last good path ahead of the vehicle, straight beyond it
  // (fallback.hpp; Phase 9 M3 fix of the original, which reused samples already passed).
  void publishFallback(const av_core::CartesianState & meas, const rclcpp::Time & now)
  {
    publishTrajectory(fallbackBrakeTrajectory(meas, prev_, fallback_decel_, cfg_.dt), now, "fallback_brake");
    // The vehicle now brakes away from the last plan's timing: the next successful plan must start from
    // the MEASURED state. The start-from-plan test above checks only lateral offset and heading, so
    // without this the planner restarted from where the old plan said the car would be (up to ~1 m
    // ahead of the braking car: Phase 9 M3c, vetoed by the validator's consistency check).
    // prev_ itself is kept: further fallbacks still brake along its path.
    if (prev_stamp_) {
      prev_stamp_.reset();
      RCLCPP_WARN(get_logger(), "fallback: the next plan starts from the measured state");
    }
  }

  void publishTrajectory(const std::vector<TrajPoint> & pts, const rclcpp::Time & stamp, const std::string & src)
  {
    av_interfaces::msg::Trajectory m;
    m.header.stamp = stamp;
    m.header.frame_id = frame_;
    m.valid_for = rclcpp::Duration::from_seconds(valid_for_);
    m.plan_id = ++plan_id_;
    m.source = src;
    double s = 0.0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
      const auto & p = pts[i];
      if (i > 0) {
        s += std::hypot(p.x - pts[i - 1].x, p.y - pts[i - 1].y);
      }
      av_interfaces::msg::TrajectoryPoint q;
      q.t = p.t;
      q.s = s;
      q.x = p.x;
      q.y = p.y;
      q.yaw = p.yaw;
      q.v = p.v;
      q.a = p.a;
      q.curvature = p.kappa;
      q.steer = std::atan(vp_.wheelbase * p.kappa);
      q.steer_rate = i > 0 && p.t > pts[i - 1].t ?
        (q.steer - std::atan(vp_.wheelbase * pts[i - 1].kappa)) / (p.t - pts[i - 1].t) : 0.0;
      m.points.push_back(q);
    }
    traj_pub_->publish(m);
  }

  void publishCandidates(const FrenetPlanResult & r)
  {
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(clear);
    std::vector<const Candidate *> feasible;
    for (const auto & c : r.candidates) {
      if (c.kinematic_ok) {
        feasible.push_back(&c);
      }
    }
    std::sort(feasible.begin(), feasible.end(), [](auto a, auto b) {return a->cost < b->cost;});
    if (feasible.size() > 40) {
      feasible.resize(40);
    }
    int id = 0;
    auto line = [&](const Candidate & c, float r_, float g_, float b_, float a_, double w) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = frame_;
        m.header.stamp = now();
        m.ns = "candidates";
        m.id = id++;
        m.type = visualization_msgs::msg::Marker::LINE_STRIP;
        m.scale.x = w;
        m.color.r = r_;
        m.color.g = g_;
        m.color.b = b_;
        m.color.a = a_;
        m.pose.orientation.w = 1.0;
        for (std::size_t i = 0; i < c.points.size(); i += 2) {
          geometry_msgs::msg::Point p;
          p.x = c.points[i].x;
          p.y = c.points[i].y;
          p.z = 0.05;
          m.points.push_back(p);
        }
        ma.markers.push_back(m);
      };
    for (const auto * c : feasible) {
      line(*c, 0.6f, 0.6f, 0.6f, 0.35f, 0.04);
    }
    line(r.best, 0.1f, 0.9f, 0.2f, 1.0f, 0.15);
    cand_pub_->publish(ma);
  }

  void publishRoad()
  {
    visualization_msgs::msg::MarkerArray ma;
    int id = 0;
    auto lineAt = [&](double d, float w) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = frame_;
        m.ns = "lanes";
        m.id = id++;
        m.type = visualization_msgs::msg::Marker::LINE_STRIP;
        m.scale.x = w;
        m.color.r = m.color.g = m.color.b = 0.9f;
        m.color.a = 0.8f;
        m.pose.orientation.w = 1.0;
        for (double s = 0.0; s <= road_->ref.length(); s += 2.0) {
          const auto r = road_->ref.at(s);
          geometry_msgs::msg::Point p;
          p.x = r.x - std::sin(r.theta) * d;
          p.y = r.y + std::cos(r.theta) * d;
          p.z = 0.02;
          m.points.push_back(p);
        }
        ma.markers.push_back(m);
      };
    lineAt(road_->rightEdge(), 0.15f);
    lineAt(road_->leftEdge(), 0.15f);
    for (int i = 1; i < road_->lanes; ++i) {
      lineAt(road_->laneCenter(i) - 0.5 * road_->lane_width, 0.06f);
    }
    for (std::size_t i = 0; i < obstacles_.size(); ++i) {
      const auto & b = obstacles_[i];
      const double h = i < heights_.size() ? heights_[i] : 1.5;
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame_;
      m.ns = "obstacles";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::CUBE;
      m.pose.position.x = b.center.x();
      m.pose.position.y = b.center.y();
      m.pose.position.z = 0.5 * h;
      m.pose.orientation = detail::yawToQuat(b.yaw);
      m.scale.x = 2.0 * b.half_length;
      m.scale.y = 2.0 * b.half_width;
      m.scale.z = h;
      m.color.r = 0.85f;
      m.color.g = 0.3f;
      m.color.b = 0.2f;
      m.color.a = 0.9f;
      ma.markers.push_back(m);
    }
    road_pub_->publish(ma);
  }

  std::string frame_, road_name_;
  av_core::VehicleParams vp_;
  FrenetPlannerConfig cfg_;
  std::unique_ptr<Road> road_;
  std::vector<av_core::OrientedBox> obstacles_;
  std::vector<double> heights_;
  double target_speed_{10.0};
  int preferred_lane_{0};
  double reset_lat_{0.5}, reset_head_{0.1}, valid_for_{0.5}, fallback_decel_{4.0};
  std::unique_ptr<FrenetPlanner> planner_;
  std::unique_ptr<av_core::OccupancyGrid> grid_;
  std::unique_ptr<av_core::DistanceMap> map_;
  std::mutex mutex_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  std::optional<av_interfaces::msg::PredictedObjects> preds_;
  std::vector<TrajPoint> prev_;
  std::optional<rclcpp::Time> prev_stamp_;
  double prev_d1_{std::numeric_limits<double>::quiet_NaN()};
  int resets_{0}, failures_{0};
  uint32_t plan_id_{0};

  rclcpp::Publisher<av_interfaces::msg::Trajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cand_pub_, road_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<av_interfaces::msg::PredictedObjects>::SharedPtr pred_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  PostProcess post_process_;
};

}  // namespace av_local_planning
