// ROS 2 wrapper around the Hybrid A* library.
//
// Map: built at start-up from the scenario.* parameters (the same scenario file the launch file
// turns into the Gazebo world), rasterised with av_core's conservative rasteriser.
//
// Interfaces
//   action  /plan_route                  av_interfaces/action/PlanRoute
//   sub     /goal_pose                    geometry_msgs/PoseStamped (RViz "2D Goal Pose"; plans
//                                         from the current localisation pose)
//   sub     /localization/odom            nav_msgs/Odometry (current pose, map frame)
//   pub     /planning/global_path         av_interfaces/GlobalPath (transient local)
//   pub     /planning/global_path_viz     nav_msgs/Path (transient local)
//   pub     /planning/global_path_markers visualization_msgs/MarkerArray (direction colours, cusps)
//   pub     /planning/map                 nav_msgs/OccupancyGrid (transient local)
//   pub     /planning/obstacles           visualization_msgs/MarkerArray (transient local)

#include <chrono>
#include <cstdint>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "av_core/footprint.hpp"
#include "av_core/occupancy_grid.hpp"
#include "av_core/vehicle_params.hpp"
#include "av_global_planning/hybrid_astar.hpp"
#include "av_interfaces/action/plan_route.hpp"
#include "av_interfaces/msg/global_path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace av_global_planning
{

using PlanRoute = av_interfaces::action::PlanRoute;
using GoalHandle = rclcpp_action::ServerGoalHandle<PlanRoute>;

namespace
{
geometry_msgs::msg::Quaternion yawToQuat(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

double quatToYaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

av_core::Pose2 toPose2(const geometry_msgs::msg::Pose & p)
{
  return av_core::Pose2{p.position.x, p.position.y, quatToYaw(p.orientation)};
}
}  // namespace

class GlobalPlannerNode : public rclcpp::Node
{
public:
  GlobalPlannerNode()
  : Node("global_planner")
  {
    frame_ = declare_parameter("frame_id", std::string("map"));
    vp_ = loadVehicle();
    HybridAStarConfig cfg;
    cfg.heuristic_weight = declare_parameter("planner.heuristic_weight", cfg.heuristic_weight);
    cfg.smooth = declare_parameter("planner.smooth", cfg.smooth);
    cfg.exact_collision = declare_parameter("planner.exact_collision", cfg.exact_collision);
    cfg.allow_reverse = declare_parameter("planner.allow_reverse", cfg.allow_reverse);
    cfg.time_limit = declare_parameter("planner.time_limit", cfg.time_limit);
    // < 1 keeps a steering reserve for the vehicle that drives the path (Phase 10: a path planned at
    // full lock leaves the follower no authority to correct errors; 0.9 is used when it is driven).
    cfg.kappa_scale = declare_parameter("planner.kappa_scale", cfg.kappa_scale);
    planner_ = std::make_unique<HybridAStar>(vp_, cfg);

    loadScenario();   // builds grid_, map_, obstacles_

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    path_pub_ = create_publisher<av_interfaces::msg::GlobalPath>("/planning/global_path", latched);
    viz_pub_ = create_publisher<nav_msgs::msg::Path>("/planning/global_path_viz", latched);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/planning/global_path_markers", latched);
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/planning/map", latched);
    obstacle_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/planning/obstacles", latched);
    publishMap();

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odom", rclcpp::QoS(10),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(pose_mutex_);
        current_pose_ = toPose2(m->pose.pose);
      });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", rclcpp::QoS(10),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
        const auto start = currentPose();
        if (!start) {
          RCLCPP_WARN(get_logger(), "goal received but no /localization/odom yet");
          return;
        }
        plan(*start, toPose2(m->pose));
      });

    action_server_ = rclcpp_action::create_server<PlanRoute>(
      this, "/plan_route",
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const PlanRoute::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::REJECT;},
      [this](const std::shared_ptr<GoalHandle> gh) {
        std::thread([this, gh]() {execute(gh);}).detach();
      });

    RCLCPP_INFO(get_logger(), "global_planner ready: scenario '%s', %zu obstacles, map %dx%d @ %.2f m",
      scenario_name_.c_str(), obstacles_.size(), grid_->width(), grid_->height(),
      grid_->resolution());
  }

private:
  av_core::VehicleParams loadVehicle()
  {
    av_core::VehicleParams p;
    p.wheelbase = declare_parameter("vehicle.wheelbase", p.wheelbase);
    p.track_width = declare_parameter("vehicle.track_width", p.track_width);
    p.length = declare_parameter("vehicle.length", p.length);
    p.width = declare_parameter("vehicle.width", p.width);
    p.rear_overhang = declare_parameter("vehicle.rear_overhang", p.rear_overhang);
    p.max_steer = declare_parameter("vehicle.max_steer", p.max_steer);
    p.max_steer_rate = declare_parameter("vehicle.max_steer_rate", p.max_steer_rate);
    p.max_speed = declare_parameter("vehicle.max_speed", p.max_speed);
    p.max_reverse_speed = declare_parameter("vehicle.max_reverse_speed", p.max_reverse_speed);
    p.max_accel = declare_parameter("vehicle.max_accel", p.max_accel);
    p.max_decel = declare_parameter("vehicle.max_decel", p.max_decel);
    p.max_lat_accel = declare_parameter("vehicle.max_lat_accel", p.max_lat_accel);
    p.validate();
    return p;
  }

  void loadScenario()
  {
    scenario_name_ = declare_parameter("scenario.name", std::string("unnamed"));
    const double w = declare_parameter("scenario.map.width_m", 40.0);
    const double h = declare_parameter("scenario.map.height_m", 30.0);
    const double res = declare_parameter("scenario.map.resolution", 0.1);
    const double ox = declare_parameter("scenario.map.origin_x", 0.0);
    const double oy = declare_parameter("scenario.map.origin_y", 0.0);
    const auto empty = std::vector<double>{};
    const auto x = declare_parameter("scenario.obstacles.x", empty);
    const auto y = declare_parameter("scenario.obstacles.y", empty);
    const auto yaw = declare_parameter("scenario.obstacles.yaw", empty);
    const auto len = declare_parameter("scenario.obstacles.length", empty);
    const auto wid = declare_parameter("scenario.obstacles.width", empty);
    heights_ = declare_parameter("scenario.obstacles.height", empty);
    if (y.size() != x.size() || yaw.size() != x.size() || len.size() != x.size() ||
      wid.size() != x.size())
    {
      throw std::invalid_argument("scenario.obstacles.* arrays must have equal length");
    }
    grid_ = std::make_unique<av_core::OccupancyGrid>(
      static_cast<int>(std::lround(w / res)), static_cast<int>(std::lround(h / res)), res, ox, oy);
    for (std::size_t i = 0; i < x.size(); ++i) {
      av_core::OrientedBox b;
      b.center = {x[i], y[i]};
      b.yaw = yaw[i];
      b.half_length = 0.5 * len[i];
      b.half_width = 0.5 * wid[i];
      obstacles_.push_back(b);
      grid_->addBox(b);
    }
    map_ = std::make_unique<av_core::DistanceMap>(*grid_);
  }

  std::optional<av_core::Pose2> currentPose()
  {
    std::lock_guard<std::mutex> lk(pose_mutex_);
    return current_pose_;
  }

  PlanResult plan(const av_core::Pose2 & start, const av_core::Pose2 & goal)
  {
    std::lock_guard<std::mutex> lk(plan_mutex_);
    PlanResult r = planner_->plan(*map_, start, goal);
    if (r.success) {
      RCLCPP_INFO(get_logger(),
        "planned: length %.6f m, gears %d, expansions %d, points %zu, %.1f ms "
        "(smoothing: %d segments, %d kept raw)", r.length, r.gear_switches, r.expansions,
        r.path.size(), r.time_ms, r.smoothed_segments, r.reverted_segments);
      publishPath(r);
    } else {
      RCLCPP_WARN(get_logger(), "planning failed: %s (%.1f ms)", r.message.c_str(), r.time_ms);
    }
    return r;
  }

  void execute(const std::shared_ptr<GoalHandle> gh)
  {
    const auto goal = gh->get_goal();
    auto result = std::make_shared<PlanRoute::Result>();
    std::optional<av_core::Pose2> start =
      goal->use_current_pose ? currentPose() : std::optional<av_core::Pose2>(toPose2(goal->start.pose));
    if (!start) {
      result->success = false;
      result->message = "use_current_pose requested but no /localization/odom received";
      gh->abort(result);
      return;
    }
    const PlanResult r = plan(*start, toPose2(goal->goal.pose));
    result->success = r.success;
    result->message = r.message;
    result->planning_time_ms = r.time_ms;
    result->expansions = r.expansions;
    if (r.success) {
      result->path = toMsg(r);
      gh->succeed(result);
    } else {
      gh->abort(result);
    }
  }

  av_interfaces::msg::GlobalPath toMsg(const PlanResult & r)
  {
    av_interfaces::msg::GlobalPath m;
    m.header.stamp = now();
    m.header.frame_id = frame_;
    m.length = r.length;
    m.gear_switches = r.gear_switches;
    m.points.reserve(r.path.size());
    for (const auto & p : r.path) {
      av_interfaces::msg::PathPoint q;
      q.x = p.pose.x;
      q.y = p.pose.y;
      q.yaw = p.pose.yaw;
      q.curvature = p.curvature;
      q.s = p.s;
      q.direction = static_cast<int8_t>(p.direction);
      m.points.push_back(q);
    }
    return m;
  }

  void publishPath(const PlanResult & r)
  {
    const auto msg = toMsg(r);
    path_pub_->publish(msg);

    nav_msgs::msg::Path viz;
    viz.header = msg.header;
    for (const auto & p : r.path) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = p.pose.x;
      ps.pose.position.y = p.pose.y;
      ps.pose.orientation = yawToQuat(p.pose.yaw);
      viz.poses.push_back(ps);
    }
    viz_pub_->publish(viz);

    // Forward segments green, reverse orange; red spheres at gear changes.
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(clear);
    int id = 0;
    visualization_msgs::msg::Marker seg;
    auto startSegment = [&](int dir) {
        seg = visualization_msgs::msg::Marker{};
        seg.header = msg.header;
        seg.ns = "segments";
        seg.id = id++;
        seg.type = visualization_msgs::msg::Marker::LINE_STRIP;
        seg.scale.x = 0.12;
        seg.color.a = 1.0;
        seg.color.r = dir > 0 ? 0.1f : 1.0f;
        seg.color.g = dir > 0 ? 0.8f : 0.55f;
        seg.color.b = 0.1f;
        seg.pose.orientation.w = 1.0;
      };
    startSegment(r.path.front().direction);
    for (std::size_t i = 0; i < r.path.size(); ++i) {
      geometry_msgs::msg::Point pt;
      pt.x = r.path[i].pose.x;
      pt.y = r.path[i].pose.y;
      pt.z = 0.05;
      if (i > 0 && r.path[i].direction != r.path[i - 1].direction) {
        ma.markers.push_back(seg);
        visualization_msgs::msg::Marker cusp;
        cusp.header = msg.header;
        cusp.ns = "gear_changes";
        cusp.id = id++;
        cusp.type = visualization_msgs::msg::Marker::SPHERE;
        cusp.pose.position.x = r.path[i - 1].pose.x;
        cusp.pose.position.y = r.path[i - 1].pose.y;
        cusp.pose.position.z = 0.1;
        cusp.pose.orientation.w = 1.0;
        cusp.scale.x = cusp.scale.y = cusp.scale.z = 0.5;
        cusp.color.a = 1.0;
        cusp.color.r = 0.9f;
        ma.markers.push_back(cusp);
        startSegment(r.path[i].direction);
        geometry_msgs::msg::Point prev;
        prev.x = r.path[i - 1].pose.x;
        prev.y = r.path[i - 1].pose.y;
        prev.z = 0.05;
        seg.points.push_back(prev);
      }
      seg.points.push_back(pt);
    }
    ma.markers.push_back(seg);
    marker_pub_->publish(ma);
  }

  void publishMap()
  {
    nav_msgs::msg::OccupancyGrid og;
    og.header.stamp = now();
    og.header.frame_id = frame_;
    og.info.resolution = static_cast<float>(grid_->resolution());
    og.info.width = static_cast<uint32_t>(grid_->width());
    og.info.height = static_cast<uint32_t>(grid_->height());
    og.info.origin.position.x = grid_->originX();
    og.info.origin.position.y = grid_->originY();
    og.info.origin.orientation.w = 1.0;
    og.data.resize(grid_->data().size());
    for (std::size_t i = 0; i < og.data.size(); ++i) {
      og.data[i] = grid_->data()[i] ? 100 : 0;
    }
    map_pub_->publish(og);

    visualization_msgs::msg::MarkerArray ma;
    for (std::size_t i = 0; i < obstacles_.size(); ++i) {
      const auto & b = obstacles_[i];
      const double h = i < heights_.size() ? heights_[i] : 1.5;
      visualization_msgs::msg::Marker m;
      m.header = og.header;
      m.ns = "obstacles";
      m.id = static_cast<int>(i);
      m.type = visualization_msgs::msg::Marker::CUBE;
      m.pose.position.x = b.center.x();
      m.pose.position.y = b.center.y();
      m.pose.position.z = 0.5 * h;
      m.pose.orientation = yawToQuat(b.yaw);
      m.scale.x = 2.0 * b.half_length;
      m.scale.y = 2.0 * b.half_width;
      m.scale.z = h;
      m.color.r = m.color.g = m.color.b = 0.55f;
      m.color.a = 0.8f;
      ma.markers.push_back(m);
    }
    obstacle_pub_->publish(ma);
  }

  std::string frame_, scenario_name_;
  av_core::VehicleParams vp_;
  std::unique_ptr<HybridAStar> planner_;
  std::unique_ptr<av_core::OccupancyGrid> grid_;
  std::unique_ptr<av_core::DistanceMap> map_;
  std::vector<av_core::OrientedBox> obstacles_;
  std::vector<double> heights_;
  std::mutex pose_mutex_, plan_mutex_;
  std::optional<av_core::Pose2> current_pose_;

  rclcpp::Publisher<av_interfaces::msg::GlobalPath>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr viz_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_, obstacle_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp_action::Server<PlanRoute>::SharedPtr action_server_;
};

}  // namespace av_global_planning

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<av_global_planning::GlobalPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
