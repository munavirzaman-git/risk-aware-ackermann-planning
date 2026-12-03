// Phase 9 M3: the independent trajectory validator as a ROS 2 node.
//
//   /local_planning/trajectory ──▶ [validator] ──▶ /safety/trajectory ──▶ controller
//                                       └──────▶ /safety/status (std_msgs/String: "ok" | "VETO <check>: <reason>")
//
// Two moments of validation, the same five checks (av_safety::validate):
//  - on ARRIVAL of each plan (forwarded at once if it passes: the added latency is one callback + one hop);
//  - on a TIMER (default 20 Hz) for the latest forwarded plan against the current state: this is where a
//    frozen planner (plan ageing), a dead or jumping localization and lost perception show up.
// The first failure LATCHES a safe stop (Phase 9 veto policy): from the current state, braking ramped to
// max_decel along the last validated plan's path. The stop is published once with its own stamp and a
// validity covering the whole stop, and re-published unchanged (same stamp) on every timer tick; plans from
// the planner are no longer forwarded until the node is restarted.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "av_interfaces/msg/predicted_objects.hpp"
#include "av_interfaces/msg/trajectory.hpp"
#include "av_safety/safe_stop.hpp"
#include "av_safety/validator.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace sf = av_safety;

class TrajectoryValidatorNode : public rclcpp::Node
{
public:
  TrajectoryValidatorNode()
  : Node("trajectory_validator")
  {
    auto & v = cfg_.vehicle;
    v.wheelbase = declare_parameter("vehicle.wheelbase", v.wheelbase);
    v.length = declare_parameter("vehicle.length", v.length);
    v.width = declare_parameter("vehicle.width", v.width);
    v.rear_overhang = declare_parameter("vehicle.rear_overhang", v.rear_overhang);
    v.max_speed = declare_parameter("vehicle.max_speed", v.max_speed);
    v.max_accel = declare_parameter("vehicle.max_accel", v.max_accel);
    v.max_decel = declare_parameter("vehicle.max_decel", v.max_decel);
    v.max_steer = declare_parameter("vehicle.max_steer", v.max_steer);
    v.max_lat_accel = declare_parameter("vehicle.max_lat_accel", v.max_lat_accel);
    v.max_jerk = declare_parameter("safety.max_jerk", v.max_jerk);
    cfg_.plan_age_margin = declare_parameter("safety.plan_age_margin", cfg_.plan_age_margin);
    cfg_.loc_max_age = declare_parameter("safety.loc_max_age", cfg_.loc_max_age);
    cfg_.perception_max_age = declare_parameter("safety.perception_max_age", cfg_.perception_max_age);
    cfg_.start_max_dist = declare_parameter("safety.start_max_dist", cfg_.start_max_dist);
    cfg_.start_max_yaw = declare_parameter("safety.start_max_yaw", cfg_.start_max_yaw);
    cfg_.horizon = declare_parameter("safety.horizon", cfg_.horizon);
    cfg_.margin0 = declare_parameter("safety.margin0", cfg_.margin0);
    cfg_.margin_growth = declare_parameter("safety.margin_growth", cfg_.margin_growth);
    require_perception_ = declare_parameter("safety.require_perception", false);
    perception_grace_ = declare_parameter("safety.perception_startup_grace", 5.0);
    stop_cfg_.decel = declare_parameter("safety.stop_decel", v.max_decel);
    stop_cfg_.jerk = declare_parameter("safety.stop_jerk", 30.0);
    stats_file_ = declare_parameter("safety.stats_file", std::string(""));
    const double rate = declare_parameter("safety.rate_hz", 20.0);
    const auto in_topic = declare_parameter("safety.input_topic", std::string("/local_planning/trajectory"));
    loadRoad();

    traj_pub_ = create_publisher<av_interfaces::msg::Trajectory>("/safety/trajectory", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("/safety/status", 10);
    traj_sub_ = create_subscription<av_interfaces::msg::Trajectory>(in_topic, rclcpp::QoS(10),
        [this](av_interfaces::msg::Trajectory::ConstSharedPtr m) {onPlan(*m);});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("/localization/odom", rclcpp::QoS(10),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mutex_);
          odom_ = *m;
        });
    pred_sub_ = create_subscription<av_interfaces::msg::PredictedObjects>("/perception/predicted_objects",
        rclcpp::QoS(10), [this](av_interfaces::msg::PredictedObjects::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mutex_);
          preds_ = *m;
        });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate),
        [this]() {onTimer();});
    stats_timer_ = this->create_wall_timer(std::chrono::seconds(2), [this]() {
          std::lock_guard<std::mutex> lk(mutex_);
          writeStats();
        });
    RCLCPP_INFO(get_logger(), "trajectory validator: %s -> /safety/trajectory, %.0f Hz, road %s (%zu map obstacles), "
      "perception %s, collision margin %.2f m + %.2f m/s, safe stop %.1f m/s^2",
      in_topic.c_str(), rate, road_.valid() ? "loaded" : "none", static_objects_.size(),
      require_perception_ ? "required" : "not required", cfg_.margin0, cfg_.margin_growth, stop_cfg_.decel);
  }

  ~TrajectoryValidatorNode() override {writeStats();}

private:
  void loadRoad()
  {
    const std::vector<double> empty;
    const auto x = declare_parameter("road.x", empty);
    const auto y = declare_parameter("road.y", empty);
    const int lanes = static_cast<int>(declare_parameter("road.lanes", 2));
    const double lw = declare_parameter("road.lane_width", 3.5);
    for (std::size_t i = 0; i < x.size() && i < y.size(); ++i) {
      road_.centre.push_back({x[i], y[i]});
    }
    road_.right = -0.5 * lw;                // as av_local_planning::Road (lane 0 = the reference)
    road_.left = (lanes - 0.5) * lw;
    const auto ox = declare_parameter("road.obstacles.x", empty);
    const auto oy = declare_parameter("road.obstacles.y", empty);
    const auto oyaw = declare_parameter("road.obstacles.yaw", empty);
    const auto ol = declare_parameter("road.obstacles.length", empty);
    const auto ow = declare_parameter("road.obstacles.width", empty);
    for (std::size_t i = 0; i < ox.size() && i < oy.size() && i < oyaw.size() && i < ol.size() && i < ow.size(); ++i) {
      sf::Object o;
      o.x = ox[i];
      o.y = oy[i];
      o.yaw = oyaw[i];
      o.length = ol[i];
      o.width = ow[i];
      static_objects_.push_back(o);
    }
  }

  static std::vector<sf::PlanPoint> toPlan(const av_interfaces::msg::Trajectory & m)
  {
    std::vector<sf::PlanPoint> p;
    p.reserve(m.points.size());
    for (const auto & q : m.points) {
      p.push_back(sf::PlanPoint{q.t, q.x, q.y, q.yaw, q.v, q.a, q.curvature});
    }
    return p;
  }

  // The validator's view at time `now` of `plan` (caller holds mutex_).
  sf::Input makeInput(const av_interfaces::msg::Trajectory & m, const rclcpp::Time & now)
  {
    sf::Input in;
    in.now = now.seconds();
    in.plan = toPlan(m);
    in.plan_stamp = rclcpp::Time(m.header.stamp, RCL_ROS_TIME).seconds();
    in.plan_valid_for = rclcpp::Duration(m.valid_for).seconds();
    if (odom_) {
      const auto & o = *odom_;
      const auto & q = o.pose.pose.orientation;
      in.loc_stamp = rclcpp::Time(o.header.stamp, RCL_ROS_TIME).seconds();
      in.ego_x = o.pose.pose.position.x;
      in.ego_y = o.pose.pose.position.y;
      in.ego_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      in.ego_v = o.twist.twist.linear.x;
      // the pose arrives one sample late (Phase 8 M4d): extrapolate it to now, as the controller does
      const double age = std::clamp(in.now - in.loc_stamp, 0.0, 0.1);
      const double r = o.twist.twist.angular.z;
      const double yaw_mid = in.ego_yaw + 0.5 * r * age;
      in.ego_x += in.ego_v * age * std::cos(yaw_mid);
      in.ego_y += in.ego_v * age * std::sin(yaw_mid);
      in.ego_yaw += r * age;
    } else {
      in.loc_stamp = -1e9;   // never received: stale
    }
    in.have_perception = require_perception_;
    in.objects = static_objects_;
    if (preds_) {
      in.objects_stamp = rclcpp::Time(preds_->header.stamp, RCL_ROS_TIME).seconds();
      for (const auto & ob : preds_->objects) {
        if (ob.states.empty()) {continue;}
        const auto & s0 = ob.states.front();
        sf::Object o;
        o.x = s0.x;
        o.y = s0.y;
        o.yaw = s0.yaw;
        o.vx = s0.vx;
        o.vy = s0.vy;
        o.length = ob.length;
        o.width = ob.width;
        in.objects.push_back(o);
      }
    } else if (first_plan_time_ && in.now - *first_plan_time_ <= perception_grace_) {
      // the planner plans before the first perception message (it plans without objects): allow that
      // for a short start-up grace, then a perception that never arrived counts as stale
      in.objects_stamp = in.now;
    } else {
      in.objects_stamp = -1e9;
    }
    in.road = road_;
    return in;
  }

  void onPlan(const av_interfaces::msg::Trajectory & m)
  {
    const auto w0 = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lk(mutex_);
    ++plans_in_;
    const rclcpp::Time now = this->now();
    if (!first_plan_time_) {first_plan_time_ = now.seconds();}
    in_age_ms_.push_back(1000.0 * (now - rclcpp::Time(m.header.stamp, RCL_ROS_TIME)).seconds());
    if (latched_) {
      return;
    }
    const sf::Verdict v = sf::validate(makeInput(m, now), cfg_);
    validate_ms_.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count());
    if (!v.ok) {
      latch(v, "arrival", now);
      return;
    }
    last_ok_ = m;
    traj_pub_->publish(m);
    ++forwarded_;
  }

  void onTimer()
  {
    std::lock_guard<std::mutex> lk(mutex_);
    const rclcpp::Time now = this->now();
    if (latched_) {
      traj_pub_->publish(stop_);   // same stamp: the controller's time along the stop keeps running
      publishStatus();
      return;
    }
    if (last_ok_) {   // nothing to check before the first plan
      const auto w0 = std::chrono::steady_clock::now();
      const sf::Verdict v = sf::validate(makeInput(*last_ok_, now), cfg_);
      validate_ms_.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count());
      ++timer_checks_;
      if (!v.ok) {
        latch(v, "timer", now);
        return;
      }
    }
    publishStatus();
  }

  void latch(const sf::Verdict & v, const char * where, const rclcpp::Time & now)
  {
    latched_ = true;
    verdict_ = v;
    veto_where_ = where;
    veto_time_ = now.seconds();
    // safe stop from the current (extrapolated) state; acceleration = the last validated plan's at now
    sf::StopStart s;
    std::vector<sf::PlanPoint> path;
    if (last_ok_) {
      const sf::Input in = makeInput(*last_ok_, now);
      path = in.plan;
      const auto p = sf::samplePlan(in.plan, in.now - in.plan_stamp);
      s.a = p.a;
      if (odom_) {
        s.x = in.ego_x;
        s.y = in.ego_y;
        s.yaw = in.ego_yaw;
        s.v = in.ego_v;
      } else {   // no localization at all: the plan's state now is the best estimate
        s.x = p.x;
        s.y = p.y;
        s.yaw = p.yaw;
        s.v = p.v;
      }
    } else if (odom_) {
      const sf::Input in = makeInput(av_interfaces::msg::Trajectory{}, now);
      s.x = in.ego_x;
      s.y = in.ego_y;
      s.yaw = in.ego_yaw;
      s.v = in.ego_v;
    }
    const auto pts = sf::safeStop(s, path, stop_cfg_);
    stop_ = av_interfaces::msg::Trajectory{};
    stop_.header.stamp = now;
    stop_.header.frame_id = last_ok_ ? last_ok_->header.frame_id : std::string("map");
    stop_.source = "safe_stop";
    stop_.plan_id = last_ok_ ? last_ok_->plan_id + 1 : 0;
    stop_.valid_for = rclcpp::Duration::from_seconds(pts.back().t + 30.0);
    double sacc = 0.0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
      av_interfaces::msg::TrajectoryPoint q;
      if (i > 0) {sacc += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);}
      q.t = pts[i].t;
      q.s = sacc;
      q.x = pts[i].x;
      q.y = pts[i].y;
      q.yaw = pts[i].yaw;
      q.v = pts[i].v;
      q.a = pts[i].a;
      q.curvature = pts[i].kappa;
      q.steer = std::atan(cfg_.vehicle.wheelbase * pts[i].kappa);
      stop_.points.push_back(q);
    }
    stop_v0_ = s.v;
    stop_length_ = sacc;
    traj_pub_->publish(stop_);
    RCLCPP_ERROR(get_logger(), "SAFETY VETO (%s check, at %s, t=%.2f s): %s -> safe stop from %.2f m/s, %.2f m, %.2f s",
      sf::name(v.check), where, veto_time_, v.reason.c_str(), s.v, sacc, pts.back().t);
    publishStatus();
    writeStats();
  }

  void publishStatus()
  {
    std_msgs::msg::String m;
    m.data = latched_ ? std::string("VETO ") + sf::name(verdict_.check) + ": " + verdict_.reason : "ok";
    status_pub_->publish(m);
  }

  void writeStats()
  {
    if (stats_file_.empty()) {return;}   // callers hold mutex_ (or run in the destructor)
    auto pct = [](std::vector<double> v, double q) {
        if (v.empty()) {return 0.0;}
        std::sort(v.begin(), v.end());
        return v[static_cast<std::size_t>(q * (v.size() - 1))];
      };
    std::ofstream f(stats_file_, std::ios::trunc);
    f << "plans_in: " << plans_in_ << "\n"
      << "forwarded: " << forwarded_ << "\n"
      << "timer_checks: " << timer_checks_ << "\n"
      << "vetoed: " << (latched_ ? 1 : 0) << "\n"
      << "veto_check: " << (latched_ ? sf::name(verdict_.check) : "none") << "\n"
      << "veto_where: " << (latched_ ? veto_where_ : "none") << "\n"
      << "veto_time: " << (latched_ ? veto_time_ : 0.0) << "\n"
      << "veto_reason: \"" << (latched_ ? verdict_.reason : "") << "\"\n"
      << "stop_v0: " << stop_v0_ << "\n"
      << "stop_length: " << stop_length_ << "\n"
      << "validate_ms_median: " << pct(validate_ms_, 0.5) << "\n"
      << "validate_ms_p99: " << pct(validate_ms_, 0.99) << "\n"
      << "validate_ms_max: " << pct(validate_ms_, 1.0) << "\n"
      << "plan_in_age_ms_median: " << pct(in_age_ms_, 0.5) << "\n"
      << "plan_in_age_ms_max: " << pct(in_age_ms_, 1.0) << "\n";
  }

  sf::Config cfg_;
  sf::SafeStopConfig stop_cfg_;
  sf::Road road_;
  std::vector<sf::Object> static_objects_;
  bool require_perception_{false};
  double perception_grace_{5.0};
  std::optional<double> first_plan_time_;
  std::string stats_file_;

  std::mutex mutex_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  std::optional<av_interfaces::msg::PredictedObjects> preds_;
  std::optional<av_interfaces::msg::Trajectory> last_ok_;
  bool latched_{false};
  sf::Verdict verdict_;
  std::string veto_where_;
  double veto_time_{0.0}, stop_v0_{0.0}, stop_length_{0.0};
  av_interfaces::msg::Trajectory stop_;
  long plans_in_{0}, forwarded_{0}, timer_checks_{0};
  std::vector<double> validate_ms_, in_age_ms_;

  rclcpp::Publisher<av_interfaces::msg::Trajectory>::SharedPtr traj_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<av_interfaces::msg::Trajectory>::SharedPtr traj_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<av_interfaces::msg::PredictedObjects>::SharedPtr pred_sub_;
  rclcpp::TimerBase::SharedPtr timer_, stats_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryValidatorNode>());
  rclcpp::shutdown();
  return 0;
}
