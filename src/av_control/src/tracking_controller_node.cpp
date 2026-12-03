// Phase 8 M4b: ROS 2 node running one of the Phase 8 tracking controllers (Pure Pursuit, Stanley, MPC)
// behind the common interface, exactly as in the tracking benchmark:
//   - the LATEST plan from /local_planning/trajectory (tau = now - plan stamp), stale plans -> stop,
//   - the state from /localization/odom; steering and acceleration = the last commands (not measured),
//   - command (steering angle, speed) on /control/ackermann_cmd at rate_hz (default 20 Hz),
//   - optional delay compensation (model_delay > 0) and speed-lag model (model_speed_tau), both 0 for the
//     Gazebo vehicle as identified in M4a,
//   - optional pose-age compensation (pose_age_compensation): the pose is extrapolated from its stamp to
//     now with the reported speed and yaw rate. M4c found the pose ~16 ms old when used; at 15 m/s that is
//     0.25 m, which the MPC's time-indexed position feedback turned into driving ahead of the plan.
// Statistics (commands, stops, MPC solves / fallbacks / solve time, callback time) are written to
// stats_file every 2 s, so a run killed at the end still leaves them.
//
// The Phase 4 pure_pursuit_node stays the default in sim.launch.py; this node is selected with
// controller:=pure_pursuit|stanley|mpc.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "av_control/delay_compensation.hpp"
#include "av_control/geometric_controllers.hpp"
#include "av_control/mpc_controller.hpp"
#include "av_control/tracking.hpp"
#include "av_interfaces/msg/trajectory.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace av_control
{

class TrackingControllerNode : public rclcpp::Node
{
public:
  TrackingControllerNode()
  : Node("tracking_controller")
  {
    name_ = declare_parameter("controller", std::string("mpc"));
    ControlLimits lim;
    lim.wheelbase = declare_parameter("vehicle.wheelbase", lim.wheelbase);
    lim.max_steer = declare_parameter("vehicle.max_steer", lim.max_steer);
    lim.max_steer_rate = declare_parameter("vehicle.max_steer_rate", lim.max_steer_rate);
    lim.max_accel = declare_parameter("vehicle.max_accel", lim.max_accel);
    lim.max_decel = declare_parameter("vehicle.max_decel", lim.max_decel);
    lim.max_speed = declare_parameter("vehicle.max_speed", lim.max_speed);
    lim.max_lat_accel = declare_parameter("vehicle.max_lat_accel", lim.max_lat_accel);
    const double rate = declare_parameter("rate_hz", 20.0);
    period_ms_ = 1000.0 / rate;
    const double model_tau = declare_parameter("model_speed_tau", 0.0);
    const double model_delay = declare_parameter("model_delay", 0.0);
    stale_margin_ = declare_parameter("stale_margin", 0.3);
    stats_file_ = declare_parameter("stats_file", std::string(""));
    pose_age_comp_ = declare_parameter("pose_age_compensation", false);
    // Phase 9: /safety/trajectory when the trajectory validator sits between planner and controller
    traj_topic_ = declare_parameter("trajectory_topic", std::string("/local_planning/trajectory"));
    // Phase 9 M4: localization watchdog. > 0: if the pose is older than this, command a stop (the vehicle
    // interface brakes at its limit) holding the last steering angle, instead of tracking with a frozen
    // pose. 0 = off (Phases 8 and earlier).
    odom_timeout_ = declare_parameter("odom_timeout", 0.0);
    // Same speed knowledge for every controller (as in the benchmark): the geometric controllers read the
    // speed profile Ts + tau ahead; the MPC uses the actuator model and commands its plan at Ts.
    const double preview = model_tau + 1.0 / rate;

    std::unique_ptr<TrackingController> ctrl;
    if (name_ == "pure_pursuit") {
      PurePursuitConfig c;
      c.lookahead_time = declare_parameter("pp.lookahead_time", c.lookahead_time);
      c.lookahead_min = declare_parameter("pp.lookahead_min", c.lookahead_min);
      c.lookahead_max = declare_parameter("pp.lookahead_max", c.lookahead_max);
      c.speed_preview = preview;
      ctrl = std::make_unique<PurePursuitController>(lim, c);
    } else if (name_ == "stanley") {
      StanleyConfig c;
      c.k = declare_parameter("stanley.k", c.k);
      c.k_soft = declare_parameter("stanley.k_soft", c.k_soft);
      c.speed_preview = preview;
      ctrl = std::make_unique<StanleyController>(lim, c);
    } else if (name_ == "mpc") {
      MpcConfig c;
      c.control_period = 1.0 / rate;
      c.speed_tau = model_tau;
      c.max_cpu_time = declare_parameter("mpc.max_cpu_time", c.max_cpu_time);
      c.absolute_setpoint = !declare_parameter("mpc.v1", false);
      PurePursuitConfig fb;
      fb.speed_preview = preview;
      auto m = std::make_unique<MpcController>(lim, c, fb);
      mpc_ = m.get();
      ctrl = std::move(m);
    } else {
      throw std::invalid_argument("controller must be pure_pursuit, stanley or mpc, got " + name_);
    }
    if (model_delay > 0.0) {
      DelayCompensationConfig dc;
      dc.delay = model_delay;
      dc.wheelbase = lim.wheelbase;
      dc.max_steer = lim.max_steer;
      dc.max_steer_rate = lim.max_steer_rate;
      dc.max_accel = lim.max_accel;
      dc.max_decel = lim.max_decel;
      dc.speed_tau = model_tau;
      ctrl_ = std::make_unique<DelayCompensated>(std::move(ctrl), dc);
    } else {
      ctrl_ = std::move(ctrl);
    }
    RCLCPP_INFO(get_logger(), "tracking controller: %s at %.0f Hz (model speed_tau %.3f s, delay %.3f s)%s, following %s",
      name_.c_str(), rate, model_tau, model_delay, mpc_ ? " [MPC v2]" : "", traj_topic_.c_str());

    cmd_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/control/ackermann_cmd", 10);
    cte_pub_ = create_publisher<std_msgs::msg::Float64>("/control/cross_track_error", 10);
    traj_sub_ = create_subscription<av_interfaces::msg::Trajectory>(
      traj_topic_, rclcpp::QoS(10),
      [this](av_interfaces::msg::Trajectory::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mutex_);
        traj_ = *m;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odom", rclcpp::QoS(10),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mutex_);
        odom_ = *m;
      });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate),
        [this]() {onTimer();});
    stats_timer_ = this->create_wall_timer(std::chrono::seconds(2), [this]() {writeStats();});
  }

  ~TrackingControllerNode() override {writeStats();}

private:
  void onTimer()
  {
    const auto wall0 = std::chrono::steady_clock::now();
    std::optional<av_interfaces::msg::Trajectory> traj;
    std::optional<nav_msgs::msg::Odometry> odom;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      traj = traj_;
      odom = odom_;
    }
    if (!odom) {
      return;
    }
    const rclcpp::Time now = this->now();
    ackermann_msgs::msg::AckermannDriveStamped out;
    out.header.stamp = now;
    if (odom_timeout_ > 0.0 &&
      (now - rclcpp::Time(odom->header.stamp, RCL_ROS_TIME)).seconds() > odom_timeout_)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "localization older than %.2f s: stopping, steering held", odom_timeout_);
      out.drive.speed = 0.0f;
      out.drive.steering_angle = static_cast<float>(last_steer_);
      last_accel_ = 0.0;
      ++odom_timeouts_;
      cmd_pub_->publish(out);
      return;
    }
    bool follow = false;
    if (traj && traj->points.size() >= 2) {
      const rclcpp::Time stamp(traj->header.stamp, RCL_ROS_TIME);
      const double age = (now - stamp).seconds();
      follow = age <= rclcpp::Duration(traj->valid_for).seconds() + stale_margin_;
      if (follow) {
        std::vector<RefPoint> ref;
        ref.reserve(traj->points.size());
        for (const auto & p : traj->points) {
          ref.push_back(RefPoint{p.t, p.x, p.y, p.yaw, p.v, p.a, p.curvature});
        }
        const auto & q = odom->pose.pose.orientation;
        TrackState s;
        s.stamp = now.seconds();
        s.x = odom->pose.pose.position.x;
        s.y = odom->pose.pose.position.y;
        s.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        s.v = odom->twist.twist.linear.x;
        // age of the pose when used (always recorded); optionally extrapolated to now
        const double pose_age = std::clamp((now - rclcpp::Time(odom->header.stamp, RCL_ROS_TIME)).seconds(),
            0.0, 0.25);
        pose_age_ms_.push_back(1000.0 * pose_age);
        if (pose_age_comp_ && pose_age > 0.0) {
          const double r = odom->twist.twist.angular.z;
          const double yaw_mid = s.yaw + 0.5 * r * pose_age;
          s.x += s.v * pose_age * std::cos(yaw_mid);
          s.y += s.v * pose_age * std::sin(yaw_mid);
          s.yaw += r * pose_age;
        }
        s.steer = last_steer_;
        s.accel = last_accel_;
        const auto cmd = ctrl_->compute(s, age, ref);
        if (cmd) {
          out.drive.steering_angle = static_cast<float>(cmd->steer);
          out.drive.speed = static_cast<float>(cmd->speed);
          last_steer_ = cmd->steer;
          last_accel_ = cmd->accel;
          std_msgs::msg::Float64 e;
          e.data = cmd->cross_track;
          cte_pub_->publish(e);
          ++commands_;
          if (mpc_) {
            if (cmd->fallback) {++fallbacks_;}
            solve_ms_.push_back(cmd->solve_ms);
          }
        } else {
          follow = false;
        }
      }
    }
    if (!follow) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no valid trajectory: commanding stop");
      out.drive.speed = 0.0f;   // vehicle interface brakes at its deceleration limit
      last_accel_ = 0.0;
      ++stops_;
    }
    cmd_pub_->publish(out);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wall0).count();
    callback_ms_max_ = std::max(callback_ms_max_, ms);
    if (ms > period_ms_) {
      ++overruns_;
      RCLCPP_WARN(get_logger(), "control callback took %.1f ms (period %.0f ms)", ms, period_ms_);
    }
  }

  void writeStats()
  {
    if (stats_file_.empty()) {
      return;
    }
    std::vector<double> ms(solve_ms_);
    std::sort(ms.begin(), ms.end());
    auto pct = [&](double q) {return ms.empty() ? 0.0 : ms[static_cast<std::size_t>(q * (ms.size() - 1))];};
    std::ofstream f(stats_file_, std::ios::trunc);
    f << "controller: " << name_ << "\n"
      << "commands: " << commands_ << "\n"
      << "stops: " << stops_ << "\n"
      << "mpc_solves: " << ms.size() << "\n"
      << "mpc_fallbacks: " << fallbacks_ << "\n"
      << "solve_ms_median: " << pct(0.5) << "\n"
      << "solve_ms_p95: " << pct(0.95) << "\n"
      << "solve_ms_max: " << (ms.empty() ? 0.0 : ms.back()) << "\n"
      << "callback_ms_max: " << callback_ms_max_ << "\n"
      << "callback_overruns: " << overruns_ << "\n"
      << "odom_timeouts: " << odom_timeouts_ << "\n";
    std::vector<double> age(pose_age_ms_);
    std::sort(age.begin(), age.end());
    auto apct = [&](double q) {return age.empty() ? 0.0 : age[static_cast<std::size_t>(q * (age.size() - 1))];};
    f << "pose_age_compensation: " << (pose_age_comp_ ? 1 : 0) << "\n"
      << "pose_age_ms_median: " << apct(0.5) << "\n"
      << "pose_age_ms_max: " << (age.empty() ? 0.0 : age.back()) << "\n";
  }

  std::string name_;
  std::unique_ptr<TrackingController> ctrl_;
  MpcController * mpc_{nullptr};
  double stale_margin_{0.3};
  double period_ms_{50.0};
  std::string stats_file_, traj_topic_;
  double last_steer_{0.0}, last_accel_{0.0};
  long commands_{0}, stops_{0}, fallbacks_{0}, overruns_{0}, odom_timeouts_{0};
  double odom_timeout_{0.0};
  double callback_ms_max_{0.0};
  std::vector<double> solve_ms_, pose_age_ms_;
  bool pose_age_comp_{false};
  std::mutex mutex_;
  std::optional<av_interfaces::msg::Trajectory> traj_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr cte_pub_;
  rclcpp::Subscription<av_interfaces::msg::Trajectory>::SharedPtr traj_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_, stats_timer_;
};

}  // namespace av_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<av_control::TrackingControllerNode>());
  rclcpp::shutdown();
  return 0;
}
