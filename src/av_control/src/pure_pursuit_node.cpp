// Pure Pursuit trajectory tracker (50 Hz). Baseline controller; MPC follows in Phase 8.
//
//   sub  /local_planning/trajectory   av_interfaces/Trajectory
//   sub  /localization/odom           nav_msgs/Odometry (rear-axle pose = base_link)
//   pub  /control/ackermann_cmd       ackermann_msgs/AckermannDriveStamped
//   pub  /control/cross_track_error   std_msgs/Float64 (for monitoring)
// A trajectory older than header.stamp + valid_for + stale_margin is not followed: the tracker
// commands a stop (the vehicle interface brakes at its deceleration limit).

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "av_control/pure_pursuit.hpp"
#include "av_interfaces/msg/trajectory.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace av_control
{

class PurePursuitNode : public rclcpp::Node
{
public:
  PurePursuitNode()
  : Node("pure_pursuit")
  {
    wheelbase_ = declare_parameter("vehicle.wheelbase", 2.865);
    max_steer_ = declare_parameter("vehicle.max_steer", 0.55);
    cfg_.lookahead_time = declare_parameter("lookahead_time", cfg_.lookahead_time);
    cfg_.lookahead_min = declare_parameter("lookahead_min", cfg_.lookahead_min);
    cfg_.lookahead_max = declare_parameter("lookahead_max", cfg_.lookahead_max);
    cfg_.speed_preview = declare_parameter("speed_preview", cfg_.speed_preview);
    stale_margin_ = declare_parameter("stale_margin", 0.3);
    const double rate = declare_parameter("rate_hz", 50.0);

    cmd_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/control/ackermann_cmd", 10);
    cte_pub_ = create_publisher<std_msgs::msg::Float64>("/control/cross_track_error", 10);
    traj_sub_ = create_subscription<av_interfaces::msg::Trajectory>(
      "/local_planning/trajectory", rclcpp::QoS(10),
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
  }

private:
  void onTimer()
  {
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
    bool follow = false;
    if (traj && traj->points.size() >= 2) {
      const rclcpp::Time stamp(traj->header.stamp, RCL_ROS_TIME);
      const double age = (now - stamp).seconds();
      const double valid = rclcpp::Duration(traj->valid_for).seconds();
      follow = age <= valid + stale_margin_;
      if (follow) {
        std::vector<PathSample> path;
        path.reserve(traj->points.size());
        for (const auto & p : traj->points) {
          path.push_back(PathSample{p.t, p.x, p.y, p.v});
        }
        const auto & q = odom->pose.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const auto cmd = purePursuit(odom->pose.pose.position.x, odom->pose.pose.position.y, yaw,
            odom->twist.twist.linear.x, age, path, wheelbase_, max_steer_, cfg_);
        if (cmd) {
          out.drive.steering_angle = static_cast<float>(cmd->steer);
          out.drive.speed = static_cast<float>(cmd->speed);
          std_msgs::msg::Float64 e;
          e.data = cmd->cross_track;
          cte_pub_->publish(e);
        } else {
          follow = false;
        }
      }
    }
    if (!follow) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no valid trajectory: commanding stop");
      out.drive.speed = 0.0f;   // vehicle interface brakes at its deceleration limit
    }
    cmd_pub_->publish(out);
  }

  double wheelbase_{2.865}, max_steer_{0.55}, stale_margin_{0.3};
  PurePursuitConfig cfg_;
  std::mutex mutex_;
  std::optional<av_interfaces::msg::Trajectory> traj_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr cte_pub_;
  rclcpp::Subscription<av_interfaces::msg::Trajectory>::SharedPtr traj_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace av_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<av_control::PurePursuitNode>());
  rclcpp::shutdown();
  return 0;
}
