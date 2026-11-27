// Wheel-encoder + IMU dead reckoning.
//   in : /joint_states (rear wheel velocities), /vehicle/imu (gyro z)
//   out: /vehicle/odom (nav_msgs/Odometry, odom -> base_link), TF odom -> base_link
// Rear-axle-centre speed under an open differential is exactly the mean of the rear
// wheel speeds:  v = r (w_rl + w_rr) / 2.
// Yaw rate: IMU gyro (default) or wheel differential  r (w_rr - w_rl) / W.
// Pose integrated with av_core::integrateArc (exact for piecewise-constant v, omega).

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "av_core/se2.hpp"
#include "msg_utils.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace av_state_estimation
{

class WheelOdometryNode : public rclcpp::Node
{
public:
  WheelOdometryNode()
  : Node("wheel_odometry")
  {
    track_ = declare_parameter("vehicle.track_width", 1.6);
    wheel_radius_ = declare_parameter("vehicle.wheel_radius", 0.33);
    left_joint_ = declare_parameter("left_wheel_joint", std::string("wheel_rl_joint"));
    right_joint_ = declare_parameter("right_wheel_joint", std::string("wheel_rr_joint"));
    yaw_source_ = declare_parameter("yaw_rate_source", std::string("imu"));
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));
    publish_tf_ = declare_parameter("publish_tf", true);
    speed_var_ = declare_parameter("speed_variance", 0.01);
    yaw_rate_var_ = declare_parameter("yaw_rate_variance", 1e-4);
    max_dt_ = declare_parameter("max_dt", 0.5);
    // Integrate every joint_states sample (Gazebo: every 1 ms physics step) but publish
    // odometry + TF at a sensible rate; 1 kHz TF floods every listener for no benefit.
    const double pub_rate = declare_parameter("publish_rate_hz", 50.0);
    if (!(pub_rate > 0.0)) {
      throw std::invalid_argument("publish_rate_hz must be > 0");
    }
    pub_period_ = 1.0 / pub_rate;
    if (yaw_source_ != "imu" && yaw_source_ != "wheels") {
      throw std::invalid_argument("yaw_rate_source must be 'imu' or 'wheels'");
    }

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/vehicle/odom", 20);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/vehicle/imu", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {gyro_z_ = m->angular_velocity.z;});
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(50),
      [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {onJointState(*m);});

    RCLCPP_INFO(get_logger(), "wheel_odometry: yaw source=%s", yaw_source_.c_str());
  }

private:
  static std::optional<double> velocityOf(
    const sensor_msgs::msg::JointState & js, const std::string & name)
  {
    for (std::size_t i = 0; i < js.name.size(); ++i) {
      if (js.name[i] == name && i < js.velocity.size()) {
        return js.velocity[i];
      }
    }
    return std::nullopt;
  }

  void onJointState(const sensor_msgs::msg::JointState & js)
  {
    const auto wl = velocityOf(js, left_joint_);
    const auto wr = velocityOf(js, right_joint_);
    if (!wl || !wr) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "joint_states lacks velocity for %s/%s", left_joint_.c_str(), right_joint_.c_str());
      return;
    }
    const rclcpp::Time stamp(js.header.stamp, RCL_ROS_TIME);
    const double v = 0.5 * wheel_radius_ * (*wl + *wr);
    double omega = wheel_radius_ * (*wr - *wl) / track_;
    if (yaw_source_ == "imu") {
      if (!gyro_z_) {
        return;  // wait for first IMU sample
      }
      omega = *gyro_z_;
    }

    if (last_stamp_) {
      const double dt = (stamp - *last_stamp_).seconds();
      if (dt > 0.0 && dt < max_dt_) {
        pose_ = av_core::integrateArc(pose_, v, omega, dt);
      } else if (dt <= 0.0) {
        return;  // duplicate or out-of-order sample
      }
      // dt >= max_dt: gap (e.g. paused sim) -> skip integration, keep pose
    }
    last_stamp_ = stamp;
    if (!last_pub_ || (stamp - *last_pub_).seconds() >= pub_period_ - 1e-6) {
      last_pub_ = stamp;
      publish(js.header.stamp, v, omega);
    }
  }

  void publish(const builtin_interfaces::msg::Time & stamp, double v, double omega)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    fillPose(pose_, odom.pose.pose);
    // Pose covariance of dead reckoning grows without bound; it is not modelled here
    // (consumers needing pose uncertainty use /localization/odom).
    odom.twist.twist.linear.x = v;
    odom.twist.twist.angular.z = omega;
    odom.twist.covariance[0] = speed_var_;
    odom.twist.covariance[35] = yaw_rate_var_;
    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = odom.header;
      tf.child_frame_id = base_frame_;
      fillTransform(pose_, tf);
      tf_->sendTransform(tf);
    }
  }

  double track_{1.6}, wheel_radius_{0.33};
  std::string left_joint_, right_joint_, yaw_source_, odom_frame_, base_frame_;
  bool publish_tf_{true};
  double speed_var_{0.01}, yaw_rate_var_{1e-4}, max_dt_{0.5}, pub_period_{0.02};

  av_core::Pose2 pose_{};
  std::optional<rclcpp::Time> last_stamp_;
  std::optional<rclcpp::Time> last_pub_;
  std::optional<double> gyro_z_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
};

}  // namespace av_state_estimation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<av_state_estimation::WheelOdometryNode>());
  rclcpp::shutdown();
  return 0;
}
