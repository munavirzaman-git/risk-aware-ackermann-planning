// Localization by ground truth + controlled noise (no SLAM in this project).
//   in : /ground_truth/odom (world pose of base_link), /vehicle/odom (odom -> base_link)
//   out: /localization/odom (map -> base_link, with REPORTED covariance)
//        TF map -> odom  =  T_map_base (noisy) (+) inverse(T_odom_base)
//
// Error model per axis (x, y, yaw), in the map frame:
//   e = b + w,   b: Gauss-Markov bias (sigma_*_bias, bias_tau),  w: white (sigma_*_white)
// The REPORTED covariance is a separate parameter on purpose: setting it smaller than
// the true error variance reproduces an overconfident localizer, which is how the
// risk-aware planner's sensitivity to miscalibrated uncertainty is tested later.

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "av_core/gauss_markov.hpp"
#include "av_core/se2.hpp"
#include "msg_utils.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace av_state_estimation
{

class LocalizationNoiseNode : public rclcpp::Node
{
public:
  LocalizationNoiseNode()
  : Node("localization_noise")
  {
    const double sxy_w = declare_parameter("sigma_xy_white", 0.05);
    const double sxy_b = declare_parameter("sigma_xy_bias", 0.10);
    const double syaw_w = declare_parameter("sigma_yaw_white", 0.005);
    const double syaw_b = declare_parameter("sigma_yaw_bias", 0.01);
    const double tau = declare_parameter("bias_tau", 5.0);
    rep_xy_ = declare_parameter("reported_sigma_xy", 0.112);
    rep_yaw_ = declare_parameter("reported_sigma_yaw", 0.0112);
    const auto seed = static_cast<std::uint32_t>(declare_parameter("seed", 42));
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));
    publish_tf_ = declare_parameter("publish_tf", true);

    bx_ = std::make_unique<av_core::GaussMarkov>(sxy_b, tau, seed + 0);
    by_ = std::make_unique<av_core::GaussMarkov>(sxy_b, tau, seed + 1);
    byaw_ = std::make_unique<av_core::GaussMarkov>(syaw_b, tau, seed + 2);
    wx_ = std::make_unique<av_core::GaussMarkov>(sxy_w, 0.0, seed + 3);
    wy_ = std::make_unique<av_core::GaussMarkov>(sxy_w, 0.0, seed + 4);
    wyaw_ = std::make_unique<av_core::GaussMarkov>(syaw_w, 0.0, seed + 5);

    pub_ = create_publisher<nav_msgs::msg::Odometry>("/localization/odom", 20);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/vehicle/odom", rclcpp::QoS(20),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {odom_base_ = toPose2(m->pose.pose);});
    gt_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/ground_truth/odom", rclcpp::QoS(20),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {onGroundTruth(*m);});

    RCLCPP_INFO(
      get_logger(),
      "localization_noise: true sigma_xy=%.3f (white %.3f, bias %.3f, tau %.1fs), reported %.3f",
      std::hypot(sxy_w, sxy_b), sxy_w, sxy_b, tau, rep_xy_);
  }

private:
  void onGroundTruth(const nav_msgs::msg::Odometry & gt)
  {
    const rclcpp::Time stamp(gt.header.stamp, RCL_ROS_TIME);
    double dt = 0.0;
    if (last_stamp_) {
      dt = (stamp - *last_stamp_).seconds();
      if (dt <= 0.0) {
        return;
      }
    }
    last_stamp_ = stamp;

    const av_core::Pose2 truth = toPose2(gt.pose.pose);
    av_core::Pose2 est = truth;
    est.x += bx_->step(dt) + wx_->step(dt);
    est.y += by_->step(dt) + wy_->step(dt);
    est.yaw += byaw_->step(dt) + wyaw_->step(dt);

    nav_msgs::msg::Odometry out;
    out.header.stamp = gt.header.stamp;
    out.header.frame_id = map_frame_;
    out.child_frame_id = base_frame_;
    fillPose(est, out.pose.pose);
    out.pose.covariance[0] = rep_xy_ * rep_xy_;    // x
    out.pose.covariance[7] = rep_xy_ * rep_xy_;    // y
    out.pose.covariance[14] = 1e-6;                // z     (unused in 2D)
    out.pose.covariance[21] = 1e-6;                // roll  (unused in 2D)
    out.pose.covariance[28] = 1e-6;                // pitch (unused in 2D)
    out.pose.covariance[35] = rep_yaw_ * rep_yaw_; // yaw
    out.twist = gt.twist;  // twist is not perturbed; planners use pose uncertainty
    pub_->publish(out);

    if (publish_tf_ && odom_base_) {
      const av_core::Pose2 map_odom = av_core::compose(est, av_core::inverse(*odom_base_));
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = gt.header.stamp;
      tf.header.frame_id = map_frame_;
      tf.child_frame_id = odom_frame_;
      fillTransform(map_odom, tf);
      tf_->sendTransform(tf);
    } else if (publish_tf_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "No /vehicle/odom yet: map->odom not published");
    }
  }

  double rep_xy_{0.112}, rep_yaw_{0.0112};
  std::string map_frame_, odom_frame_, base_frame_;
  bool publish_tf_{true};
  std::unique_ptr<av_core::GaussMarkov> bx_, by_, byaw_, wx_, wy_, wyaw_;
  std::optional<av_core::Pose2> odom_base_;
  std::optional<rclcpp::Time> last_stamp_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_, gt_sub_;
};

}  // namespace av_state_estimation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<av_state_estimation::LocalizationNoiseNode>());
  rclcpp::shutdown();
  return 0;
}
