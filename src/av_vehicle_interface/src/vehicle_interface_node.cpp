// Vehicle interface: AckermannDriveStamped -> per-joint setpoints for Gazebo.
//   in : /control/ackermann_cmd          (ackermann_msgs/AckermannDriveStamped)
//   out: /vehicle/steer_{fl,fr}_cmd      (std_msgs/Float64, joint angle [rad])
//        /vehicle/wheel_{rl,rr}_cmd      (std_msgs/Float64, wheel speed [rad/s])
// Limits come from the shared vehicle_params.yaml, identical to av_core's model.
// If no command arrives for command_timeout seconds, the vehicle brakes to a stop
// at max_decel while holding its current steering angle.

#include <memory>
#include <optional>
#include <stdexcept>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "av_core/ackermann_geometry.hpp"
#include "av_core/vehicle_params.hpp"
#include "av_vehicle_interface/command_shaper.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace av_vehicle_interface
{

class VehicleInterfaceNode : public rclcpp::Node
{
public:
  VehicleInterfaceNode()
  : Node("vehicle_interface")
  {
    params_ = loadVehicleParams();
    wheel_radius_ = declare_parameter("vehicle.wheel_radius", 0.33);
    if (!(wheel_radius_ > 0.0)) {
      throw std::invalid_argument("vehicle.wheel_radius must be > 0");
    }
    command_timeout_ = declare_parameter("command_timeout", 0.5);
    const double rate_hz = declare_parameter("rate_hz", 100.0);
    if (!(rate_hz > 0.0)) {
      throw std::invalid_argument("rate_hz must be > 0");
    }

    shaper_ = std::make_unique<CommandShaper>(params_);

    cmd_sub_ = create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
      "/control/ackermann_cmd", rclcpp::QoS(10),
      [this](ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr msg) {onCommand(*msg);});

    steer_fl_pub_ = create_publisher<std_msgs::msg::Float64>("/vehicle/steer_fl_cmd", 10);
    steer_fr_pub_ = create_publisher<std_msgs::msg::Float64>("/vehicle/steer_fr_cmd", 10);
    wheel_rl_pub_ = create_publisher<std_msgs::msg::Float64>("/vehicle/wheel_rl_cmd", 10);
    wheel_rr_pub_ = create_publisher<std_msgs::msg::Float64>("/vehicle/wheel_rr_cmd", 10);
    wheel_fl_pub_ = create_publisher<std_msgs::msg::Float64>("/vehicle/wheel_fl_cmd", 10);
    wheel_fr_pub_ = create_publisher<std_msgs::msg::Float64>("/vehicle/wheel_fr_cmd", 10);

    // Node clock: follows /clock when use_sim_time is true.
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate_hz), [this]() {onTimer();});

    RCLCPP_INFO(
      get_logger(), "vehicle_interface up: L=%.3f track=%.3f r_wheel=%.3f max_steer=%.3f",
      params_.wheelbase, params_.track_width, wheel_radius_, params_.max_steer);
  }

private:
  av_core::VehicleParams loadVehicleParams()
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

  void onCommand(const ackermann_msgs::msg::AckermannDriveStamped & msg)
  {
    last_cmd_time_ = now();
    shaper_->setTarget(
      msg.drive.steering_angle, msg.drive.speed,
      msg.drive.steering_angle_velocity, msg.drive.acceleration);
  }

  void onTimer()
  {
    const rclcpp::Time t = now();
    if (!last_tick_) {
      last_tick_ = t;
      return;
    }
    const double dt = (t - *last_tick_).seconds();
    last_tick_ = t;
    if (dt <= 0.0) {
      return;  // paused or reset simulation clock
    }

    const bool stale = !last_cmd_time_ || (t - *last_cmd_time_).seconds() > command_timeout_;
    if (stale) {
      if (last_cmd_time_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "Command stale (> %.2f s): braking to stop",
          command_timeout_);
      }
      shaper_->setTarget(shaper_->steer(), 0.0);
    }
    shaper_->update(dt);

    const double steer = shaper_->steer();
    const auto angles = av_core::ackermannSteerAngles(steer, params_.wheelbase, params_.track_width);
    const auto speeds = av_core::rearWheelSpeeds(
      shaper_->speed(), steer, params_.wheelbase, params_.track_width, wheel_radius_);

    publish(steer_fl_pub_, angles.left);
    publish(steer_fr_pub_, angles.right);
    publish(wheel_rl_pub_, speeds.left);
    publish(wheel_rr_pub_, speeds.right);
    // front wheels too: the vehicle drives and brakes on all four wheels (Phase 8 M4a)
    const auto front = av_core::frontWheelSpeeds(
      shaper_->speed(), steer, params_.wheelbase, params_.track_width, wheel_radius_);
    publish(wheel_fl_pub_, front.left);
    publish(wheel_fr_pub_, front.right);
  }

  static void publish(const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr & pub, double v)
  {
    std_msgs::msg::Float64 m;
    m.data = v;
    pub->publish(m);
  }

  av_core::VehicleParams params_;
  double wheel_radius_{0.33};
  double command_timeout_{0.5};
  std::unique_ptr<CommandShaper> shaper_;
  std::optional<rclcpp::Time> last_tick_;
  std::optional<rclcpp::Time> last_cmd_time_;

  rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr steer_fl_pub_, steer_fr_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wheel_rl_pub_, wheel_rr_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wheel_fl_pub_, wheel_fr_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace av_vehicle_interface

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<av_vehicle_interface::VehicleInterfaceNode>());
  rclcpp::shutdown();
  return 0;
}
