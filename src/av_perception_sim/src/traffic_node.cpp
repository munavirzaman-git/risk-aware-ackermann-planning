// Scripted traffic + simulated perception (the Phase 1 decision: ground truth + noise, no detector).
//
// Truth: every traffic vehicle's pose comes from the scenario script (av_local_planning::trafficPose),
// the single source of truth. Gazebo only DISPLAYS the cars: all of them are moved every tick with
// one batched /world/<world>/set_pose_vector request (gz-transport), so physics never decides where
// traffic goes, and the LiDAR still sees them.
// Set-up phase: the ego starts at rest, the scripts assume it is cruising. Until the ego reaches
// 95 % of the scenario speed (or 15 s pass), traffic is held at its scenario offset RELATIVE to the
// ego (unphysical, deliberate); then the script clock starts, shifted to where the ego is.
// Perception: noisy positions (sigma 0.15 m, 10 Hz) -> per-vehicle CV Kalman filter -> lane-following
// prediction with significance-gated lateral velocity (8 s), as validated in Phase 5 M1/M2. A CA filter
// runs beside each CV filter for manoeuvre evidence (published); with ca_when_braking, vehicles with
// braking evidence are predicted with lane-following constant acceleration (Phase 7 M3a).
//
//   sub  /ground_truth/odom              ego truth (scenario timing only; never used for perception)
//   pub  /perception/predicted_objects   av_interfaces/PredictedObjects (10 Hz)
//   pub  /traffic/ground_truth           av_interfaces/PredictedObjects, one state each (for monitors)
//   pub  /perception/markers             visualization_msgs/MarkerArray (cars, predictions, 2-sigma)

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

#include "av_interfaces/msg/predicted_objects.hpp"
#include "av_local_planning/road.hpp"
#include "av_local_planning/traffic.hpp"
#include "av_prediction/kalman_tracker.hpp"
#include "av_prediction/predictor.hpp"
#include "av_risk/maneuver_calibration.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace av_perception_sim
{

using av_local_planning::TrafficVehicle;

class TrafficNode : public rclcpp::Node
{
public:
  TrafficNode()
  : Node("traffic")
  {
    const std::vector<double> empty;
    const auto x = declare_parameter("road.x", empty);
    const auto y = declare_parameter("road.y", empty);
    const int lanes = static_cast<int>(declare_parameter("road.lanes", 2));
    const double lw = declare_parameter("road.lane_width", 3.5);
    const auto start = declare_parameter("road.start", std::vector<double>{0, 0, 0, 0});
    std::vector<Eigen::Vector2d> wp;
    for (std::size_t i = 0; i < x.size() && i < y.size(); ++i) {
      wp.emplace_back(x[i], y[i]);
    }
    road_ = std::make_unique<av_local_planning::Road>(
      av_local_planning::Road{av_core::ReferencePath(wp), lanes, lw});
    ego_s0_ = start.size() > 0 ? start[0] : 0.0;
    script_speed_ = start.size() > 3 ? start[3] : 0.0;
    auto arr = [&](const std::string & n) {return declare_parameter("road.traffic." + n, empty);};
    const auto lane0 = arr("lane0"), s0 = arr("s0"), v0 = arr("v0"), bt = arr("brake_time"),
      bd = arr("brake_decel"), ct = arr("change_time"), lane1 = arr("lane1"), cd = arr("change_duration"),
      len = arr("length"), wid = arr("width");
    for (std::size_t i = 0; i < s0.size(); ++i) {
      TrafficVehicle tv;
      tv.lane0 = static_cast<int>(lane0.at(i));
      tv.s0 = s0.at(i);
      tv.v0 = v0.at(i);
      tv.brake_time = bt.at(i) >= 1e8 ? std::numeric_limits<double>::infinity() : bt.at(i);
      tv.brake_decel = bd.at(i);
      tv.change_time = ct.at(i) >= 1e8 ? std::numeric_limits<double>::infinity() : ct.at(i);
      tv.lane1 = static_cast<int>(lane1.at(i));
      tv.change_duration = cd.at(i);
      tv.length = len.at(i);
      tv.width = wid.at(i);
      traffic_.push_back(tv);
    }
    world_ = declare_parameter("gazebo_world", std::string("empty_test"));
    meas_sigma_ = declare_parameter("measurement_sigma", 0.15);
    noise_ = std::normal_distribution<double>(0.0, meas_sigma_);
    updates_.assign(traffic_.size(), 0);
    for (std::size_t i = 0; i < traffic_.size(); ++i) {
      trackers_.emplace_back(av_prediction::MotionModel::CV, 1.0, meas_sigma_);
      ca_trackers_.emplace_back(av_prediction::MotionModel::CA, 2.0, meas_sigma_);
    }
    ca_when_braking_ = declare_parameter("ca_when_braking", false);
    horizon_ = declare_parameter("prediction_horizon", 8.0);
    trigger_ratio_ = declare_parameter("start_speed_ratio", 0.95);
    trigger_timeout_ = declare_parameter("start_timeout", 15.0);

    pred_pub_ = create_publisher<av_interfaces::msg::PredictedObjects>("/perception/predicted_objects", 10);
    truth_pub_ = create_publisher<av_interfaces::msg::PredictedObjects>("/traffic/ground_truth", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/perception/markers", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/ground_truth/odom", rclcpp::QoS(10),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mutex_);
        ego_x_ = m->pose.pose.position.x;
        ego_v_ = m->twist.twist.linear.x;
        have_ego_ = true;
      });
    gz_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.05),
        [this]() {onGazeboTick();});
    perception_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.1),
        [this]() {onPerceptionTick();});
    RCLCPP_INFO(get_logger(), "traffic: %zu vehicles, script starts when ego reaches %.1f m/s",
      traffic_.size(), trigger_ratio_ * script_speed_);
  }

private:
  // Truth pose of vehicle i now (handles the set-up phase).
  av_local_planning::TrafficPose truthPose(std::size_t i, double now_s, double ego_s, double ego_v)
  {
    if (!script_t0_) {
      if (!first_t_) {
        first_t_ = now_s;
      }
      if (ego_v >= trigger_ratio_ * script_speed_ || now_s - *first_t_ > trigger_timeout_) {
        script_t0_ = now_s;
        shift_ = ego_s - ego_s0_;
        RCLCPP_INFO(get_logger(), "traffic script started (ego at %.1f m, %.1f m/s)", ego_s, ego_v);
      }
    }
    if (!script_t0_) {   // set-up: hold the scenario offset relative to the ego
      auto p = av_local_planning::trafficPose(traffic_[i], *road_, 0.0);
      p.s += ego_s - ego_s0_;
      p.v = ego_v;
      return p;
    }
    auto p = av_local_planning::trafficPose(traffic_[i], *road_, now_s - *script_t0_);
    p.s += shift_;
    return p;
  }

  Eigen::Vector3d toWorld(const av_local_planning::TrafficPose & p) const
  {
    const auto r = road_->ref.at(p.s);
    return {r.x - std::sin(r.theta) * p.d, r.y + std::cos(r.theta) * p.d, r.theta + p.yaw};
  }

  void onGazeboTick()
  {
    double ego_s, ego_v;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (!have_ego_) {
        return;
      }
      ego_s = ego_x_;   // straight road along +x: s = x (scenario roads are straight)
      ego_v = ego_v_;
    }
    const double now_s = now().seconds();
    gz::msgs::Pose_V req;
    poses_.clear();
    for (std::size_t i = 0; i < traffic_.size(); ++i) {
      const auto tp = truthPose(i, now_s, ego_s, ego_v);
      poses_.push_back(tp);
      const auto w = toWorld(tp);
      auto * p = req.add_pose();
      p->set_name("traffic_" + std::to_string(i));
      p->mutable_position()->set_x(w.x());
      p->mutable_position()->set_y(w.y());
      p->mutable_position()->set_z(0.75);
      p->mutable_orientation()->set_z(std::sin(0.5 * w.z()));
      p->mutable_orientation()->set_w(std::cos(0.5 * w.z()));
    }
    if (world_.empty()) {   // CARLA (simulator:=carla): carla_bridge.py mirrors /traffic/ground_truth
      return;
    }
    gz::msgs::Boolean rep;
    bool result = false;
    if (!gz_.Request("/world/" + world_ + "/set_pose_vector", req, 100, rep, result) || !result) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "set_pose_vector failed (is Gazebo running?)");
    }
  }

  void onPerceptionTick()
  {
    if (poses_.size() != traffic_.size()) {
      return;
    }
    const auto stamp = now();
    const auto wall0 = std::chrono::steady_clock::now();
    av_interfaces::msg::PredictedObjects preds, truth;
    preds.header.stamp = truth.header.stamp = stamp;
    preds.header.frame_id = truth.header.frame_id = "map";
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(clear);
    int mid = 0;
    for (std::size_t i = 0; i < traffic_.size(); ++i) {
      const auto & tv = traffic_[i];
      const auto w = toWorld(poses_[i]);
      // truth (for monitors)
      av_interfaces::msg::PredictedObject t;
      t.id = static_cast<uint32_t>(i);
      t.length = tv.length;
      t.width = tv.width;
      av_interfaces::msg::PredictedState ts;
      ts.x = w.x();
      ts.y = w.y();
      ts.yaw = w.z();
      ts.vx = poses_[i].v * std::cos(w.z());
      ts.vy = poses_[i].v * std::sin(w.z());
      t.states.push_back(ts);
      truth.objects.push_back(t);
      // perception: noisy measurement -> Kalman filter -> prediction
      auto & trk = trackers_[i];
      auto & ca = ca_trackers_[i];
      if (trk.initialised()) {
        trk.predict(0.1);
        ca.predict(0.1);
      }
      const double zy = w.y() + noise_(rng_);   // explicit draw order (see Phase 7 M2 log)
      const double zx = w.x() + noise_(rng_);
      trk.update(zx, zy);
      ca.update(zx, zy);
      if (++updates_[i] < 10) {   // 1 s of tracking before predictions are published
        continue;
      }
      auto pred = av_prediction::predictLaneFollowing(trk, road_->ref, horizon_, 0.1, 0.05, 2.0, 2.0);
      const auto ev = av_risk::detectManeuver(trk, ca, pred.front().yaw);
      av_interfaces::msg::PredictedObject o;
      o.id = static_cast<uint32_t>(i);
      o.model = av_interfaces::msg::PredictedObject::MODEL_CONSTANT_VELOCITY;
      if (ca_when_braking_ && ev.lon) {   // braking evidence: lane-following constant acceleration
        pred = av_prediction::predictLaneFollowingCA(trk, ca, road_->ref, horizon_, 0.1, 0.05, 2.0, 2.0);
        o.model = av_interfaces::msg::PredictedObject::MODEL_CONSTANT_ACCELERATION;
      }
      o.maneuver_lon = ev.lon;
      o.maneuver_lat = ev.lat;
      o.length = tv.length;
      o.width = tv.width;
      visualization_msgs::msg::Marker line;
      line.header = preds.header;
      line.ns = "predictions";
      line.id = mid++;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.scale.x = 0.08;
      line.color.r = 0.2f;
      line.color.g = 0.5f;
      line.color.b = 1.0f;
      line.color.a = 0.8f;
      line.pose.orientation.w = 1.0;
      for (const auto & ps : pred) {
        av_interfaces::msg::PredictedState s;
        s.t = ps.t;
        s.x = ps.pos.x();
        s.y = ps.pos.y();
        s.yaw = ps.yaw;
        s.vx = ps.vel.x();
        s.vy = ps.vel.y();
        s.position_covariance = {ps.cov(0, 0), ps.cov(0, 1), ps.cov(1, 1)};
        o.states.push_back(s);
        geometry_msgs::msg::Point pt;
        pt.x = ps.pos.x();
        pt.y = ps.pos.y();
        pt.z = 0.1;
        line.points.push_back(pt);
        const int k = static_cast<int>(std::round(ps.t * 10));
        if (k == 10 || k == 30 || k == 50) {   // 2-sigma ellipses at 1, 3, 5 s
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(ps.cov);
          const auto ev = es.eigenvalues().cwiseMax(1e-6);
          const Eigen::Vector2d ax = es.eigenvectors().col(1);
          visualization_msgs::msg::Marker e;
          e.header = preds.header;
          e.ns = "uncertainty";
          e.id = mid++;
          e.type = visualization_msgs::msg::Marker::CYLINDER;
          e.pose.position.x = ps.pos.x();
          e.pose.position.y = ps.pos.y();
          e.pose.position.z = 0.05;
          const double yaw = std::atan2(ax.y(), ax.x());
          e.pose.orientation.z = std::sin(0.5 * yaw);
          e.pose.orientation.w = std::cos(0.5 * yaw);
          e.scale.x = 4.0 * std::sqrt(ev(1));
          e.scale.y = 4.0 * std::sqrt(ev(0));
          e.scale.z = 0.02;
          e.color.r = 0.2f;
          e.color.g = 0.5f;
          e.color.b = 1.0f;
          e.color.a = 0.25f;
          ma.markers.push_back(e);
        }
      }
      preds.objects.push_back(o);
      ma.markers.push_back(line);
    }
    pred_pub_->publish(preds);
    truth_pub_->publish(truth);
    marker_pub_->publish(ma);
    // A tick longer than its period makes every prediction stale (Phase 7 M4: the CA predictor once
    // took ~1.4 s per tick and predictions reached the planner ~1 s old). Never let that be silent.
    const double ms = 1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
    if (ms > 100.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "perception tick took %.0f ms (budget 100 ms)", ms);
    }
  }

  std::unique_ptr<av_local_planning::Road> road_;
  std::vector<TrafficVehicle> traffic_;
  std::vector<av_prediction::KalmanTracker> trackers_, ca_trackers_;
  bool ca_when_braking_{false};
  std::vector<int> updates_;
  std::vector<av_local_planning::TrafficPose> poses_;
  std::string world_;
  double meas_sigma_{0.15}, horizon_{8.0}, trigger_ratio_{0.95}, trigger_timeout_{15.0};
  double ego_s0_{0.0}, script_speed_{0.0}, shift_{0.0};
  std::optional<double> first_t_, script_t0_;
  std::mutex mutex_;
  double ego_x_{0.0}, ego_v_{0.0};
  bool have_ego_{false};
  std::mt19937 rng_{7};
  std::normal_distribution<double> noise_{0.0, 0.15};
  gz::transport::Node gz_;
  rclcpp::Publisher<av_interfaces::msg::PredictedObjects>::SharedPtr pred_pub_, truth_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr gz_timer_, perception_timer_;
};

}  // namespace av_perception_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<av_perception_sim::TrafficNode>());
  rclcpp::shutdown();
  return 0;
}
