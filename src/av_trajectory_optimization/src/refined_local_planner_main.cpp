// Local planner node WITH trajectory refinement (Phase 6 M4): the same node class as
// av_local_planning's local_planner_node, plus a post-processing step:
//   refine the chosen candidate (CasADi/IPOPT, formulation v2) -> planner's own validate()
//   -> publish the refinement only if it passes, otherwise the sampled candidate.
// Parameters (in addition to the planner node's):
//   refine_mode        "triggered" (default) | "always" | "off"
//   trigger_jerk       [m/s^3] triggered mode: refine only candidates with a higher peak jerk (3.0)
//   solver_time_limit  [s] IPOPT CPU-time limit per solve (0.025); a timed-out solve is not used

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "av_local_planning/local_planner_node.hpp"
#include "av_trajectory_optimization/refinement.hpp"

using av_trajectory_optimization::RefinerConfig;
using av_trajectory_optimization::TrajectoryRefiner;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<av_local_planning::LocalPlannerNode>();
  const std::string mode = node->declare_parameter("refine_mode", std::string("triggered"));
  const double trigger = node->declare_parameter("trigger_jerk", 3.0);
  RefinerConfig rc;
  rc.wheelbase = node->get_parameter("vehicle.wheelbase").as_double();
  rc.delta_max = node->get_parameter("vehicle.max_steer").as_double();
  rc.rate_max = node->get_parameter("vehicle.max_steer_rate").as_double();
  rc.a_max = node->get_parameter("vehicle.max_accel").as_double();
  rc.b_max = node->get_parameter("vehicle.max_decel").as_double();
  rc.v_max = node->get_parameter("vehicle.max_speed").as_double();
  rc.ay_lim = node->get_parameter("planner.max_lat_accel").as_double();
  rc.max_cpu_time = node->declare_parameter("solver_time_limit", 0.025);

  struct Stats
  {
    std::mutex m;
    int attempted{0}, accepted{0};
    std::map<std::string, int> reasons;
    double max_ms{0.0};
  };
  auto stats = std::make_shared<Stats>();
  std::shared_ptr<TrajectoryRefiner> refiner;
  rclcpp::TimerBase::SharedPtr report;
  if (mode != "off") {
    const auto t0 = std::chrono::steady_clock::now();
    refiner = std::make_shared<TrajectoryRefiner>(rc);
    RCLCPP_INFO(node->get_logger(), "refinement: mode %s, trigger %.1f m/s^3, solver limit %.0f ms (built in %.1f s)",
      mode.c_str(), trigger, 1e3 * rc.max_cpu_time,
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    const double thr = mode == "triggered" ? trigger : 0.0;
    node->setPostProcess([refiner, stats, thr](const av_local_planning::PlanRecord & rec,
      std::vector<av_local_planning::TrajPoint> & out) {
        const auto o = av_trajectory_optimization::refineAndValidate(*refiner, rec, out, thr);
        std::lock_guard<std::mutex> lk(stats->m);
        if (o.attempted) {
          ++stats->attempted;
          stats->max_ms = std::max(stats->max_ms, o.solve_ms);
        }
        if (o.accepted) {
          ++stats->accepted;
        } else if (o.attempted) {
          ++stats->reasons[o.reason];
        }
        return o.accepted;
      });
    report = node->create_wall_timer(std::chrono::seconds(10), [node, stats]() {
          std::lock_guard<std::mutex> lk(stats->m);
          std::string r;
          for (const auto & [k, v] : stats->reasons) {
            r += " [" + k + "]=" + std::to_string(v);
          }
          RCLCPP_INFO(node->get_logger(), "refinement: %d/%d accepted, slowest solve %.1f ms%s",
          stats->accepted, stats->attempted, stats->max_ms, r.c_str());
        });
  } else {
    RCLCPP_INFO(node->get_logger(), "refinement: off (sampled candidates only)");
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
