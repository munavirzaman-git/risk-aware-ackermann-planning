// Plain local planner node (sampled Frenet candidates only); the node itself is
// include/av_local_planning/local_planner_node.hpp.

#include <memory>

#include "av_local_planning/local_planner_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<av_local_planning::LocalPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
