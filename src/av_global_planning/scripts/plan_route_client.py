#!/usr/bin/env python3
"""Send a PlanRoute goal using the start and goal stored in a scenario file.

  ros2 run av_global_planning plan_route_client.py <scenario.yaml> [--current]

--current plans from the vehicle's current localisation pose instead of the scenario start.
Prints the same summary line as `hybrid_astar_benchmark --export`, for direct comparison.
"""

import math
import sys

import rclpy
import yaml
from av_interfaces.action import PlanRoute
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node


def pose(x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(0.5 * yaw)
    p.pose.orientation.w = math.cos(0.5 * yaw)
    return p


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    with open(sys.argv[1]) as f:
        sc = yaml.safe_load(f)['/**']['ros__parameters']['scenario']
    use_current = '--current' in sys.argv

    rclpy.init()
    node = Node('plan_route_client')
    client = ActionClient(node, PlanRoute, '/plan_route')
    if not client.wait_for_server(timeout_sec=10.0):
        node.get_logger().error('/plan_route action server not available')
        sys.exit(1)
    goal = PlanRoute.Goal()
    goal.goal = pose(*sc['goal'])
    goal.start = pose(*sc['start'])
    goal.use_current_pose = use_current
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if not handle.accepted:
        node.get_logger().error('goal rejected')
        sys.exit(1)
    res_future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, res_future)
    r = res_future.result().result
    print(f'ROS plan: success={int(r.success)} length={r.path.length:.6f} m '
          f'gears={r.path.gear_switches} expansions={r.expansions} points={len(r.path.points)} '
          f'time={r.planning_time_ms:.1f} ms  ({r.message})')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if r.success else 1)


if __name__ == '__main__':
    main()
