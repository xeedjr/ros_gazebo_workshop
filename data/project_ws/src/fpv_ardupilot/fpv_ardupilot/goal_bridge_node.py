#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
goal_bridge_node -- let RViz's "2D Goal Pose" tool fly the drone.

RViz's SetGoal tool publishes ``geometry_msgs/PoseStamped`` on ``/goal_pose``
(x, y and yaw from the click/drag; z is always 0 -- the tool is 2-D).
``nav_goal_node`` consumes ``geometry_msgs/PoseStamped`` on ``/nav/goal``,
where ``z`` is the target altitude AGL. This node converts one into the other:

    /goal_pose (RViz SetGoal tool)  ->  /nav/goal (nav_goal_node)

Altitude is not clickable in RViz, so it comes from the ``altitude``
parameter (m AGL, default 1.0). The parameter is re-read per message, so
``ros2 param set /goal_bridge_node altitude 2.0`` takes effect on the next
click without a restart. The value is written into position.z unchanged;
``nav_goal_node`` clamps it to [min_alt, max_alt] and falls back to its
cruise_alt for z < 0.05.

A ROS 2 topic carries exactly one message type: /goal_pose is PoseStamped
(what RViz's SetGoal tool publishes), so this node subscribes to that type
only. To send a goal from the CLI, publish the same type:

    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
      "{header: {frame_id: map}, pose: {position: {x: 0.0, y: 2.0}}}"

QoS: default (reliable, volatile, keep last 10) on both sides -- matches RViz
and nav_goal_node. One goal at a time is enforced by nav_goal_node (a goal
arriving mid-flight is rejected with a "busy" status), so the bridge neither
queues nor rate-limits.
"""

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped


class GoalBridgeNode(Node):

    def __init__(self):
        super().__init__('goal_bridge_node')

        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('nav_goal_topic', '/nav/goal')
        self.declare_parameter('altitude', 1.0)       # m AGL, written into z
        self.declare_parameter('fallback_frame', 'map')

        p = lambda n: self.get_parameter(n).value

        self._pub = self.create_publisher(PoseStamped, p('nav_goal_topic'), 10)
        # RViz's SetGoal tool publishes PoseStamped on /goal_pose; a topic has
        # exactly one type, so subscribe to that type (not the covariant one).
        self.create_subscription(
            PoseStamped, p('goal_topic'), self._cb, 10)

        self.get_logger().info(
            'goal_bridge_node ready -- %s (PoseStamped) -> %s (PoseStamped), '
            'altitude %.1f m AGL '
            '(change live: ros2 param set /goal_bridge_node altitude <m>)'
            % (p('goal_topic'), p('nav_goal_topic'), p('altitude')))

    # -- callback (main thread) ------------------------------------------
    def _cb(self, msg):
        out = PoseStamped()
        # RViz stamps clicks with its Fixed Frame (map in fpv.rviz); keep it so
        # nav_goal_node's frame warning still catches a changed Fixed Frame.
        out.header.frame_id = (msg.header.frame_id
                               or self.get_parameter('fallback_frame').value)
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.position.x = msg.pose.position.x
        out.pose.position.y = msg.pose.position.y
        # The 2-D click carries no meaningful z -- inject the altitude.
        out.pose.position.z = float(self.get_parameter('altitude').value)
        out.pose.orientation = msg.pose.orientation
        self._pub.publish(out)
        self.get_logger().info(
            'goal forwarded: x=%.2f y=%.2f z=%.2f frame=%s -> %s'
            % (msg.pose.position.x, msg.pose.position.y, out.pose.position.z,
               out.header.frame_id,
               self.get_parameter('nav_goal_topic').value))


def main(args=None):
    rclpy.init(args=args)
    node = GoalBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()