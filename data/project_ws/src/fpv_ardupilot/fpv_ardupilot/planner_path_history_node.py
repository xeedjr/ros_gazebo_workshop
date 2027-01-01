#!/usr/bin/env python3
"""planner_path_history_node -- keep every planned path visible in RViz.

path_planner_3d mirrors each successfully planned trajectory as a
nav_msgs/Path on /traj3d/path (transient_local, exactly one message per
plan). RViz's Path display only renders the latest message, so earlier
paths disappear as soon as a new plan arrives.

This node subscribes to that topic, keeps the most recent ``max_paths``
paths, and republishes all of them as a MarkerArray (one LINE_LIST per
path) on /traj3d/path_history -- rendered by the "Planner Path History"
display in fpv.rviz. Older paths fade (alpha gradient) so the newest plan
stands out; the array is rebuilt with a DELETEALL prefix on every new path
so the displayed set always matches the bounded history.
"""

from collections import deque

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from visualization_msgs.msg import Marker, MarkerArray


class PlannerPathHistoryNode(Node):

    def __init__(self):
        super().__init__('planner_path_history_node')
        self.declare_parameter('path_topic', '/traj3d/path')
        self.declare_parameter('history_topic', '/traj3d/path_history')
        self.declare_parameter('max_paths', 50)
        self.declare_parameter('line_width', 0.03)
        self.declare_parameter('fixed_frame', 'map')

        p = lambda n: self.get_parameter(n).value  # noqa: E731

        self._max_paths = max(1, int(p('max_paths')))
        self._line_width = float(p('line_width'))
        self._frame = str(p('fixed_frame'))
        self._paths = deque(maxlen=self._max_paths)

        # Match the planner's transient_local publisher so paths published
        # just before this node comes up are not missed.
        sub_qos = QoSProfile(
            depth=10, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Path, str(p('path_topic')), self._on_path, sub_qos)

        # transient_local so a late-starting RViz still gets the full history.
        pub_qos = QoSProfile(
            depth=1, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(
            MarkerArray, str(p('history_topic')), pub_qos)

        self.get_logger().info(
            'planner_path_history_node up: %s -> %s (max_paths=%d)'
            % (p('path_topic'), p('history_topic'), self._max_paths))

    def _on_path(self, msg):
        if len(msg.poses) < 2:
            return
        self._paths.append(msg)
        self._republish()

    def _republish(self):
        arr = MarkerArray()

        # Clear the previous set first so the display always matches the
        # bounded history (no stale trails after old paths are dropped).
        clear = Marker()
        clear.header.frame_id = self._frame
        clear.ns = 'path_history'
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        n = len(self._paths)
        for idx, path in enumerate(self._paths):
            m = Marker()
            m.header.frame_id = path.header.frame_id or self._frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'path_history'
            m.id = idx
            m.type = Marker.LINE_LIST
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = self._line_width
            # Recency gradient: oldest -> faint, newest -> fully opaque.
            frac = (idx + 1) / n
            m.color.r = 0.2
            m.color.g = 0.8
            m.color.b = 1.0
            m.color.a = 0.25 + 0.75 * frac
            pts = [ps.pose.position for ps in path.poses]
            for i in range(len(pts) - 1):
                m.points.append(pts[i])
                m.points.append(pts[i + 1])
            arr.markers.append(m)

        self._pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerPathHistoryNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()