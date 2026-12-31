#!/usr/bin/env python3
"""planner_status_node -- planner/nav status as RViz text markers.

RViz has no native text display, so this node aggregates the navigation
status sources and republishes them as TEXT_VIEW_FACING markers, rendered
by the "Planner Status" MarkerArray display in fpv.rviz:

  - ``/nav/status`` (std_msgs/String from nav_goal_node): the full goal
    flow -- arming, takeoff, "planner accepted -- solving",
    "3-D planning FAILED (status=N): <reason>", "ARRIVED at goal",
    "goal NOT reached (xy err ...)" -- i.e. exactly why a goal did or
    did not work.
  - process liveness of the goal chain (Jazzy's rclcpp_action exposes no
    topic endpoints, so liveness = node existence in the graph):
    ``path_planner_3d`` (3-D OMPL planner) and ``nav_goal_node`` (the
    orchestrator that receives /nav/goal). A dead node shows as OFFLINE (red).

Markers follow the drone (TF ``map -> base_link``, 1.2 m above it;
fallback: map origin + 3 m) and republish at 2 Hz so RViz always shows
the latest state. Colours: red = failure/unavailable, green = arrived/
online, yellow = in progress, grey = idle/no data.
"""

import time

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.time import Time

from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# Colour constants (RGBA floats).
_RED = (1.0, 0.15, 0.15, 1.0)
_GREEN = (0.25, 1.0, 0.25, 1.0)
_YELLOW = (1.0, 0.9, 0.2, 1.0)
_GREY = (0.65, 0.65, 0.65, 1.0)

# Keyword classification of /nav/status texts, checked in this order.
_FAIL_KEYS = ('fail', 'error', 'reject', 'timeout', 'not reached',
              'unavailable', 'abort')
_OK_KEYS = ('arrived', 'landed', 'holding')
_BUSY_KEYS = ('cancel', 'arm', 'taking off', 'takeoff', 'solving',
              'requesting', 'executing', 'navigating', 'landing',
              'accepted', 'altitude', 'waiting')


def _classify(text):
    low = text.lower()
    if any(k in low for k in _FAIL_KEYS):
        return _RED
    if any(k in low for k in _OK_KEYS):
        return _GREEN
    if any(k in low for k in _BUSY_KEYS):
        return _YELLOW
    return _GREY


def _truncate(text, n=64):
    return text if len(text) <= n else text[:n - 3] + '...'


class PlannerStatusNode(Node):

    def __init__(self):
        super().__init__('planner_status_node')
        self.declare_parameter('status_topic', '/nav/status')
        self.declare_parameter('marker_topic', '/planner_status')
        self.declare_parameter('planner_node', 'path_planner_3d')
        self.declare_parameter('goal_node', 'nav_goal_node')
        self.declare_parameter('update_rate', 2.0)
        self.declare_parameter('text_height', 0.25)
        self.declare_parameter('follow_robot', True)
        self.declare_parameter('fixed_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('robot_z_offset', 1.2)
        self.declare_parameter('fallback_position', [0.0, 0.0, 3.0])

        p = lambda n: self.get_parameter(n).value  # noqa: E731

        self._last_status = ''
        self._last_status_t = None
        self._fixed_frame = p('fixed_frame')

        self.create_subscription(
            String, p('status_topic'), self._on_status, 10)
        self._marker_pub = self.create_publisher(
            MarkerArray, p('marker_topic'), 10)

        self._tf_buffer = None
        if p('follow_robot'):
            try:
                self._tf_buffer = Buffer()
                self._tf_listener = TransformListener(self._tf_buffer, self)
            except Exception as e:                            # noqa: BLE001
                self.get_logger().warn(
                    'TF unavailable (%s) -- markers stay at the fallback '
                    'position' % e)
                self._tf_buffer = None

        self.create_timer(1.0 / max(0.2, p('update_rate')), self._publish)
        self.get_logger().info(
            'planner_status_node up: %s -> %s (follows %s)'
            % (p('status_topic'), p('marker_topic'), p('robot_frame')))

    def _on_status(self, msg):
        self._last_status = msg.data
        self._last_status_t = time.monotonic()

    def _robot_position(self):
        """(x, y, z+offset) of the drone in the fixed frame, or None."""
        if self._tf_buffer is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                self._fixed_frame,
                self.get_parameter('robot_frame').value,
                Time(), timeout=Duration(seconds=0.05))
        except Exception:                                     # noqa: BLE001
            return None
        t = tf.transform.translation
        return (t.x, t.y,
                t.z + self.get_parameter('robot_z_offset').value)

    def _node_alive(self, node_name):
        """True if the named node exists in the graph.

        ``get_node_names_and_namespaces()`` returns bare names (no leading
        '/'), so strip it from the parameter before comparing.
        """
        target = node_name.lstrip('/')
        try:
            for name, _ns in self.get_node_names_and_namespaces():
                if name == target:
                    return True
        except Exception:                                     # noqa: BLE001
            pass
        return False

    def _publish(self):
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        base = self._robot_position()
        if base is None:
            base = tuple(p('fallback_position'))

        lines = []  # (text, colour)

        # Line 1: latest nav/orchestration status, with staleness age.
        if self._last_status:
            age = time.monotonic() - self._last_status_t
            lines.append((
                'NAV (%.0fs ago): %s'
                % (age, _truncate(self._last_status)),
                _classify(self._last_status)))
        else:
            lines.append((
                'NAV: no status yet -- publish a goal on /nav/goal',
                _GREY))

        # Lines 2-3: liveness of the goal chain. Jazzy's rclcpp_action
        # exposes no topic endpoints for actions (verified on this stack:
        # /traj3d/plan/goal etc. never appear in the graph), so liveness
        # = the hosting node existing in the node graph.
        for label, node_name in (('3D PLANNER ', p('planner_node')),
                                 ('GOAL ORCH   ', p('goal_node'))):
            alive = self._node_alive(node_name)
            lines.append((
                '%s: %s' % (label, 'ONLINE' if alive else 'OFFLINE'),
                _GREEN if alive else _RED))

        height = p('text_height')
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        for i, (text, colour) in enumerate(lines):
            m = Marker()
            m.header.frame_id = self._fixed_frame
            m.header.stamp = now
            m.ns = 'planner_status'
            m.id = i
            m.type = Marker.TEXT_VIEW_FACING
            m.action = Marker.ADD
            m.pose.position.x = base[0]
            m.pose.position.y = base[1]
            m.pose.position.z = base[2] + i * (height + 0.10)
            m.pose.orientation.w = 1.0
            m.scale.x = 1.0
            m.scale.y = 1.0
            m.scale.z = height
            m.color.r, m.color.g, m.color.b, m.color.a = colour
            m.lifetime = Duration(sec=5, nanosec=0)
            m.text = text
            arr.markers.append(m)

        self._marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerStatusNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
