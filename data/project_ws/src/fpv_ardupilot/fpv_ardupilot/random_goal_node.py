#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
random_goal_node -- sample random, collision-free goal poses for the drone.

Picks a goal by rejection sampling against the KNOWN world geometry
(ardupilot.sdf: column field, B7 test obstacles, cube_grid panel, ground --
see random_goal.py for the table), never against the live OctoMap: the
octree is blind to the thin columns until close approach, so known geometry
is the source of truth for goal placement (same rule the stack uses for
flight verification). The sampler guarantees the GOAL POINT is free with the
drone's clearance sphere (robot_radius, default 0.45 m == the 3-D planner's);
path safety stays with the planner + traj3d_audit.

Each sampled goal is published as a geometry_msgs/PoseStamped on the goal
topic (default /nav/goal, frame 'map', position.z = altitude AGL) exactly
like a manual/RViz goal, so nav_goal_node runs the usual arm -> takeoff ->
navigate flow on it.

Interfaces
----------
Service:
    /random_goal/sample   std_srvs/srv/Trigger
                          sample one goal, publish it (when publish_enabled),
                          respond with a human-readable summary
Published:
    /random_goal/goal     geometry_msgs/PoseStamped  last sampled goal
                          (transient local -- late subscribers still get it)
    /nav/goal             geometry_msgs/PoseStamped  the goal itself
                          (suppressed when publish_enabled := false)

Parameters
----------
Sampling (world frame; see random_goal.SamplerParams):
    x_min/x_max/y_min/y_max   region bounds (default +-19 == column field)
    z_min/z_max               altitude band, m AGL (default 1.0 .. 4.0)
    robot_radius              clearance sphere radius, m (default 0.45)
    min_goal_dist/spawn_x/spawn_y
                              reject goals nearer than min_goal_dist to the
                              spawn point (default 2.0 m from world (-2, 0))
    max_attempts              rejection cap per sample (default 200)
Node behaviour:
    goal_topic                default /nav/goal
    publish_enabled           false = dry run: sample + log + echo, do NOT
                              publish to goal_topic (safe with the stack up)
    auto_interval_s           > 0: also publish a new random goal every this
                              many seconds. nav_goal_node ignores goals while
                              busy, so this behaves as "try every interval,
                              fly when idle". Default 0 (service-only).
    random_yaw/fixed_yaw      true: uniform random yaw; false: use fixed_yaw
    seed                      0 = system entropy; > 0 reproducible sequence
    goal_frame                frame_id written into the goal (default 'map')

Examples
--------
    # one-shot: print goals without publishing anything
    ros2 run fpv_ardupilot random_goal_node --ros-args \
        -p publish_enabled:=false -p auto_interval_s:=2

    # sample + send a goal (drone flies it via nav_goal_node)
    ros2 service call /random_goal/sample std_srvs/srv/Trigger
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger

from fpv_ardupilot.random_goal import GoalSampler, SamplerParams


class RandomGoalNode(Node):

    def __init__(self):
        super().__init__('random_goal_node')

        # ---- sampling parameters (world frame; see random_goal.py) -------
        self.declare_parameter('x_min', -19.0)
        self.declare_parameter('x_max', 19.0)
        self.declare_parameter('y_min', -19.0)
        self.declare_parameter('y_max', 19.0)
        self.declare_parameter('z_min', 1.0)        # m AGL
        self.declare_parameter('z_max', 4.0)        # m AGL
        self.declare_parameter('robot_radius', 0.45)
        self.declare_parameter('min_goal_dist', 2.0)
        self.declare_parameter('spawn_x', -2.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('max_attempts', 200)

        # ---- node behaviour ----------------------------------------------
        self.declare_parameter('goal_topic', '/nav/goal')
        self.declare_parameter('echo_topic', '/random_goal/goal')
        self.declare_parameter('publish_enabled', True)
        self.declare_parameter('auto_interval_s', 0.0)
        self.declare_parameter('random_yaw', True)
        self.declare_parameter('fixed_yaw', 0.0)
        self.declare_parameter('seed', 0)
        self.declare_parameter('goal_frame', 'map')

        p = lambda n: self.get_parameter(n).value

        self._rng_seed = int(p('seed'))
        import random
        self._rng = (random.Random(self._rng_seed)
                     if self._rng_seed > 0 else random.Random())

        # transient local so `ros2 topic echo /random_goal/goal` started
        # later still sees the last sampled goal
        echo_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._echo_pub = self.create_publisher(
            PoseStamped, p('echo_topic'), echo_qos)
        self._goal_pub = self.create_publisher(
            PoseStamped, p('goal_topic'), 10)

        self.create_service(Trigger, '/random_goal/sample', self._on_sample)

        interval = float(p('auto_interval_s'))
        if interval > 0.0:
            self.create_timer(interval, self._auto_tick)

        self.get_logger().info(
            'random_goal_node ready -- region world x[%.1f,%.1f] y[%.1f,%.1f], '
            'AGL [%.1f,%.1f] m, robot_radius %.2f m; goal_topic=%s '
            'publish_enabled=%s auto_interval_s=%.1f (sample: ros2 service '
            'call /random_goal/sample std_srvs/srv/Trigger)'
            % (p('x_min'), p('x_max'), p('y_min'), p('y_max'),
               p('z_min'), p('z_max'), p('robot_radius'),
               p('goal_topic'), p('publish_enabled'), interval))

    # ------------------------------------------------------------------ #
    def _params(self):
        """Fresh SamplerParams from the current parameter values (re-read per
        sample, like goal_bridge_node re-reads its altitude)."""
        p = lambda n: self.get_parameter(n).value
        return SamplerParams(
            x_min=float(p('x_min')), x_max=float(p('x_max')),
            y_min=float(p('y_min')), y_max=float(p('y_max')),
            z_min=float(p('z_min')), z_max=float(p('z_max')),
            robot_radius=float(p('robot_radius')),
            min_goal_dist=float(p('min_goal_dist')),
            spawn_x=float(p('spawn_x')), spawn_y=float(p('spawn_y')),
            max_attempts=int(p('max_attempts')))

    def _yaw(self):
        if self.get_parameter('random_yaw').value:
            return self._rng.uniform(-math.pi, math.pi)
        return float(self.get_parameter('fixed_yaw').value)

    def _sample_once(self):
        """Sample one goal, build + publish the PoseStamped. Returns the
        Trigger.Response (success/message)."""
        p = lambda n: self.get_parameter(n).value
        sampler = GoalSampler(self._params(), rng=self._rng)
        try:
            x, y, z, margin, worst, attempts = sampler.sample()
        except ValueError as e:
            self.get_logger().error('sampling failed: %s' % e)
            return Trigger.Response(success=False, message=str(e))

        mx, my, mz = GoalSampler.to_map_frame(x, y, z)
        msg = PoseStamped()
        msg.header.frame_id = p('goal_frame')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = mx
        msg.pose.position.y = my
        msg.pose.position.z = mz
        yaw = self._yaw()
        msg.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.orientation.w = math.cos(yaw * 0.5)

        self._echo_pub.publish(msg)
        published = bool(p('publish_enabled'))
        if published:
            self._goal_pub.publish(msg)

        self.get_logger().info(
            'random goal: world (%.2f, %.2f, AGL %.2f) -> %s (%.2f, %.2f, %.2f)'
            '  clearance %+.2f m (nearest: %s, %d attempt%s)%s'
            % (x, y, z, p('goal_topic'), mx, my, mz, margin, worst, attempts,
               '' if attempts == 1 else 's',
               '' if published else '  [publish_enabled=false: NOT sent]'))

        return Trigger.Response(
            success=True,
            message=('world (%.2f, %.2f, AGL %.2f) -> map (%.2f, %.2f, %.2f), '
                     'clearance %+.2f m (nearest: %s)%s'
                     % (x, y, z, mx, my, mz, margin, worst,
                        '' if published else ' [not published]')))

    def _on_sample(self, req, resp):
        return self._sample_once()

    def _auto_tick(self):
        self._sample_once()


def main(args=None):
    rclpy.init(args=args)
    node = RandomGoalNode()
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