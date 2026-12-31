#!/usr/bin/env python3
"""synthetic_traj_node -- parametric 3-D test trajectories (Phase A spike).

Publishes circle / figure-8 / altitude-ramp trajectories in the map frame on
``/traj3d/trajectory`` (``fpv_3d_nav/msg/Trajectory3D``, QoS RELIABLE +
TRANSIENT_LOCAL) so the ``mavlink_cmd_node`` LOCAL_NED position executor can be
exercised without a real planner (TRUE_3D_NAVIGATION_PLAN.md C5 / Phase A
task A3).

A trajectory is published on demand: every ``std_msgs/Empty`` on the trigger
topic (default ``/traj3d/trigger``) regenerates the configured shape with a
fresh ``header.stamp`` (t = 0 = now) and publishes it once. Arm / take off /
switch to GUIDED first, then trigger, so the executor (which requires armed +
GUIDED + a latched map origin) accepts the trajectory.

All geometry parameters are re-read on each trigger, so ``ros2 param set``
works live without restarting the node:

    shape             circle | figure8 | ramp        (default circle)
    topic             Trajectory3D publish topic     (default /traj3d/trajectory)
    trigger_topic     Empty trigger topic            (default /traj3d/trigger)
    dt                sample period [s]              (default 0.05)
    radius            circle radius / figure8 half-width [m]   (default 1.5)
    altitude          cruise altitude, map z [m]     (default 2.0)
    center_x          shape centre, map x [m]        (default 0.0)
    center_y          shape centre, map y [m]        (default 0.0)
    speed             tangential speed [m/s]         (default 0.5)
    duration          circle/figure8 duration [s]    (default 0 -> 2*pi*r/speed)
    ramp_z0           ramp start altitude [m]        (default 1.0)
    ramp_z1           ramp end altitude [m]          (default 3.0)
    ramp_duration     ramp duration [s]              (default 10.0)
    feedforward       populate vx/vy/vz              (default true)
    planner           planner id string              (default synthetic)
    publish_on_start  publish once at startup        (default false)

Note on the map frame: the executor resolves map z against the latched
map->base_link origin (the drone's position when SLAM started), so
``altitude`` is roughly "metres above the takeoff anchor". Keep shapes small
and slow for the first flights; the executor additionally clamps altitude,
horizontal radius and per-cycle setpoint deltas.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

from fpv_3d_nav.msg import Trajectory3D


class SyntheticTrajNode(Node):

    def __init__(self):
        super().__init__('synthetic_traj_node')

        self.declare_parameter('shape', 'circle')
        self.declare_parameter('topic', '/traj3d/trajectory')
        self.declare_parameter('trigger_topic', '/traj3d/trigger')
        self.declare_parameter('dt', 0.05)
        self.declare_parameter('radius', 1.5)
        self.declare_parameter('altitude', 2.0)
        self.declare_parameter('center_x', 0.0)
        self.declare_parameter('center_y', 0.0)
        self.declare_parameter('speed', 0.5)
        self.declare_parameter('duration', 0.0)
        self.declare_parameter('ramp_z0', 1.0)
        self.declare_parameter('ramp_z1', 3.0)
        self.declare_parameter('ramp_duration', 10.0)
        self.declare_parameter('feedforward', True)
        self.declare_parameter('planner', 'synthetic')
        self.declare_parameter('publish_on_start', False)

        topic = str(self.get_parameter('topic').value)
        # Match the executor subscription QoS (RELIABLE + TRANSIENT_LOCAL).
        qos = QoSProfile(depth=10,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self._pub = self.create_publisher(Trajectory3D, topic, qos)
        trigger = str(self.get_parameter('trigger_topic').value)
        self.create_subscription(Empty, trigger, self._trigger_cb, 10)

        if bool(self.get_parameter('publish_on_start').value):
            self._publish_once()

        self.get_logger().info(
            'synthetic_traj_node ready -- publishes on %s when triggered on %s '
            '(shape=%s)' % (topic, trigger, self.get_parameter('shape').value))

    # -- helpers ---------------------------------------------------------

    def _p(self, name):
        return self.get_parameter(name).value

    def _trigger_cb(self, _msg):
        self._publish_once()

    # -- trajectory generation -------------------------------------------

    def _generate(self, shape, dt):
        if shape == 'circle':
            return self._gen_circle(dt)
        if shape == 'figure8':
            return self._gen_figure8(dt)
        if shape == 'ramp':
            return self._gen_ramp(dt)
        raise ValueError('unknown shape "%s" (circle|figure8|ramp)' % shape)

    def _gen_circle(self, dt):
        radius = float(self._p('radius'))
        alt = float(self._p('altitude'))
        cx = float(self._p('center_x'))
        cy = float(self._p('center_y'))
        speed = max(float(self._p('speed')), 0.01)
        dur = float(self._p('duration'))
        if dur <= 0:
            dur = 2.0 * math.pi * radius / speed
        n = max(int(round(dur / dt)), 2)
        t = [i * dt for i in range(n + 1)]
        x, y, z = [], [], []
        for i in range(n + 1):
            th = 2.0 * math.pi * i / n
            x.append(cx + radius * math.cos(th))
            y.append(cy + radius * math.sin(th))
            z.append(alt)
        return t, x, y, z

    def _gen_figure8(self, dt):
        # Lemniscate of Gerono scaled by radius: x = A cos(th),
        # y = A sin(th)cos(th); crosses itself at the centre.
        radius = float(self._p('radius'))
        alt = float(self._p('altitude'))
        cx = float(self._p('center_x'))
        cy = float(self._p('center_y'))
        speed = max(float(self._p('speed')), 0.01)
        dur = float(self._p('duration'))
        if dur <= 0:
            dur = 4.0 * radius / speed  # approximate path length
        n = max(int(round(dur / dt)), 2)
        t = [i * dt for i in range(n + 1)]
        x, y, z = [], [], []
        for i in range(n + 1):
            th = 2.0 * math.pi * i / n
            x.append(cx + radius * math.cos(th))
            y.append(cy + radius * math.sin(th) * math.cos(th))
            z.append(alt)
        return t, x, y, z

    def _gen_ramp(self, dt):
        cx = float(self._p('center_x'))
        cy = float(self._p('center_y'))
        z0 = float(self._p('ramp_z0'))
        z1 = float(self._p('ramp_z1'))
        dur = max(float(self._p('ramp_duration')), dt)
        n = max(int(round(dur / dt)), 2)
        t = [i * dt for i in range(n + 1)]
        x, y, z = [], [], []
        for i in range(n + 1):
            f = i / n
            x.append(cx)
            y.append(cy)
            z.append(z0 + (z1 - z0) * f)
        return t, x, y, z

    @staticmethod
    def _velocities(t, x, y, z):
        """Central-difference velocities [m/s] + max speed magnitude."""
        n = len(t)
        vx, vy, vz = [0.0] * n, [0.0] * n, [0.0] * n
        max_vel = 0.0
        if n < 2:
            return vx, vy, vz, max_vel
        for i in range(n):
            if i == 0:
                j = 1
            elif i == n - 1:
                j = n - 2
            else:
                j = i - 1
            k = i + 1 if i < n - 1 else i
            denom = t[k] - t[j]
            if denom <= 1e-9:
                continue
            ax = (x[k] - x[j]) / denom
            ay = (y[k] - y[j]) / denom
            az = (z[k] - z[j]) / denom
            vx[i], vy[i], vz[i] = ax, ay, az
            sp = math.sqrt(ax * ax + ay * ay + az * az)
            if sp > max_vel:
                max_vel = sp
        return vx, vy, vz, max_vel

    # -- publish ----------------------------------------------------------

    def _publish_once(self):
        shape = str(self._p('shape')).lower()
        dt = max(float(self._p('dt')), 0.001)
        try:
            t, x, y, z = self._generate(shape, dt)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('synthetic traj generation failed: %s' % e)
            return
        vx, vy, vz, max_vel = self._velocities(t, x, y, z)

        msg = Trajectory3D()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.time_sec = t
        msg.x = x
        msg.y = y
        msg.z = z
        if bool(self._p('feedforward')):
            msg.vx = vx
            msg.vy = vy
            msg.vz = vz
        msg.max_vel = max_vel
        msg.planner = str(self._p('planner'))
        self._pub.publish(msg)
        self.get_logger().info(
            'published %s trajectory: %d samples, %.1f s, max_vel=%.2f m/s'
            % (shape, len(t), t[-1], max_vel))


def main(args=None):
    rclpy.init(args=args)
    node = SyntheticTrajNode()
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
