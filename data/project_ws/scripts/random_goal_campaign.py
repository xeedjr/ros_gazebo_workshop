#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
random_goal_campaign -- fly N random, collision-free goals and record how each
flight ends.

For each goal it:
  1. makes sure the drone is on the ground (lands it if airborne),
  2. samples a random goal with the random_goal rejection sampler,
  3. publishes it on /nav/goal (repeatedly, to beat the DDS discovery race),
  4. watches /nav/status until the flight reaches a terminal state or the
     per-goal timeout,
  5. records the outcome + final map-frame altitude.

Run inside the container with the stack up. Example:
    python3 random_goal_campaign.py -n 8 --seed 1 --z-min 1.5 --z-max 4.0
"""

import argparse
import math
import random
import sys
import time

# random_goal.py lives in the fpv_ardupilot package source tree.
sys.path.insert(0, '/root/data/project_ws/src/fpv_ardupilot/fpv_ardupilot')
from random_goal import GoalSampler, SamplerParams  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.time import Time  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402

# Status strings that mean the flight sequence has finished (nav_goal_node).
TERMINAL = [
    'landed', 'holding position (LOITER)',
    'takeoff timeout', 'ERROR:',
    '3-D planning FAILED', '3-D planner rejected', '3-D planner action server',
    'planning timeout', 'goal NOT reached',
]


def classify(status):
    if status is None:
        return 'TIMEOUT (no terminal status)'
    s = status
    if 'landed' in s:
        return 'ARRIVED + LANDED'
    if 'holding position (LOITER)' in s:
        return 'ARRIVED (holding)'
    if '3-D planning FAILED' in s:
        return 'PLAN FAILED'
    if 'takeoff timeout' in s:
        return 'TAKEOFF TIMEOUT'
    if 'planning timeout' in s:
        return 'TIMEOUT'
    if 'goal NOT reached' in s:
        return 'GOAL NOT REACHED'
    if '3-D planner rejected' in s:
        return 'REJECTED'
    if 'unavailable' in s:
        return 'SERVER UNAVAILABLE'
    if 'ERROR' in s:
        return 'ERROR'
    return 'OTHER: ' + s


class Campaign(Node):

    def __init__(self, params, n_goals, per_goal_timeout, seed):
        super().__init__('random_goal_campaign')
        self.n_goals = n_goals
        self.per_goal_timeout = per_goal_timeout
        self.sampler = GoalSampler(
            params, rng=random.Random(seed) if seed is not None else None)
        self._pub = self.create_publisher(PoseStamped, '/nav/goal', 10)
        self._status = None
        import threading
        self._lock = threading.Lock()
        self.create_subscription(String, '/nav/status', self._status_cb, 10)
        self._land_cli = self.create_client(Trigger, '/mav/land')
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self.results = []

    def _status_cb(self, msg):
        with self._lock:
            self._status = msg.data

    def status(self):
        with self._lock:
            return self._status

    def spin(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.1)

    def tf_z(self):
        try:
            tf = self._tf.lookup_transform(
                'map', 'base_link', Time(), timeout=Duration(seconds=0.5))
            return tf.transform.translation.z
        except Exception:                                    # noqa: BLE001
            return None

    def ensure_ground(self, timeout=60.0):
        """Land the drone if it is airborne; wait until it is settled."""
        z = self.tf_z()
        if z is not None and z < 0.5:
            return True
        if not self._land_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn('land service unavailable')
            return False
        self._land_cli.call_async(Trigger.Request())
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            z = self.tf_z()
            s = self.status() or ''
            if (z is not None and z < 0.5) or 'landed' in s:
                return True
        return False

    def wait_terminal(self, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            s = self.status()
            if s and any(t in s for t in TERMINAL):
                return s
        return self.status()

    def run(self):
        for i in range(1, self.n_goals + 1):
            if i > 1:
                # Stay AIRBORNE between goals. Landing wedges ArduPilot's
                # landed-state after the first flight: NAV_TAKEOFF is then
                # rejected (command=22 result=4) and even disarm fails
                # (command=400 result=4), so a per-goal ground restart is not
                # possible. Instead the copter holds one fixed cruise altitude
                # and every goal is flown at that same altitude, so
                # _ensure_altitude never re-triggers a takeoff.
                self.spin(2.0)

            x, y, z, margin, worst, attempts = self.sampler.sample()
            mx, my, mz = GoalSampler.to_map_frame(x, y, z)
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = mx
            msg.pose.position.y = my
            msg.pose.position.z = mz
            yaw = self.sampler.rng.uniform(-math.pi, math.pi)
            msg.pose.orientation.z = math.sin(yaw * 0.5)
            msg.pose.orientation.w = math.cos(yaw * 0.5)

            self.get_logger().info(
                '=== GOAL %d/%d: world (%.2f, %.2f, AGL %.2f) -> map '
                '(%.2f, %.2f, %.2f)  clearance %+.2f m (%s, %d att) ==='
                % (i, self.n_goals, x, y, z, mx, my, mz, margin, worst,
                   attempts))

            with self._lock:
                self._status = None
            # Publish until nav_goal_node ACKNOWLEDGES via /nav/status. A short
            # fixed burst can lose the DDS discovery race (a freshly started
            # node matches subscriptions slowly, and a VOLATILE publisher drops
            # messages sent before matching completes), silently dropping the
            # goal. Republishing until the first /nav/status message arrives is
            # robust against that. Treat a "busy" rejection as NOT-acked (the
            # previous goal is still finishing) and keep trying.
            t0 = time.time()
            acked = False
            while time.time() - t0 < 20.0:
                s = self.status()
                if s is not None and 'busy' not in s:
                    acked = True
                    break
                self._pub.publish(msg)
                rclpy.spin_once(self, timeout_sec=0.2)
            if not acked:
                self.get_logger().warn(
                    'goal %d: no /nav/status ack after 20 s of publishing -- '
                    'goal may have been dropped' % i)

            status = self.wait_terminal(self.per_goal_timeout)
            outcome = classify(status)
            z_final = self.tf_z()
            self.results.append({
                'goal': i, 'world': (x, y, z), 'map': (mx, my, mz),
                'margin': margin, 'nearest': worst, 'outcome': outcome,
                'final_status': status, 'z_final': z_final})
            self.get_logger().info(
                '=== GOAL %d DONE: %s  (final map z=%s) ==='
                % (i, outcome, ('%.2f' % z_final) if z_final is not None else '?'))

        self.get_logger().info('===== CAMPAIGN SUMMARY =====')
        for r in self.results:
            self.get_logger().info(
                'Goal %d: world (%.2f, %.2f, AGL %.2f) -> map (%.2f, %.2f) '
                'clearance %+.2f (%s) => %s'
                % (r['goal'], r['world'][0], r['world'][1], r['world'][2],
                   r['map'][0], r['map'][1], r['margin'], r['nearest'],
                   r['outcome']))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-n', '--goals', type=int, default=8)
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--timeout', type=float, default=260.0,
                    help='per-goal terminal wait (s)')
    ap.add_argument('--z-min', type=float, default=1.5)
    ap.add_argument('--z-max', type=float, default=4.0)
    ap.add_argument('--radius', type=float, default=19.0)
    ap.add_argument('--robot-radius', type=float, default=0.45)
    args = ap.parse_args()

    rclpy.init(args=[])
    params = SamplerParams(
        x_min=-args.radius, x_max=args.radius,
        y_min=-args.radius, y_max=args.radius,
        z_min=args.z_min, z_max=args.z_max,
        robot_radius=args.robot_radius)
    node = Campaign(params, args.goals, args.timeout, args.seed)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()