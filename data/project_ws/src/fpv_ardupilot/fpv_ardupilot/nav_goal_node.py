#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
nav_goal_node -- turn a single goal pose into a complete autonomous flight.

Publish a geometry_msgs/PoseStamped on ``/nav/goal`` (frame ``map``) and this
node runs the whole sequence against the FPV ArduPilot SITL drone:

    arm  ->  take off to the goal altitude  ->  switch to GUIDED
         ->  Nav2 NavigateToPose (x, y, yaw)  ->  LOITER hold (or land)

Why a separate node: Nav2's ``navigate_to_pose`` action only produces a
velocity command; it does not arm the copter, climb to cruise altitude, or
hold position afterwards. This node is the missing glue so that "send one
pose, drone flies there" actually works end to end.

Interfaces
----------
Subscribed:
    /nav/goal      geometry_msgs/PoseStamped   target pose (x, y metres,
                                               z = altitude AGL metres,
                                               quaternion = desired yaw)
    /mav/rel_alt   std_msgs/Float32            current altitude AGL (m),
                                               published by mavlink_cmd_node
Published:
    /nav/status    std_msgs/String             human-readable progress text
    /mav/takeoff   std_msgs/Float32            climb target AGL (m)
    /mav/mode      std_msgs/String             GUIDED / LOITER
Called:
    /mav/arm       std_srvs/srv/SetBool        arm the copter
    /mav/land      std_srvs/srv/Trigger        land (only when auto_land)
Action client:
    /navigate_to_pose   nav2_msgs/action/NavigateToPose

Parameters:
    goal_topic, status_topic, navigate_action, arm_service, land_service,
    takeoff_topic, mode_topic, rel_alt_topic   -- interface names
    min_alt / max_alt        clamp for the commanded altitude (m AGL)
    cruise_alt               altitude used when the goal z is ~0
    alt_tolerance            how close to goal altitude counts as reached (m)
    takeoff_timeout / nav_timeout              watchdogs (s)
    auto_land                land instead of holding after arrival (bool)
    goal_frame               expected frame_id of the goal (warn otherwise)

Threading: the main thread spins the node (subscriptions + future
completion); each goal runs in a daemon worker thread that drives the
sequence with async calls and future polling (no blocking calls). Only one
goal at a time -- a goal arriving while busy is rejected with a status.
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Float32
from std_srvs.srv import SetBool, Trigger
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

from rclpy.action import ActionClient


class NavGoalNode(Node):

    def __init__(self):
        super().__init__('nav_goal_node')

        # ---- interface names -------------------------------------------
        self.declare_parameter('goal_topic', '/nav/goal')
        self.declare_parameter('status_topic', '/nav/status')
        self.declare_parameter('navigate_action', '/navigate_to_pose')
        self.declare_parameter('arm_service', '/mav/arm')
        self.declare_parameter('land_service', '/mav/land')
        self.declare_parameter('takeoff_topic', '/mav/takeoff')
        self.declare_parameter('mode_topic', '/mav/mode')
        self.declare_parameter('rel_alt_topic', '/mav/rel_alt')
        self.declare_parameter('goal_frame', 'map')

        # ---- flight tuning ---------------------------------------------
        self.declare_parameter('min_alt', 0.8)
        self.declare_parameter('max_alt', 10.0)
        self.declare_parameter('cruise_alt', 2.0)
        self.declare_parameter('alt_tolerance', 0.30)
        self.declare_parameter('takeoff_timeout', 40.0)
        self.declare_parameter('nav_timeout', 240.0)
        self.declare_parameter('auto_land', False)

        p = lambda n: self.get_parameter(n).value

        # ---- publishers / clients --------------------------------------
        self._status_pub = self.create_publisher(String, p('status_topic'), 10)
        self._takeoff_pub = self.create_publisher(Float32, p('takeoff_topic'), 10)
        self._mode_pub = self.create_publisher(String, p('mode_topic'), 10)

        self._arm_cli = self.create_client(SetBool, p('arm_service'))
        self._land_cli = self.create_client(Trigger, p('land_service'))
        self._nav_cli = ActionClient(self, NavigateToPose, p('navigate_action'))

        # ---- state ------------------------------------------------------
        self._rel_alt = None            # latest altitude AGL from mavlink_cmd
        self._alt_lock = threading.Lock()
        self._busy = False
        self._busy_lock = threading.Lock()

        self.create_subscription(
            Float32, p('rel_alt_topic'), self._rel_alt_cb, 10)
        self.create_subscription(
            PoseStamped, p('goal_topic'), self._goal_cb, 10)

        self.get_logger().info(
            'nav_goal_node ready -- publish a PoseStamped on %s to fly '
            '(cruise_alt=%.1f m, auto_land=%s)'
            % (p('goal_topic'), p('cruise_alt'), p('auto_land')))

    # ------------------------------------------------------------------ #
    # callbacks (main thread)
    # ------------------------------------------------------------------ #
    def _rel_alt_cb(self, msg):
        with self._alt_lock:
            self._rel_alt = float(msg.data)

    def _goal_cb(self, msg):
        with self._busy_lock:
            if self._busy:
                self.get_logger().warn(
                    'goal ignored -- a navigation is already in progress')
                self._status('busy: navigation already in progress')
                return
            self._busy = True

        self.get_logger().info(
            'goal received: frame=%s x=%.2f y=%.2f z=%.2f'
            % (msg.header.frame_id, msg.pose.position.x,
               msg.pose.position.y, msg.pose.position.z))
        t = threading.Thread(target=self._run_goal, args=(msg,), daemon=True)
        t.start()

    # ------------------------------------------------------------------ #
    # helpers
    # ------------------------------------------------------------------ #
    def _status(self, text):
        self.get_logger().info('[nav] %s' % text)
        self._status_pub.publish(String(data=text))

    def _get_rel_alt(self):
        with self._alt_lock:
            return self._rel_alt

    def _wait_future(self, fut, timeout, what):
        """Poll an rclpy future from the worker thread without blocking."""
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError('timeout waiting for %s' % what)
            time.sleep(0.1)
        return fut.result()

    def _call_arm(self, timeout=10.0):
        if not self._arm_cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('arm service %s unavailable'
                               % self._arm_cli.srv_name)
        req = SetBool.Request()
        req.data = True
        fut = self._arm_cli.call_async(req)
        resp = self._wait_future(fut, timeout, 'arm')
        if not resp.success:
            raise RuntimeError('arm failed: %s' % resp.message)

    def _call_land(self, timeout=10.0):
        if not self._land_cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('land service %s unavailable'
                               % self._land_cli.srv_name)
        fut = self._land_cli.call_async(Trigger.Request())
        resp = self._wait_future(fut, timeout, 'land')
        if not resp.success:
            raise RuntimeError('land failed: %s' % resp.message)

    def _set_mode(self, mode):
        self._mode_pub.publish(String(data=mode))

    @staticmethod
    def _yaw_from_quaternion(q):
        # yaw of a quaternion (z-up, RH)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _quaternion_from_yaw(yaw):
        q = PoseStamped().pose.orientation
        q.z = math.sin(yaw * 0.5)
        q.w = math.cos(yaw * 0.5)
        return q

    # ------------------------------------------------------------------ #
    # the flight sequence (worker thread)
    # ------------------------------------------------------------------ #
    def _run_goal(self, goal_msg):
        p = lambda n: self.get_parameter(n).value
        try:
            frame = goal_msg.header.frame_id
            if frame and frame != p('goal_frame'):
                self.get_logger().warn(
                    'goal frame_id="%s" != expected "%s" -- Nav2 plans in the '
                    'costmap global frame; results may be wrong'
                    % (frame, p('goal_frame')))

            # 1. arm -----------------------------------------------------
            self._status('arming')
            self._call_arm()
            self._status('armed')

            # 2. resolve target altitude ---------------------------------
            alt = goal_msg.pose.position.z
            if alt < 0.05:
                alt = p('cruise_alt')
            alt = max(p('min_alt'), min(p('max_alt'), alt))

            # 3. take off if needed --------------------------------------
            tol = p('alt_tolerance')
            cur = self._get_rel_alt()
            if cur is None:
                self._status('waiting for altitude telemetry')
                t0 = time.monotonic()
                while self._get_rel_alt() is None and time.monotonic() - t0 < 5.0:
                    time.sleep(0.1)
                cur = self._get_rel_alt()
            if cur is None:
                cur = 0.0  # no telemetry yet; assume on the ground

            if cur < alt - tol:
                self._status('taking off to %.1f m (now %.1f m)' % (alt, cur))
                self._takeoff_pub.publish(Float32(data=alt))
                t0 = time.monotonic()
                while time.monotonic() - t0 < p('takeoff_timeout'):
                    a = self._get_rel_alt()
                    if a is not None and a >= alt - tol:
                        break
                    time.sleep(0.2)
                else:
                    a = self._get_rel_alt()
                    self._status('takeoff timeout (alt=%.1f m)'
                                 % (a if a is not None else -1.0))
                    self._set_mode('LOITER')
                    return
                self._status('at altitude %.1f m' % alt)
            else:
                self._status('already at altitude %.1f m' % cur)

            # 4. navigate ------------------------------------------------
            self._status('navigating to (%.2f, %.2f)'
                         % (goal_msg.pose.position.x, goal_msg.pose.position.y))
            self._set_mode('GUIDED')

            if not self._nav_cli.wait_for_server(timeout_sec=10.0):
                self._status('Nav2 action server unavailable')
                self._set_mode('LOITER')
                return

            nav_goal = NavigateToPose.Goal()
            nav_goal.pose.header.frame_id = p('goal_frame')
            nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
            # nav_goal.pose is a PoseStamped -> its .pose is the geometry Pose
            nav_goal.pose.pose.position.x = goal_msg.pose.position.x
            nav_goal.pose.pose.position.y = goal_msg.pose.position.y
            nav_goal.pose.pose.position.z = 0.0   # Nav2 is 2-D; altitude is held
            # Respect the goal yaw, but sanitise an invalid quaternion.
            q = goal_msg.pose.orientation
            if abs(q.w) < 1e-3 and abs(q.x) < 1e-3 and abs(q.z) < 1e-3 and abs(q.y) < 1e-3:
                yaw = 0.0
            else:
                yaw = self._yaw_from_quaternion(q)
            nav_goal.pose.pose.orientation = self._quaternion_from_yaw(yaw)

            send_fut = self._nav_cli.send_goal_async(nav_goal)
            goal_handle = self._wait_future(send_fut, 15.0, 'goal acceptance')
            if not goal_handle.accepted:
                self._status('Nav2 rejected the goal')
                self._set_mode('LOITER')
                return

            self._status('Nav2 accepted -- following path')
            result_fut = goal_handle.get_result_async()
            t0 = time.monotonic()
            while not result_fut.done():
                if time.monotonic() - t0 > p('nav_timeout'):
                    self.get_logger().warn('navigation timeout -- cancelling')
                    goal_handle.cancel_goal_async()
                    self._status('navigation timeout')
                    self._set_mode('LOITER')
                    return
                time.sleep(0.2)

            result = result_fut.result()
            status = result.status

            # 5. finish --------------------------------------------------
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._status('ARRIVED at goal')
                if p('auto_land'):
                    self._status('landing')
                    self._call_land()
                    self._status('landed')
                else:
                    self._set_mode('LOITER')
                    self._status('holding position (LOITER)')
            elif status == GoalStatus.STATUS_CANCELED:
                self._status('navigation canceled')
                self._set_mode('LOITER')
            else:
                self._status('navigation FAILED (status=%d) -- holding' % status)
                self._set_mode('LOITER')

        except Exception as e:                                    # noqa: BLE001
            self.get_logger().error('nav goal aborted: %s' % e)
            self._status('ERROR: %s' % e)
            try:
                self._set_mode('LOITER')
            except Exception:                                     # noqa: BLE001
                pass
        finally:
            with self._busy_lock:
                self._busy = False


def main(args=None):
    rclpy.init(args=args)
    node = NavGoalNode()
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