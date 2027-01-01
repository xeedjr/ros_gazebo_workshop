#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
nav_goal_node -- turn a single goal pose into a complete autonomous flight.

Publish a geometry_msgs/PoseStamped on ``/nav/goal`` (frame ``map``) and this
node runs the whole sequence against the FPV ArduPilot SITL drone:

    arm  ->  take off to the goal altitude  ->  switch to GUIDED
         ->  /traj3d/plan action (OMPL over the live OctoMap, goal in the
            map frame; z = ground_z + AGL per section 4.6)
            planning-failure recovery: after plan_fail_turn_threshold
            consecutive failures the copter turns plan_turn_deg degrees
            IN PLACE (/mav/yaw -> MAV_CMD_CONDITION_YAW relative offset) so
            the front camera observes -- and SLAM maps -- a new sector, then
            re-plans (up to plan_turn_max turns per goal)
         ->  the planner publishes Trajectory3D on /traj3d/trajectory and
            the mavlink_cmd_node executor streams it (LOCAL_NED position)
         ->  while executing, every OctoMap update re-requests the plan
            (replan_on_map_update) so the path tracks the live map
         ->  goal check (xy / z tolerances via TF map->base_link)
         ->  LOITER hold (or land when auto_land)

Why a separate node: the 3-D planner action only produces a trajectory; it
does not arm the copter, climb to cruise altitude, or hold position
afterwards. This node is the missing glue so that "send one pose, drone
flies there" actually works end to end. (The former Nav2 2-D
NavigateToPose path was removed 2026-12-30; true 3-D planning is the only
mode.)

Interfaces
----------
Subscribed:
    /nav/goal      geometry_msgs/PoseStamped   target pose (x, y metres,
                                               z = altitude AGL metres,
                                               quaternion = desired yaw)
    /mav/rel_alt   std_msgs/Float32            current altitude AGL (m),
                                               published by mavlink_cmd_node
    /octomap_binary octomap_msgs/Octomap       live map -- updates trigger
                                               in-flight replanning
    /mav/move       geometry_msgs/Vector3      manual override -- stops
                                               replanning for this goal
Published:
    /nav/status    std_msgs/String             human-readable progress text
    /mav/takeoff   std_msgs/Float32            climb target AGL (m)
    /mav/mode      std_msgs/String             GUIDED / LOITER
    /mav/yaw       std_msgs/Float32            in-place yaw turn command
                                               (degrees, + = clockwise;
                                               consumed by mavlink_cmd_node)
Called:
    /mav/arm       std_srvs/srv/SetBool        arm the copter
    /mav/land      std_srvs/srv/Trigger        land (only when auto_land)
Action clients:
    /traj3d/plan        fpv_3d_nav/action/PlanPath

Parameters:
    goal_topic, status_topic, plan_action, arm_service,
    land_service, takeoff_topic, mode_topic, rel_alt_topic,
    yaw_topic                -- interface names
    min_alt / max_alt        clamp for the commanded altitude (m AGL)
    cruise_alt               altitude used when the goal z is ~0
    alt_tolerance            how close to goal altitude counts as reached (m)
    goal_tol_xy              3-D mode: horizontal goal-reached tolerance (m)
    ground_z                 3-D mode: map-frame z of the ground (m, section
                             4.6; goal map z = ground_z + AGL)
    plan_timeout             3-D mode: PlanPath goal field (s); 0 = planner
                             default
    plan_retries             extra PlanPath requests after a failure before
                             giving up (the planner also replans internally
                             with inflated clearance on collisions)
    plan_retry_delay         seconds between planning retries
    plan_fail_turn_threshold consecutive planning failures that trigger the
                             in-place recovery turn (0 disables the turn)
    plan_turn_deg            in-place recovery turn angle [deg]; + =
                             clockwise (ArduPilot NED yaw convention)
    plan_turn_max            maximum recovery turns per goal (0 = unlimited;
                             nav_timeout still ends the navigation)
    plan_turn_settle         seconds to hold after the turn before re-planning
                             (lets the front camera / SLAM map the new
                             sector); 0 = re-plan immediately
    settle_timeout           3-D mode: extra seconds after trajectory end to
                             reach the goal before declaring failure
    takeoff_timeout / nav_timeout              watchdogs (s)
    auto_land                land instead of holding after arrival (bool)
    goal_frame               expected frame_id of the goal (warn otherwise)
    replan_on_map_update     re-request the plan while executing whenever the
                             OctoMap updates (new path from the current pose)
    octomap_topic            map-update source watched for replanning
    replan_min_interval      minimum seconds between replan requests
    replan_max               maximum replans per goal (0 = unlimited)

Threading: the main thread spins the node (subscriptions + future
completion); each goal runs in a daemon worker thread that drives the
sequence with async calls and future polling (no blocking calls). One
goal flies at a time, but LAST CLICK WINS: a goal arriving while busy
replaces the in-progress navigation -- the worker notices at its next
checkpoint, holds position (LOITER) and starts the new goal from the
current pose (no more "busy: goal ignored" rejections).
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, Vector3
from octomap_msgs.msg import Octomap
from std_msgs.msg import String, Float32
from std_srvs.srv import SetBool, Trigger
from fpv_3d_nav.action import PlanPath
from action_msgs.msg import GoalStatus

from rclpy.action import ActionClient

from tf2_ros import Buffer, TransformListener
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class NavGoalNode(Node):

    def __init__(self):
        super().__init__('nav_goal_node')

        # ---- interface names -------------------------------------------
        self.declare_parameter('goal_topic', '/nav/goal')
        self.declare_parameter('status_topic', '/nav/status')
        self.declare_parameter('plan_action', '/traj3d/plan')
        self.declare_parameter('arm_service', '/mav/arm')
        self.declare_parameter('land_service', '/mav/land')
        self.declare_parameter('takeoff_topic', '/mav/takeoff')
        self.declare_parameter('mode_topic', '/mav/mode')
        self.declare_parameter('rel_alt_topic', '/mav/rel_alt')
        self.declare_parameter('yaw_topic', '/mav/yaw')
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('traj_duration_topic', '/traj3d/duration')

        # ---- flight tuning ---------------------------------------------
        self.declare_parameter('min_alt', 0.8)
        self.declare_parameter('max_alt', 10.0)
        self.declare_parameter('cruise_alt', 2.0)
        self.declare_parameter('alt_tolerance', 0.30)
        self.declare_parameter('goal_tol_xy', 0.4)
        self.declare_parameter('ground_z', 0.0)
        self.declare_parameter('plan_timeout', 0.0)
        self.declare_parameter('plan_retries', 2)
        self.declare_parameter('plan_retry_delay', 2.0)
        # --- planning-failure recovery turn --------------------------------
        # After this many CONSECUTIVE PlanPath failures the copter turns
        # plan_turn_deg degrees IN PLACE (so the front-facing stereo camera
        # observes -- and RTAB-Map maps -- a new sector) and re-plans. This
        # is the "planner failed N times -> rotate -> try again" behaviour.
        self.declare_parameter('plan_fail_turn_threshold', 3)
        self.declare_parameter('plan_turn_deg', 90.0)
        # Maximum recovery turns per goal; 0 = unlimited (nav_timeout still
        # ends the navigation).
        self.declare_parameter('plan_turn_max', 0)
        # Seconds to hold position after the turn before re-planning, so the
        # camera/SLAM can map the new heading first. 0 = re-plan immediately.
        self.declare_parameter('plan_turn_settle', 1.0)
        self.declare_parameter('settle_timeout', 10.0)
        self.declare_parameter('takeoff_timeout', 40.0)
        self.declare_parameter('nav_timeout', 240.0)
        self.declare_parameter('auto_land', False)

        # ---- replanning on map update ----------------------------------
        self.declare_parameter('replan_on_map_update', True)
        self.declare_parameter('octomap_topic', '/octomap_binary')
        self.declare_parameter('replan_min_interval', 1.0)
        self.declare_parameter('replan_max', 0)   # 0 = unlimited
        # When a map-update replan FAILS (a new obstacle appeared on the
        # current path and no collision-free route was found), hold position
        # instead of continuing to fly the now-invalid previous trajectory
        # (2026-12-31 crash: the copter flew the stale path into a column
        # that had just been mapped). Set false to restore the old
        # "continue on the previous trajectory" behaviour.
        self.declare_parameter('stop_on_replan_failure', True)

        p = lambda n: self.get_parameter(n).value

        # ---- publishers / clients --------------------------------------
        self._status_pub = self.create_publisher(String, p('status_topic'), 10)
        self._takeoff_pub = self.create_publisher(Float32, p('takeoff_topic'), 10)
        self._mode_pub = self.create_publisher(String, p('mode_topic'), 10)
        self._yaw_pub = self.create_publisher(Float32, p('yaw_topic'), 10)

        self._arm_cli = self.create_client(SetBool, p('arm_service'))
        self._land_cli = self.create_client(Trigger, p('land_service'))
        self._plan_cli = ActionClient(self, PlanPath, p('plan_action'))
        # TF map->base_link for the goal-reached check.
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ---- state ------------------------------------------------------
        self._rel_alt = None            # latest altitude AGL from mavlink_cmd
        self._alt_lock = threading.Lock()
        self._busy = False
        self._busy_lock = threading.Lock()
        self._traj_eta = None           # executor expected exec duration [s]
        self._eta_lock = threading.Lock()
        self._map_ver = 0               # OctoMap update counter
        self._map_lock = threading.Lock()
        self._manual_takeover = False   # /mav/move seen during this goal
        # Last-click-wins goal replacement (guarded by _busy_lock): a goal
        # arriving mid-navigation is stored here; the worker consumes it at
        # its next checkpoint and restarts with it.
        self._pending_goal = None
        self._replace_requested = False

        self.create_subscription(
            Float32, p('rel_alt_topic'), self._rel_alt_cb, 10)
        self.create_subscription(
            PoseStamped, p('goal_topic'), self._goal_cb, 10)
        # Expected execution duration published by the mavlink_cmd_node
        # 3-D executor (turn-in-place time included) so the arrival
        # deadline below is not too tight. TRANSIENT_LOCAL so a late
        # join still receives the latest value.
        _dur_qos = QoSProfile(depth=1,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            Float32, p('traj_duration_topic'), self._traj_eta_cb, _dur_qos)
        # Live-map updates trigger in-flight replanning (the planner plans
        # from the current pose, so a fresh plan continues the flight from
        # wherever the copter is). Same QoS the 3-D planner uses for the
        # same topic (RELIABLE + TRANSIENT_LOCAL).
        self.create_subscription(
            Octomap, p('octomap_topic'), self._octomap_cb, _dur_qos)
        # Manual override guard: /mav/move cancels the executor in
        # mavlink_cmd_node; stop replanning so hand-flying is not fought.
        self.create_subscription(
            Vector3, '/mav/move', self._manual_move_cb, 10)

        self.get_logger().info(
            'nav_goal_node ready (3-D mode) -- publish a PoseStamped on %s '
            'to fly (cruise_alt=%.1f m, auto_land=%s)'
            % (p('goal_topic'), p('cruise_alt'), p('auto_land')))

    # ------------------------------------------------------------------ #
    # callbacks (main thread)
    # ------------------------------------------------------------------ #
    def _rel_alt_cb(self, msg):
        with self._alt_lock:
            self._rel_alt = float(msg.data)

    def _traj_eta_cb(self, msg):
        with self._eta_lock:
            self._traj_eta = float(msg.data)

    def _octomap_cb(self, msg):
        with self._map_lock:
            self._map_ver += 1

    def _get_map_ver(self):
        with self._map_lock:
            return self._map_ver

    def _manual_move_cb(self, msg):
        # Manual takeover wins: no further replans for the current goal.
        if not self._manual_takeover:
            self._manual_takeover = True
            self.get_logger().info(
                'manual /mav/move received -- replanning disabled for this '
                'goal')

    def _goal_cb(self, msg):
        with self._busy_lock:
            if self._busy:
                # Last click wins: replace the in-progress navigation instead
                # of rejecting the goal. The worker picks the replacement up
                # at its next checkpoint, holds position (LOITER) and starts
                # the new goal from the current pose. Repeated clicks keep
                # overwriting the pending goal (the last one flies).
                self._pending_goal = msg
                self._replace_requested = True
                self.get_logger().info(
                    'goal received -- replacing the in-progress navigation '
                    '(x=%.2f y=%.2f z=%.2f)'
                    % (msg.pose.position.x, msg.pose.position.y,
                       msg.pose.position.z))
                self._status('new goal -- cancelling current navigation')
                return
            # Fresh start: drop any stale replacement state (e.g. a goal that
            # arrived in the instant the previous worker was shutting down).
            self._pending_goal = None
            self._replace_requested = False
            self._busy = True

        self.get_logger().info(
            'goal received: frame=%s x=%.2f y=%.2f z=%.2f'
            % (msg.header.frame_id, msg.pose.position.x,
               msg.pose.position.y, msg.pose.position.z))
        t = threading.Thread(target=self._run_goal, args=(msg,), daemon=True)
        t.start()

    def _take_replacement(self):
        """Consume a pending goal replacement, if one was requested.

        Returns the replacement PoseStamped (or None when no replacement is
        pending). The flag and the goal are consumed atomically, so a worker
        checkpoint never sees a flag without its goal.
        """
        with self._busy_lock:
            if not self._replace_requested:
                return None
            self._replace_requested = False
            goal = self._pending_goal
            self._pending_goal = None
            return goal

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

    def _get_traj_eta(self):
        with self._eta_lock:
            return self._traj_eta

    def _wait_traj_eta(self, timeout=2.0):
        """Wait briefly for the executor's expected-duration message.

        Returns the latest /traj3d/duration value (or None if it never
        arrives). The executor publishes it when it accepts a trajectory;
        a short wait here avoids racing the action result against that
        publish.
        """
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self._get_traj_eta() is not None:
                return self._get_traj_eta()
            time.sleep(0.05)
        return self._get_traj_eta()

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

    def _turn_in_place(self, deg):
        """Command an in-place yaw turn of ``deg`` degrees (+ = clockwise).

        Published on ``yaw_topic`` as a std_msgs/Float32; mavlink_cmd_node
        turns it into a MAV_CMD_CONDITION_YAW relative-offset command, which
        ArduPilot executes from the CURRENT heading while GUIDED position
        hold keeps the copter in place. The front-facing stereo camera then
        observes (and RTAB-Map maps) the new sector before the next plan.
        """
        self._yaw_pub.publish(Float32(data=float(deg)))
        self.get_logger().info(
            '[nav] in-place turn commanded: %+.0f deg (published on %s)'
            % (deg, self.get_parameter('yaw_topic').value))

    def _ensure_altitude(self, alt):
        """Climb to ``alt`` metres AGL if needed.

        Returns True when the copter is at (or above) the target altitude,
        False on takeoff timeout -- the caller then holds in LOITER.
        """
        p = lambda n: self.get_parameter(n).value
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
                return False
            self._status('at altitude %.1f m' % alt)
        else:
            self._status('already at altitude %.1f m' % cur)
        return True

    def _lookup_map_pos(self):
        """Latest map->base_link translation as (x, y, z), or None."""
        if self._tf_buffer is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                self.get_parameter('goal_frame').value, 'base_link',
                Time(), timeout=Duration(seconds=0.05))
        except Exception:                                     # noqa: BLE001
            return None
        t = tf.transform.translation
        return (t.x, t.y, t.z)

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

    def _try_replan(self, plan_goal):
        """Re-request the PlanPath goal on the updated map.

        The planner starts from the copter's CURRENT map-frame pose, so the
        new trajectory continues the flight from wherever the copter is; the
        executor picks it up directly from /traj3d/trajectory (the previous
        trajectory keeps being flown until the new one arrives, so the
        flight never pauses for the replan). Returns (ok, trajectory|None).
        """
        with self._eta_lock:
            self._traj_eta = None   # ignore the previous trajectory's duration
        try:
            plan_goal.goal.header.stamp = self.get_clock().now().to_msg()
            send_fut = self._plan_cli.send_goal_async(plan_goal)
            goal_handle = self._wait_future(send_fut, 15.0,
                                            'replan acceptance')
            if not goal_handle.accepted:
                return False, None
            result_fut = goal_handle.get_result_async()
            t0 = time.monotonic()
            while not result_fut.done():
                if time.monotonic() - t0 > 15.0:
                    goal_handle.cancel_goal_async()
                    return False, None
                time.sleep(0.1)
            result = result_fut.result()
            if (result.status == GoalStatus.STATUS_SUCCEEDED
                    and result.result is not None and result.result.success):
                return True, result.result.trajectory
            return False, None
        except Exception as e:                                    # noqa: BLE001
            self.get_logger().warn('replan error: %s' % e)
            return False, None

    # ------------------------------------------------------------------ #
    # the flight sequence (worker thread)
    # ------------------------------------------------------------------ #
    def _run_goal(self, goal_msg):
        """Run the navigation sequence; when the goal was replaced mid-flight
        (last click wins), restart with the pending replacement goal."""
        goal = goal_msg
        try:
            while True:
                replaced = self._run_navigation(goal)
                if not replaced:
                    break
                nxt = self._take_replacement()
                if nxt is None:
                    break
                goal = nxt
                self.get_logger().info(
                    'navigation replaced -- new goal x=%.2f y=%.2f z=%.2f'
                    % (nxt.pose.position.x, nxt.pose.position.y,
                       nxt.pose.position.z))
                self._status('navigation replaced -- flying new goal')
        finally:
            with self._busy_lock:
                self._busy = False

    def _run_navigation(self, goal_msg):
        """3-D flow: arm -> takeoff -> OMPL PlanPath -> executor streaming ->
        goal check -> LOITER hold / land (plan section 4.2 C4, 4.6).

        Returns True when a replacement goal was requested mid-flight (the
        caller restarts with it), False otherwise."""
        p = lambda n: self.get_parameter(n).value
        nav_start = time.monotonic()
        self._manual_takeover = False
        try:
            frame = goal_msg.header.frame_id
            if frame and frame != p('goal_frame'):
                self.get_logger().warn(
                    'goal frame_id="%s" != expected "%s" -- the 3-D planner '
                    'plans in the map frame; results may be wrong'
                    % (frame, p('goal_frame')))

            # 1. arm -----------------------------------------------------
            self._status('arming')
            self._call_arm()
            self._status('armed')

            # 2. resolve target altitude (z = AGL, section 4.6) ----------
            agl = goal_msg.pose.position.z
            if agl < 0.05:
                agl = p('cruise_alt')
            agl = max(p('min_alt'), min(p('max_alt'), agl))
            ground_z = p('ground_z')
            goal_map = (goal_msg.pose.position.x,
                        goal_msg.pose.position.y,
                        ground_z + agl)

            # 3. take off if needed --------------------------------------
            if not self._ensure_altitude(agl):
                self._set_mode('LOITER')
                return False
            if self._take_replacement() is not None:
                # A replacement arrived during the climb: hold and restart.
                self._set_mode('LOITER')
                return True

            # 4. plan + fly ----------------------------------------------
            self._status('requesting 3-D trajectory to (%.2f, %.2f, %.2f) map'
                         % goal_map)
            self._set_mode('GUIDED')

            if not self._plan_cli.wait_for_server(timeout_sec=10.0):
                self._status('3-D planner action server %s unavailable'
                             % self._plan_cli.srv_name)
                self._set_mode('LOITER')
                return False

            plan_goal = PlanPath.Goal()
            plan_goal.goal.header.frame_id = p('goal_frame')
            plan_goal.goal.header.stamp = self.get_clock().now().to_msg()
            plan_goal.goal.pose.position.x = goal_map[0]
            plan_goal.goal.pose.position.y = goal_map[1]
            plan_goal.goal.pose.position.z = goal_map[2]
            # Pass the goal yaw through (the planner ignores orientation in
            # v1, but the message carries it); sanitise an invalid quaternion.
            q = goal_msg.pose.orientation
            if abs(q.w) < 1e-3 and abs(q.x) < 1e-3 and abs(q.z) < 1e-3 and abs(q.y) < 1e-3:
                plan_goal.goal.pose.orientation = self._quaternion_from_yaw(0.0)
            else:
                plan_goal.goal.pose.orientation = q
            plan_goal.goal_tolerance_xy = p('goal_tol_xy')
            plan_goal.goal_tolerance_z = p('alt_tolerance')
            plan_goal.plan_timeout = p('plan_timeout')

            # Planning with bounded retries AND an in-place turn recovery
            # ("planner failed N times -> rotate -> try again"):
            # - the planner itself replans with inflated clearance when its
            #   post-check finds collisions (path_planner_3d
            #   replan_max_attempts);
            # - this loop re-requests the plan (fresh OctoMap snapshot each
            #   time) so a transient failure does not immediately abort;
            # - after plan_fail_turn_threshold CONSECUTIVE failures the
            #   copter turns plan_turn_deg degrees IN PLACE (/mav/yaw ->
            #   MAV_CMD_CONDITION_YAW) so the front camera observes -- and
            #   SLAM maps -- a new sector, then re-plans with a fresh retry
            #   budget (up to plan_turn_max turns; nav_timeout is the hard
            #   cap on the whole sequence).
            max_retries = int(p('plan_retries'))
            retry_delay = float(p('plan_retry_delay'))
            turn_threshold = int(p('plan_fail_turn_threshold'))
            turn_deg = float(p('plan_turn_deg'))
            turn_max = int(p('plan_turn_max'))
            turn_settle = float(p('plan_turn_settle'))
            plan_deadline = nav_start + float(p('nav_timeout'))
            with self._eta_lock:
                self._traj_eta = None   # fresh goal: ignore stale duration
            result = None
            consecutive_failures = 0
            turns_done = 0
            attempts_since_turn = 0
            total_attempts = 0
            while True:
                if time.monotonic() > plan_deadline:
                    self._status('3-D planning gave up -- nav_timeout reached '
                                 '(%d planning attempt(s), %d recovery turn(s))'
                                 % (total_attempts, turns_done))
                    self._set_mode('LOITER')
                    return False
                attempts_since_turn += 1
                total_attempts += 1
                send_fut = self._plan_cli.send_goal_async(plan_goal)
                goal_handle = self._wait_future(send_fut, 15.0, 'plan acceptance')
                if not goal_handle.accepted:
                    self._status('3-D planner rejected the goal')
                    self._set_mode('LOITER')
                    return False

                self._status('planner accepted -- solving')
                result_fut = goal_handle.get_result_async()
                t0 = time.monotonic()
                while not result_fut.done():
                    if time.monotonic() - t0 > p('nav_timeout'):
                        self.get_logger().warn('planning timeout -- cancelling')
                        goal_handle.cancel_goal_async()
                        self._status('planning timeout')
                        self._set_mode('LOITER')
                        return False
                    if self._take_replacement() is not None:
                        # New goal while the planner is solving: cancel the
                        # request, hold position, restart with the new goal.
                        goal_handle.cancel_goal_async()
                        self._set_mode('LOITER')
                        return True
                    time.sleep(0.2)

                result = result_fut.result()
                if (result.status == GoalStatus.STATUS_SUCCEEDED
                        and result.result is not None and result.result.success):
                    break
                msg = (result.result.message
                       if result.result is not None else 'no result')
                consecutive_failures += 1

                # --- recovery: turn in place after N consecutive failures --
                # Turn recovery is active while the threshold has not been
                # reached AND we have not exhausted plan_turn_max turns.
                turn_available = (turn_threshold > 0
                                  and abs(turn_deg) > 1e-6
                                  and (turn_max <= 0 or turns_done < turn_max))
                if turn_available and consecutive_failures >= turn_threshold:
                    turns_done += 1
                    consecutive_failures = 0
                    attempts_since_turn = 0
                    self._status(
                        '3-D planning FAILED %d time(s) in a row: %s -- '
                        'turning %.0f deg in place (recovery turn %d%s), '
                        'then re-planning'
                        % (turn_threshold, msg, turn_deg, turns_done,
                           '' if turn_max <= 0 else '/%d' % turn_max))
                    self._turn_in_place(turn_deg)
                    if turn_settle > 0.0:
                        time.sleep(turn_settle)
                    if self._take_replacement() is not None:
                        self._set_mode('LOITER')
                        return True
                    continue

                if turn_available:
                    # Recovery enabled but the threshold is not reached yet:
                    # keep retrying (paced by retry_delay) so the threshold
                    # can be reached; do NOT give up on the plain budget.
                    self._status(
                        '3-D planning FAILED (status=%d): %s -- retrying '
                        '(%d/%d toward in-place turn) in %.1f s'
                        % (result.status, msg, consecutive_failures,
                           turn_threshold, retry_delay))
                    time.sleep(retry_delay)
                    if self._take_replacement() is not None:
                        self._set_mode('LOITER')
                        return True
                    continue

                # --- no turn available: plain bounded retries, then give up -
                if attempts_since_turn <= max_retries:
                    self._status('3-D planning FAILED (status=%d): %s -- '
                                 'retrying (%d/%d) in %.1f s'
                                 % (result.status, msg, attempts_since_turn,
                                    max_retries, retry_delay))
                    time.sleep(retry_delay)
                    if self._take_replacement() is not None:
                        self._set_mode('LOITER')
                        return True
                else:
                    self._status('3-D planning FAILED (status=%d): %s -- holding'
                                 % (result.status, msg))
                    self._set_mode('LOITER')
                    return False

            traj = result.result.trajectory
            t_end = traj.time_sec[-1] if traj.time_sec else 0.0
            # The forward-only executor adds turn-in-place time, so its
            # expected wall-clock duration can exceed the planner's t_end.
            # Use the larger of the two for the arrival deadline.
            eta = self._wait_traj_eta()
            exec_time = max(t_end, eta) if eta is not None else t_end
            total_wait = exec_time + p('settle_timeout')
            self._status('trajectory ready (%d samples, %.1f s traj, ~%.1f s '
                         'exec) -- executing'
                         % (len(traj.time_sec), t_end, exec_time))

            # 5. wait for execution, then check the goal via TF -----------
            # While waiting, every OctoMap update re-requests the plan from
            # the CURRENT position (replan_on_map_update): the executor keeps
            # flying the previous trajectory until the new one is delivered.
            # A manual /mav/move stops replanning (manual override wins).
            tol_xy = p('goal_tol_xy')
            tol_z = p('alt_tolerance')
            settle_timeout = float(p('settle_timeout'))
            deadline = time.monotonic() + total_wait
            # hard cap on the whole navigation (nav_timeout semantics), so
            # deadline extensions from repeated replans cannot run forever
            hard_deadline = nav_start + float(p('nav_timeout'))
            reached = False
            pos = None

            replan_enabled = bool(p('replan_on_map_update'))
            replan_min_interval = float(p('replan_min_interval'))
            replan_max = int(p('replan_max'))
            stop_on_replan_failure = bool(p('stop_on_replan_failure'))
            replans_done = 0
            last_replan = time.monotonic()
            map_ver_at_plan = self._get_map_ver()

            while time.monotonic() < deadline:
                if self._take_replacement() is not None:
                    # New goal mid-flight: hold position; the replacement
                    # navigation replans from the current pose.
                    self._set_mode('LOITER')
                    return True
                pos = self._lookup_map_pos()
                if pos is not None:
                    d_xy = math.hypot(pos[0] - goal_map[0],
                                      pos[1] - goal_map[1])
                    if d_xy <= tol_xy and abs(pos[2] - goal_map[2]) <= tol_z:
                        reached = True
                        break

                if (replan_enabled and not self._manual_takeover
                        and (replan_max <= 0 or replans_done < replan_max)
                        and time.monotonic() - last_replan
                        >= replan_min_interval):
                    if self._get_map_ver() != map_ver_at_plan:
                        self._status('map updated -- replanning from current '
                                     'position')
                        ok, new_traj = self._try_replan(plan_goal)
                        replans_done += 1
                        last_replan = time.monotonic()
                        # absorb map updates that arrived during the solve
                        map_ver_at_plan = self._get_map_ver()
                        if ok and new_traj is not None and new_traj.time_sec:
                            t_end = new_traj.time_sec[-1]
                            eta = self._wait_traj_eta(1.0)
                            exec_time = (max(t_end, eta)
                                         if eta is not None else t_end)
                            # extend the arrival deadline, but never beyond
                            # the overall nav_timeout
                            deadline = min(last_replan + exec_time
                                           + settle_timeout, hard_deadline)
                            self._status('replanned (%d samples, %.1f s '
                                         'traj) -- executing'
                                         % (len(new_traj.time_sec), t_end))
                        else:
                            if stop_on_replan_failure:
                                # A new obstacle appeared on the current path
                                # and the planner found no collision-free
                                # route from here. The previous trajectory is
                                # now known-invalid -- do NOT keep flying it
                                # into the obstacle. Hold position instead.
                                self.get_logger().warn(
                                    '[nav] map-update replan FAILED -- '
                                    'HOLDING (obstacle avoidance); refusing to '
                                    'continue on the previous trajectory')
                                self._status(
                                    'replan failed -- HOLDING (new obstacle on '
                                    'path, no valid route); re-send goal')
                                self._set_mode('LOITER')
                                return False
                            self._status('replan failed -- continuing on the '
                                         'previous trajectory')
                time.sleep(0.2)

            # 6. finish --------------------------------------------------
            if reached:
                self._status('ARRIVED at goal')
                if p('auto_land'):
                    self._status('landing')
                    self._call_land()
                    self._status('landed')
                else:
                    self._set_mode('LOITER')
                    self._status('holding position (LOITER)')
            else:
                if pos is not None:
                    d_xy = math.hypot(pos[0] - goal_map[0],
                                      pos[1] - goal_map[1])
                    self._status('goal NOT reached within %.0f s '
                                 '(xy err %.2f m, z err %.2f m) -- holding'
                                 % (total_wait,
                                    d_xy, abs(pos[2] - goal_map[2])))
                else:
                    self._status('goal NOT reached -- no TF feedback -- holding')
                self._set_mode('LOITER')

        except Exception as e:                                    # noqa: BLE001
            self.get_logger().error('3-D nav goal aborted: %s' % e)
            self._status('ERROR: %s' % e)
            try:
                self._set_mode('LOITER')
            except Exception:                                     # noqa: BLE001
                pass
            return False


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