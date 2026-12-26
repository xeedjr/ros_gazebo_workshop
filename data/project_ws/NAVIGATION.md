# Autonomous Navigation (Nav2) — Complete How-To

How to make the `iris_fpv` ArduPilot quad fly to a goal pose **on its own**:
publish one `PoseStamped` on `/nav/goal` and the drone arms, takes off, follows a
Nav2 path computed from the RTAB-Map SLAM map, and holds (or lands) at the goal.
No GPS, no static map, no map_server — visual SLAM provides both localization
and the occupancy map.

**Verified end-to-end 2026-12-26:** goal `map (0, 2.0, 2.0)` -> arm -> takeoff
2.0 m -> Nav2 path -> 2.3 m flight -> `ARRIVED at goal` -> LOITER hold -> clean
land. See section 11 for the trace.

Companion docs: `SLAM_MODE_CONTROL.md` (how position is injected without GPS —
the foundation this builds on), `../../FLIGHT_STEPS.md` (manual
arm/takeoff/land), `AGENTS.md` (startup rules).

---

## 1. Quick start (TL;DR)

```bash
# HOST: start the stack (Nav2 and SLAM GPS injection are ON by default)
cd /home/bogdan/docker/ros_gazebo_ardupilot
./start_sim.sh                 # runs attached; first start ~3-4 min (build + launch)

# INSIDE the container (docker exec -it ros_gazebo_ardupilot-ros2_gazebo-1 bash):
source /opt/ros/jazzy/setup.bash
source /root/data/project_ws/install/setup.sh
export ROS_DOMAIN_ID=0

# Wait until Nav2 is ready (section 3), then send a goal:
ros2 topic pub --once /nav/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 2.0, z: 2.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"

# Watch it happen:
ros2 topic echo /nav/status
```

---

## 2. Architecture

```
GOAL IN
  /nav/goal (geometry_msgs/PoseStamped, frame "map", z = altitude AGL)
    -> nav_goal_node (fpv_ardupilot)
       1. arm          (call /mav/arm service)
       2. takeoff to z (publish /mav/takeoff, poll /mav/rel_alt until reached)
       3. GUIDED       (publish /mav/mode)
       4. navigate     (NavigateToPose action -> /navigate_to_pose)
       5. hold / land  (/mav/mode LOITER, or call /mav/land when auto_land)

PATH PLANNING + CONTROL (Nav2, started by ardupilot.launch.py at t=60s)
  RTAB-Map /map (OccupancyGrid, QoS RELIABLE + TRANSIENT_LOCAL)
    -> global_costmap (static_layer + inflation_layer, frame "map",
    |                  track_unknown_space: true)
    -> local_costmap  (rolling 6x6 m window, frame "odom")
    -> NavfnPlanner (allow_unknown: true)          global path
    -> MPPI controller (motion_model "Omni")       /cmd_vel_nav
    -> velocity_smoother (20 Hz, OPEN_LOOP)        /cmd_vel_smoothed

VELOCITY BRIDGE (inside mavlink_cmd_node)
  /cmd_vel_smoothed (geometry_msgs/Twist, consumed at 10 Hz)
    -> MAVLink SET_POSITION_TARGET_LOCAL_NED
       frame MAV_FRAME_BODY_NED, velocity-only type_mask
       FLU -> FRD conversion: send (vx, -vy, -vz), yaw_rate * -1
    -> ArduPilot GUIDED velocity controller -> SITL

POSITION FEEDBACK (no GPS — details in SLAM_MODE_CONTROL.md)
  RTAB-Map SLAM pose -> rtabmap_gps_node -> /rtabmap_gps/ned
    -> ros_gz_bridge -> /external_position -> patched ArduPilotPlugin
    -> SITL EKF fuses it -> position/velocity control works with 0 satellites
```

### Components

| Component | File (under `src/`) | Role |
|---|---|---|
| `nav_goal_node` | `fpv_ardupilot/fpv_ardupilot/nav_goal_node.py` | Goal orchestrator: one PoseStamped -> full flight sequence. Nav2 only emits velocity; it does not arm, climb, or hold — this node is the glue. |
| Velocity bridge | `fpv_ardupilot/fpv_ardupilot/mavlink_cmd_node.py` | `/cmd_vel_smoothed` -> MAVLink BODY_NED velocity setpoints; also publishes `/mav/rel_alt` (AGL altitude) for the goal node. |
| Nav2 params | `ros_gz_example_bringup/config/nav2_params_fpv.yaml` | MPPI (Omni) + NavfnPlanner + costmaps tuned for the quad. Derived from the proven diff-drive `nav2_params_sim.yaml`. |
| Launch wiring | `ros_gz_example_bringup/launch/ardupilot.launch.py` | Starts Nav2 + `nav_goal_node` (t=60s) and the lifecycle script (t=75s). Launch arg `nav2:=true/false`. |
| Lifecycle activation | `ros_gz_example_bringup/launch/activate_nav2_lifecycle.sh` | Explicit node transitions (Nav2's `lifecycle_manager` autostart stalls on `collision_monitor`). Reused from the diff_drive stack. |

---

## 3. Starting the stack & knowing it is ready

`./start_sim.sh` runs `build2.sh` (the container entrypoint — the only supported
startup; see `AGENTS.md`). Launch args that matter here:

- `rtabmap_gps:=true` (default via `SIM_LAUNCH_ARGS`) — SLAM GPS injection.
  **Required**: without position injection, GUIDED velocity control has no
  localization to fly on.
- `nav2:=true` (launch default) — the Nav2 stack + `nav_goal_node`.
  Disable with `SIM_LAUNCH_ARGS="rtabmap_gps:=true nav2:=false" ./start_sim.sh`.

Startup timeline (after the build phase):

| t | What comes up |
|---|---|
| ~0-100 s | build2.sh: apt/rosdep + incremental colcon build |
| t=10 s | SITL + `mavlink_cmd_node` + joystick + Madgwick filter |
| t=30 s | RTAB-Map SLAM pipeline (`map -> odom -> base_link` TF appears) |
| t=60 s | Nav2 stack + `nav_goal_node` |
| t=75 s | `activate_nav2_lifecycle.sh` configures/activates all Nav2 nodes |
| ~t+90-120 s | **Ready** (all Nav2 lifecycle nodes `active`) |

Readiness check (in-container ROS shell):

```bash
for n in controller_server planner_server behavior_server bt_navigator velocity_smoother; do
  printf '%-18s %s\n' $n "$(ros2 lifecycle get /$n 2>/dev/null | head -1)"
done
ros2 action list | grep navigate_to_pose     # must be listed
ros2 node list | grep nav_goal_node          # must be listed
```

All `active` + the action present = ready to accept goals.

Note on the SLAM map: it starts near-empty after every launch (rtabmap runs with
`-d` = `--delete_db_on_start`) and grows from the camera's view. A stationary
drone maps its field of view in ~1-2 min. Goals in unmapped space still work
(`allow_unknown`, section 9), but goals near mapped free space are most reliable.

---

## 4. Sending a goal

```bash
ros2 topic pub --once /nav/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 2.0, z: 2.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

- `frame_id` must be `map` (anything else draws a warning; Nav2 plans in `map`).
- `x`, `y`: metres in the SLAM map frame. Origin ~= drone spawn point; +x ~=
  the direction the drone faced at startup.
- `z`: target altitude AGL in metres. Clamped to `[min_alt 0.8, max_alt 10.0]`;
  `z < 0.05` -> `cruise_alt` (2.0 m). Nav2 itself is 2-D: `z` is only the
  climb target — the NavigateToPose goal is sent with `z = 0`.
- `orientation`: quaternion giving the desired final yaw (yaw 0 = `w: 1.0`).
  A zero/invalid quaternion is sanitised to yaw 0.

Caveats:

- `ros2 topic pub --once` can drop the first message (publisher-discovery
  race — same caveat as takeoff in `FLIGHT_STEPS.md`). If `/nav/status` does not
  change within ~1 s, re-run the command.
- **One goal at a time.** A goal arriving while one is active is rejected with
  status `busy: navigation already in progress`.

Reliable alternative (guaranteed delivery, duplicates are ignored as "busy"):

```python
import rclpy, time
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

rclpy.init()
n = Node('send_goal')
pub = n.create_publisher(PoseStamped, '/nav/goal', 10)
time.sleep(1.0)                      # let discovery settle
g = PoseStamped()
g.header.frame_id = 'map'
g.pose.position.x, g.pose.position.y, g.pose.position.z = 0.0, 2.0, 2.0
g.pose.orientation.w = 1.0           # yaw 0
for _ in range(3):
    pub.publish(g)
    time.sleep(0.2)
rclpy.shutdown()
```

---

## 5. Choosing a goal (world layout)

- The world (`ros_gz_example_gazebo/worlds/ardupilot.sdf`) is open: ground plane,
  no walls. The drone spawns at gz `(-2, 0)` facing +x.
- **Known obstacle:** `cube_grid` (0.5 x 0.5 m panel with small cubes) sits at
  gz/world `(0, 0)` — that is **map ~(2, 0)**, i.e. ~2 m in front of the drone
  at startup. Do not put goals on it.
- Good first goals: a few metres to the side or diagonally, e.g. `(0, 2.0)`
  (verified) or `(-1.5, 1.5)`. Avoid straight ahead past the cube_grid until
  SLAM has mapped it.
- Unmapped goals are fine: NavfnPlanner `allow_unknown: true` routes through
  unknown cells and the drone maps as it flies. For reliability prefer goals
  within/near the camera field of view.
- Check map coverage any time:
  `ros2 topic echo /map --no-arr --once` (width/height/resolution/origin; the
  grid grows as SLAM builds it).
- Keep `z` within `[0.8, 10.0]` m (it is clamped anyway).
- The verified regime is short hops (1-3 m). Longer flights need map coverage
  along the way and more time (`nav_timeout` is 240 s).

---

## 6. Monitoring progress

`/nav/status` (`std_msgs/String`) — every transition:

| Status text | Meaning |
|---|---|
| `arming` / `armed` | motors armed |
| `waiting for altitude telemetry` | no `/mav/rel_alt` yet |
| `taking off to X m (now Y m)` | climbing |
| `at altitude X m` / `already at altitude X m` | cruise altitude reached |
| `navigating to (x, y)` | GUIDED set, goal handed to Nav2 |
| `Nav2 accepted -- following path` | BT running, drone moving |
| `Nav2 rejected the goal` | planner found no path (check /map + goal choice, sec. 5/10) |
| `ARRIVED at goal` | within xy 0.4 m / yaw 0.5 rad tolerance |
| `holding position (LOITER)` | holding at the goal (default finish) |
| `landing` / `landed` | only when `auto_land: true` |
| `navigation timeout` / `navigation canceled` / `navigation FAILED (status=N) -- holding` | abort paths (sec. 7) |
| `busy: navigation already in progress` | goal rejected — one at a time |
| `ERROR: ...` | exception; full traceback in the `[nav_goal_node]` log |

Other useful topics/logs:

```bash
ros2 topic echo /mav/rel_alt          # current AGL altitude (Float32)
ros2 topic echo /cmd_vel_smoothed     # Nav2 velocity commands (non-zero while moving)
ros2 topic echo /mav/fix --once       # position telemetry (NavSatFix)
docker compose -f compose.sim.yaml logs -f ros2_gazebo   # [nav_goal_node], [controller_server], [bt_navigator], [mavlink_cmd_node]
```

---

## 7. Abort, emergency, landing

- **Default finish:** LOITER hold at the goal (`auto_land: false`). Land manually:
  ```bash
  ros2 service call /mav/land std_srvs/srv/Trigger "{}"
  ```
- **Auto-land on arrival:** `ros2 param set /nav_goal_node auto_land true`
  (the node re-reads parameters per goal, so this takes effect on the *next*
  goal without a restart). Same mechanism for any `nav_goal_node` parameter.
- **Abort mid-navigation** (safety first — the drone keeps its position estimate):
  1. Hold: `ros2 topic pub --once /mav/mode std_msgs/msg/String "{data: LOITER}"`
     — ArduPilot immediately ignores GUIDED velocity setpoints and holds.
  2. Land: `/mav/land` service (descends, disarms on touchdown).
  3. Manual override: publishing `/mav/move` (Vector3) **inhibits the Nav2
     bridge for 3 s** — hand-flying always wins over Nav2.
- **Watchdogs:** `takeoff_timeout` 40 s (no climb -> LOITER + abort);
  `nav_timeout` 240 s (no arrival -> goal cancelled + LOITER).
- Note: a manual `/mav/mode` change does **not** cancel the Nav2 goal or clear
  the node's busy flag — `nav_goal_node` stays busy until the goal
  completes/fails/times out (progress checker gives up after ~30 s of no
  movement, then recoveries run, then the BT fails). For a fully clean reset,
  wait it out or restart the stack.
- **Stale-command safety (built into the bridge):** if `/cmd_vel_smoothed` goes
  stale, the bridge sends zero-velocity hover for 2 s, then goes silent;
  ArduPilot's own GUID_TIMEOUT (~3 s) zeroes the velocity target regardless —
  the drone holds position, it never flies away on old commands.

---

## 8. Parameters

### 8.1 `nav_goal_node` (runtime-settable: `ros2 param set /nav_goal_node <name> <value>`)

| Parameter | Default | Meaning |
|---|---|---|
| `goal_topic` | `/nav/goal` | goal input (PoseStamped) |
| `status_topic` | `/nav/status` | progress output (String) |
| `navigate_action` | `/navigate_to_pose` | Nav2 action |
| `arm_service` / `land_service` | `/mav/arm`, `/mav/land` | mavlink_cmd_node services |
| `takeoff_topic` / `mode_topic` / `rel_alt_topic` | `/mav/takeoff`, `/mav/mode`, `/mav/rel_alt` | mavlink_cmd_node interfaces |
| `goal_frame` | `map` | expected goal frame (warns otherwise) |
| `min_alt` / `max_alt` | 0.8 / 10.0 | altitude clamp (m AGL) |
| `cruise_alt` | 2.0 | used when goal `z < 0.05` |
| `alt_tolerance` | 0.30 | "reached altitude" threshold (m) |
| `takeoff_timeout` | 40.0 | climb watchdog (s) |
| `nav_timeout` | 240.0 | navigation watchdog (s) |
| `auto_land` | false | land instead of LOITER-hold on arrival |

### 8.2 Velocity bridge (`mavlink_cmd_node` `nav_vel_*` parameters)

| Parameter | Default | Meaning |
|---|---|---|
| `nav_vel_enabled` | true | bridge on/off |
| `nav_vel_topic` | `/cmd_vel_smoothed` | Twist consumed |
| `nav_vel_rate_hz` | 10.0 | MAVLink setpoint send rate |
| `nav_vel_timeout` | 0.5 | max cmd_vel age forwarded as velocity (s) |
| `nav_vel_hover_window` | 2.0 | zero-velocity hover sent this long after cmd goes stale (s); silent after that |
| `nav_vel_use_yaw_rate` | true | forward `angular.z` as yaw rate |
| `nav_vel_yaw_sign` | -1.0 | ROS CCW+ -> ArduPilot NED CW+ sign flip |

### 8.3 Nav2 (`nav2_params_fpv.yaml`) — tuned values

Derived from the proven diff-drive set (`nav2_params_sim.yaml`) so the parameter
schema matches Nav2 Jazzy exactly; only the drone-specific deltas differ:

| Area | Value | Note |
|---|---|---|
| MPPI `motion_model` | `"Omni"` | holonomic — the quad strafes; not DiffDrive |
| `controller_frequency` | 20.0 | **must be >= 20 Hz** (period <= `model_dt` 0.05) — sec. 10 |
| MPPI velocity limits | vx/vy +/-1.0 m/s, wz +/-1.0 rad/s | iris airframe |
| MPPI accel limits | +/-2.0 m/s² (x, y, z) | |
| MPPI horizon | `time_steps` 56 x `model_dt` 0.05 = 2.8 s, `batch_size` 2000 | |
| Goal checker | `SimpleGoalChecker` stateful: xy 0.4 m, yaw 0.5 rad | arrival tolerance |
| Progress checker | `SimpleProgressChecker`: radius 0.3 m, allowance 30 s | stuck detection |
| Planner | `NavfnPlanner`, `allow_unknown: true`, tolerance 0.5 | plans through unmapped space |
| Global costmap | frame `map`, `track_unknown_space: true`, static_layer (subscribes `/map`, transient-local) + inflation (radius 0.4, scaling 3.0) | no map_server |
| Local costmap | frame `odom`, rolling 6 x 6 m, same layers; `track_unknown_space` unset (= false -> unknown is free for MPPI) | controller never freezes on unknown |
| Footprint | `[[0.24, 0.32], [0.24, -0.32], [-0.24, -0.32], [-0.24, 0.32]]` | prop bounding box ~0.48 x 0.64 m |
| velocity_smoother | 20 Hz OPEN_LOOP, vel [+/-1.0], accel/decel [+/-2.0] | |
| collision_monitor | effectively OFF (dummy `/scan` source that is never bridged) | the bridge taps `/cmd_vel_smoothed` *before* it; MPPI costmap avoidance is the protection |
| Recoveries | spin, backup, drive_on_heading, wait, assisted_teleop | |

To change Nav2 params: edit
`data/project_ws/src/ros_gz_example_bringup/config/nav2_params_fpv.yaml`
**inside the container** (bind-mount rule), then
`colcon build --packages-select ros_gz_example_bringup` and restart the stack
(`./start_sim.sh` rebuilds on start).

---

## 9. Under the hood (for debugging)

### Flight sequence (`nav_goal_node`)

Each goal runs in a worker thread: arm -> resolve altitude (clamp; `z < 0.05` ->
`cruise_alt`) -> takeoff (publish `/mav/takeoff`, poll `/mav/rel_alt` until
`>= alt - 0.3`, 40 s timeout -> LOITER + abort) -> set GUIDED -> send
NavigateToPose (`x, y, z=0`, yaw from quaternion, frame `map`) -> poll the result
(240 s timeout -> cancel + LOITER) -> `SUCCEEDED`: LOITER hold (or land when
`auto_land`), `CANCELED`: LOITER, otherwise LOITER + FAILED status. A busy flag
rejects concurrent goals. Any exception -> status `ERROR: ...` + LOITER.

### Velocity bridge (`mavlink_cmd_node`)

- Consumes `/cmd_vel_smoothed` (Twist in `base_link`, FLU: x fwd, y left, z up,
  yaw CCW+).
- Sends `SET_POSITION_TARGET_LOCAL_NED` at 10 Hz, frame `MAV_FRAME_BODY_NED`
  (FRD: x fwd, y right, z down):
  - velocity = `(vx, -vy, -vz)` — FLU->FRD flips;
  - yaw_rate = `-angular.z` — ROS CCW+ vs ArduPilot NED CW+ (`nav_vel_yaw_sign`);
  - type_mask ignores position/acceleration/yaw and *uses* yaw_rate — the
    velocity-only path, which ArduPilot 4.7.3 dispatches to
    `set_vel_accel_NED_m()` in `mode_guided.cpp` (requires GUIDED).
- This is a **different message path** than the manual `/mav/move` position
  setpoints (`SET_POSITION_TARGET_GLOBAL_INT`). The do-not-regress type_mask
  rule in `SLAM_MODE_CONTROL.md` (never set X/Y/Z_IGNORE) applies to *position*
  targets — for this velocity-only message X/Y/Z_IGNORE are intentionally set.
- Stale handling: fresh (<0.5 s) -> forward; 0.5-2.5 s -> zero-velocity hover;
  >=2.5 s -> silent. ArduPilot's GUID_TIMEOUT (~3 s) zeroes the target anyway.
- `/mav/move` (manual flight) inhibits the bridge for 3 s.
- The node also publishes `/mav/rel_alt` (Float32, m AGL) from
  `GLOBAL_POSITION_INT` — `nav_goal_node`'s altitude loop depends on it.

### Why velocity setpoints (not position)

Nav2 outputs body-frame velocities; ArduPilot GUIDED accepts them directly.
MPPI's corrections map 1:1 onto commanded velocity, with no per-setpoint
position-hold logic to get wrong. Frame/sign conventions were verified against
ArduPilot sources (`autoyaw.cpp`, `mode_guided.cpp`) and in the test flight.

### MPPI "Omni"

Holonomic motion model (independent vx, vy, yaw) — matches a quad that can
strafe. The registered model name was verified in `libmppi_controller.so`.

### Sparse SLAM map handling

- RTAB-Map `/map` starts near-empty and grows; QoS is RELIABLE +
  TRANSIENT_LOCAL, which is why the static layers set
  `map_subscribe_transient_local: true` (no map_server needed).
- Global costmap: `track_unknown_space: true` (unknown is tracked, not silently
  free) + NavfnPlanner `allow_unknown: true` -> the planner routes through
  unknown cells to reach goals beyond the mapped area.
- Local costmap: `track_unknown_space` unset (false) -> unknown = free for MPPI
  -> the controller never freezes in unmapped space.
- Localization is RTAB-Map's TF tree (`map -> odom -> base_link`) and `/odom`;
  Nav2's AMCL and map_server are disabled (`use_localization:=False`, `map:=''`).

### Lifecycle activation

Nav2's `lifecycle_manager` autostart hardcodes `collision_monitor` and stalls
(Jazzy). Instead, `activate_nav2_lifecycle.sh` runs at t=75s and drives the
configure/activate transitions explicitly in dependency order (behavior_server
before bt_navigator, etc.). If a node is stuck `unconfigured`/`inactive`, re-run
it by hand:

```bash
bash /root/data/project_ws/install/ros_gz_example_bringup/share/ros_gz_example_bringup/launch/activate_nav2_lifecycle.sh
```

---

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| controller_server crash: `Original error: Controller period more then model dt` | `controller_frequency` < 20 Hz (period > `model_dt` 0.05). Set >= 20.0 in `nav2_params_fpv.yaml`, rebuild, restart. The crash cascades into a failed lifecycle bring-up. |
| Nav2 nodes stuck `unconfigured`/`inactive` | lifecycle autostart stalled on collision_monitor. Run `activate_nav2_lifecycle.sh` manually (sec. 9); check logs for which node failed. |
| `Nav2 rejected the goal` / no path | goal unreachable or inside a mapped obstacle. Check `/map` coverage and goal choice (sec. 5); try a closer goal or wait for the map to build. |
| Goal sent, no status change | `ros2 topic pub --once` dropped the message — re-run. Or `nav_goal_node` not running (`nav2:=false`? check `ros2 node list`). |
| Status `busy: ...` | a goal is already active — wait for it to finish/timeout, or abort (sec. 7). |
| Takes off but never moves during `navigating` | check `/cmd_vel_smoothed` publishes (`ros2 topic echo`); check the bridge log line `Nav2 velocity bridge: /cmd_vel_smoothed -> SET_POSITION_TARGET_LOCAL_NED`; check mode is GUIDED (`/mav/mode`). |
| Drone moves the wrong way | should not happen — frame/sign conventions are source-verified + flight-tested. If it does, something changed `nav_vel_yaw_sign` or the bridge. |
| Takeoff timeout | `/mav/rel_alt` not updating (telemetry), or the known wedged-props state after repeated arm/takeoff/land cycles: `docker compose -f compose.sim.yaml down && ./start_sim.sh`. |
| Edits to params/nodes have no effect | the launch reads the **install** space — `colcon build` + stack restart required (`./start_sim.sh` rebuilds on start). |
| GUIDED position control dead in general | SLAM GPS injection off — start with `rtabmap_gps:=true` (default). See `SLAM_MODE_CONTROL.md`. |
| `/map` empty / costmap not subscribing | SLAM still building (~1-2 min after t=30s). Static layers need `map_subscribe_transient_local: true` (set in the params file). |
| `mavlink_cmd_node` never logs `MAVLink connected` | SITL not up yet (starts t=10s; the node retries), or another client owns TCP 5760 — SITL streams to the **first** client only. |

---

## 11. Verified flight log (2026-12-26)

Goal `map (0, 2.0, 2.0)` — 2 m to the side of spawn, 2 m AGL:

```
[02:05:34] >>> GOAL SENT: map (0.0, 2.0, 2.0) yaw 0
[02:05:34] STATUS: arming
[02:05:34] STATUS: armed
[02:05:34] STATUS: taking off to 2.0 m (now 0.0 m)
[02:05:44] STATUS: at altitude 2.0 m
[02:05:44] STATUS: navigating to (0.00, 2.00)
[02:05:44] STATUS: Nav2 accepted -- following path
[02:05:46] sample: alt=2.06 disp=0.27 |v|=0.320
[02:05:49] sample: alt=2.08 disp=1.31 |v|=0.375
[02:05:52] sample: alt=2.09 disp=2.21 |v|=0.132
[02:05:53] STATUS: ARRIVED at goal
[02:05:53] STATUS: holding position (LOITER)
```

Total displacement 2.31 m (goal 2.0 m, within the 0.4 m tolerance); altitude
held at ~2.09 m; clean land afterwards (alt 2.09 -> 0.02 m). This proves: Nav2
planned through a mostly-unknown SLAM map, the MPPI Omni controller + velocity
bridge produced correct-direction motion, the goal checker declared arrival, and
the whole sequence ran autonomously from one pose.

To reproduce: send the same goal (sec. 4) while echoing `/nav/status`.

---

## 12. File map

All paths relative to `data/project_ws/` (container: `/root/data/project_ws/`).
Edit files under `data/` **only inside the container** (bind-mount rule);
rebuild with `colcon build <pkg>` and restart via `./start_sim.sh`.

| File | State | Role |
|---|---|---|
| `src/fpv_ardupilot/fpv_ardupilot/nav_goal_node.py` | new | goal orchestrator (arm -> takeoff -> GUIDED -> NavigateToPose -> hold/land) |
| `src/fpv_ardupilot/fpv_ardupilot/mavlink_cmd_node.py` | edited | + Nav2 velocity bridge (`nav_vel_*`), + `/mav/rel_alt` publisher |
| `src/fpv_ardupilot/setup.py` | edited | + `nav_goal_node` entry point |
| `src/fpv_ardupilot/package.xml` | edited | + `nav2_msgs`, `action_msgs` deps |
| `src/ros_gz_example_bringup/config/nav2_params_fpv.yaml` | new | Nav2 params (MPPI Omni, NavfnPlanner, costmaps) |
| `src/ros_gz_example_bringup/launch/ardupilot.launch.py` | edited | Nav2 + nav_goal_node wiring, `nav2:=` arg, t=60s/75s timers |
| `src/ros_gz_example_bringup/launch/activate_nav2_lifecycle.sh` | reused | lifecycle activation (from the diff_drive stack) |

---

## 13. Related docs & known limitations

- `SLAM_MODE_CONTROL.md` — GPS-less position injection (the foundation).
- `../../FLIGHT_STEPS.md` — manual arm/takeoff/land quick guide.
- `AGENTS.md` — startup rules (build2.sh entrypoint, single instance).

Limitations / extension points:

- **Single goal only** (NavigateToPose). Multi-waypoint = NavigateThroughPoses
  (bt_navigator already exposes it) + a small `nav_goal_node` extension.
- **collision_monitor is intentionally off** — there is no independent
  obstacle-stop layer; MPPI costmap avoidance is the only protection.
- **2-D navigation** — altitude is one cruise value per goal (no terrain
  following, no per-path altitude profile).
- `auto_land` defaults to false (LOITER hold at the goal).