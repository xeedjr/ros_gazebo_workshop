# Autonomous Navigation (3-D) — How-To

How to make the `iris_fpv` ArduPilot quad fly to a goal pose **on its own**:
publish one `PoseStamped` on `/nav/goal` and the drone arms, takes off, plans a
collision-free 3-D trajectory with OMPL over RTAB-Map's live OctoMap, streams
it to ArduPilot as LOCAL_NED position setpoints, and holds (or lands) at the
goal. No GPS, no static map, no map_server — visual SLAM provides both
localization and the 3-D occupancy map.

> **2026-12-30: the Nav2 2-D stack was removed** from this workspace (Nav2
> bringup, `nav2_params_fpv.yaml`, the `/cmd_vel_smoothed` velocity bridge in
> `mavlink_cmd_node`, and the `NavigateToPose` path in `nav_goal_node`).
> True 3-D navigation (`nav2_3d:=true`) is the only navigation mode. The
> diff-drive robot's Nav2 setup (`diff_drive.launch.py`, `nav2_params_sim.yaml`,
> `nav2_params_rpi.yaml`, `fpv_nav2_bridge/`) is untouched.

**Verified end-to-end 2026-12-29:** goal `map (2.0, 0.0, AGL 2.5)` -> arm ->
takeoff 2.5 m -> InformedRRT* plan (2.03 s, 51 samples, 1.99 m, 0 collisions)
-> executor streamed LOCAL_NED setpoints -> `ARRIVED at goal` -> LOITER hold.
Final map position (2.120, 0.009, 2.505): 0.12 m error, inside the 0.4 m
tolerance. Full trace + obstacle-scenario status: `TRUE_3D_NAVIGATION_PLAN.md`
(progress log).

Companion docs: `SLAM_MODE_CONTROL.md` (how position is injected without GPS —
the foundation this builds on), `TRUE_3D_NAVIGATION_PLAN.md` (design + progress
log), `../../FLIGHT_STEPS.md` (manual arm/takeoff/land), `AGENTS.md` (startup
rules).

---

## 1. Quick start (TL;DR)

```bash
# HOST: start the stack with 3-D navigation + SLAM GPS injection
cd /home/bogdan/docker/ros_gazebo_ardupilot
SIM_LAUNCH_ARGS="rtabmap_gps:=true nav2_3d:=true" ./start_sim.sh
# runs attached; first start ~3-4 min (build + launch)

# INSIDE the container (docker exec -it ros_gazebo_ardupilot-ros2_gazebo-1 bash):
source /opt/ros/jazzy/setup.bash
source /root/data/project_ws/install/setup.sh
export ROS_DOMAIN_ID=0

# Wait until the nav group is ready (section 3), then send a goal:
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
       4. plan         (/traj3d/plan action -> path_planner_3d)
       5. fly          (planner latches Trajectory3D on /traj3d/trajectory;
                        the mavlink_cmd_node executor streams it)
       6. hold / land  (/mav/mode LOITER, or call /mav/land when auto_land)

3-D PATH PLANNING (path_planner_3d, started by ardupilot.launch.py at t=60s
with nav2_3d:=true)
  RTAB-Map live OctoMap (/octomap_binary, ColorOcTree res 0.05, TRANSIENT_LOCAL)
    -> fail-fast pre-checks (start/goal keep-out, ground clearance) -- doomed
       requests fail in <1 s instead of burning solve time
    -> sphere validity checker (robot_radius 0.45 m, unknown_policy "free";
       26-direction sphere samples; states validated with a segment-bulge-
       corrected radius so the post-check agrees with the search)
    -> OMPL InformedRRT* (workspace box: goal +/- workspace_margin 2.0 m)
    -> PathSimplifier + trapezoidal time parameterisation (v_max 0.5,
       a_max 2.0, jerk_max 4.0) + post-plan collision re-check with
       raw-path fallback (failure message names the blocked cluster)
    -> PlanPath action result + latched Trajectory3D on /traj3d/trajectory
       (+ nav_msgs/Path mirror on /traj3d/path for RViz)

TRAJECTORY EXECUTION (inside mavlink_cmd_node, traj3d_executor mixin)
  /traj3d/trajectory (fpv_3d_nav/msg/Trajectory3D)
    -> interpolated SET_POSITION_TARGET_LOCAL_NED position setpoints @ 15 Hz
       (position-only type_mask; X/Y/Z bits stay CLEAR -- do-not-regress rule)
    -> map->NED conversion with the plugin's latched physics<->SLAM offset
       (traj3d_origin_ned) + align_rpy_deg, same latch as rtabmap_gps_node
    -> ArduPilot GUIDED position controller -> SITL

POSITION FEEDBACK (no GPS — details in SLAM_MODE_CONTROL.md)
  RTAB-Map SLAM pose -> rtabmap_gps_node -> /rtabmap_gps/ned
    -> ros_gz_bridge -> /external_position -> patched ArduPilotPlugin
    -> SITL EKF fuses it -> position/velocity control works with 0 satellites
```

### Components

| Component | File (under `src/`) | Role |
|---|---|---|
| `nav_goal_node` | `fpv_ardupilot/fpv_ardupilot/nav_goal_node.py` | Goal orchestrator: one PoseStamped -> full flight sequence (arm -> takeoff -> GUIDED -> PlanPath -> goal check -> hold/land). The planner only produces a trajectory; it does not arm, climb, or hold — this node is the glue. |
| 3-D planner | `fpv_3d_nav/src/path_planner_3d.cpp` | OMPL InformedRRT* over the live OctoMap; serves the `/traj3d/plan` action; publishes `Trajectory3D` + a `nav_msgs/Path` mirror. |
| Trajectory executor | `fpv_ardupilot/fpv_ardupilot/traj3d_executor.py` | `mavlink_cmd_node` mixin: streams `Trajectory3D` as LOCAL_NED position setpoints (`traj3d_*` params); the host node also publishes `/mav/rel_alt` (AGL) for the goal node. |
| Planner status | `fpv_ardupilot/fpv_ardupilot/planner_status_node.py` | Aggregates `/nav/status` + goal-chain liveness into RViz text markers (`/planner_status`, section 6.2). |
| Goal bridge | `fpv_ardupilot/fpv_ardupilot/goal_bridge_node.py` | RViz "2D Goal Pose" tool -> `/nav/goal` (section 4.1). |
| Launch wiring | `ros_gz_example_bringup/launch/ardupilot.launch.py` | Starts the nav group (`nav_goal_node`, `path_planner_3d`, `planner_status_node`) at t=60s and `goal_bridge_node` at t=0. Launch arg `nav2_3d:=true/false` (default false). |

---

## 3. Starting the stack & knowing it is ready

`./start_sim.sh` runs `build2.sh` (the container entrypoint — the only supported
startup; see `AGENTS.md`). Launch args that matter here:

- `rtabmap_gps:=true` (default via `SIM_LAUNCH_ARGS`) — SLAM GPS injection.
  **Required**: without position injection, GUIDED position control has no
  localization to fly on.
- `nav2_3d:=true` — the 3-D navigation stack (`path_planner_3d`,
  `nav_goal_node`, `planner_status_node`, `goal_bridge_node`). **Required for
  autonomous goals.** Without it the stack is SLAM + manual MAVLink flight only.

Startup timeline (after the build phase):

| t | What comes up |
|---|---|
| ~0-100 s | build2.sh: apt/rosdep + incremental colcon build |
| t=0 s | `goal_bridge_node` (forwards topics only; inert until a goal is sent) |
| t=10 s | SITL + `mavlink_cmd_node` + joystick + Madgwick filter |
| t=30 s | RTAB-Map SLAM pipeline (`map -> odom -> base_link` TF appears) |
| t=60 s | 3-D nav group: `path_planner_3d` + `nav_goal_node` + `planner_status_node` |
| ~t+90 s | **Ready** (OctoMap latched; planner action server live) |

Readiness check (in-container ROS shell):

```bash
ros2 node list | grep -E 'path_planner_3d|nav_goal_node|planner_status_node'
ros2 topic echo /octomap_binary --no-arr --once > /dev/null && echo "octomap OK"
```

Note on the SLAM map: it starts near-empty after every launch (rtabmap runs with
`-d` = `--delete_db_on_start`) and grows from the camera's view. A stationary
drone maps its field of view in ~1-2 min. The planner's `unknown_policy` is
`free`, so goals in unmapped space still plan — but thin obstacles that are not
yet in the OctoMap are fly-through-able (see the 2026-12-29 collision finding
in `TRUE_3D_NAVIGATION_PLAN.md`). Goals near mapped free space are most
reliable.

---

## 4. Sending a goal

```bash
ros2 topic pub --once /nav/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 2.0, z: 2.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

- `frame_id` must be `map` (anything else draws a warning; the planner plans in
  `map`).
- `x`, `y`: metres in the SLAM map frame. Origin ~= drone spawn point; +x ~=
  the direction the drone faced at startup.
- `z`: target altitude **AGL** in metres. Clamped to `[min_alt 0.8, max_alt
  10.0]`; `z < 0.05` -> `cruise_alt` (2.0 m). `nav_goal_node` resolves the
  map-frame goal as `ground_z + AGL` (`ground_z` param, default 0.0 — tune it
  to the actual map-frame ground z if goals land off the floor).
- `orientation`: quaternion giving the desired final yaw (yaw 0 = `w: 1.0`).
  A zero/invalid quaternion is sanitised to yaw 0. (The planner ignores
  orientation in v1; the message carries it.)

Caveats:

- `ros2 topic pub --once` can drop the first message (publisher-discovery
  race — same caveat as takeoff in `FLIGHT_STEPS.md`). If `/nav/status` does not
  change within ~1 s, re-run the command.
- **One goal at a time, last click wins.** A goal arriving while one is
  active *replaces* it: the worker holds position (LOITER) at its next
  checkpoint and starts the new goal from the current pose (status
  `new goal -- cancelling current navigation` -> `navigation replaced`).
  Repeated clicks keep overwriting the pending goal — the last one flies.

Reliable alternative (guaranteed delivery; duplicates replace the active goal):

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

### 4.1 From RViz: the "2D Goal Pose" tool

RViz (opened automatically by the launch, config `fpv.rviz`, Fixed Frame `map`) has a
**2D Goal Pose** tool in the toolbar. Click/drag on the map and it publishes a
`geometry_msgs/PoseStamped`. The tool's topic is configured as **`/rviz_set_goal`**
(which `goal_bridge_node`, fpv_ardupilot, consumes):

    /rviz_set_goal (RViz)  ->  /nav/goal (nav_goal_node)

with the clicked x/y/yaw and `z` injected from the bridge's `altitude` parameter
(**default 1.0 m AGL** — RViz's tool is 2-D and cannot click an altitude). The
parameter is re-read per message, so altitude is live-settable without a restart:

```bash
ros2 param set /goal_bridge_node altitude 2.0   # next RViz click flies at 2 m
```

The tool publishes on `/rviz_set_goal` (not RViz's factory-default `/goal_pose`)
so the topic is consumed only by the bridge. With the Nav2 2-D stack removed
there is no native `/goal_pose` subscriber anymore; `/rviz_set_goal` stays as
the dedicated goal-click topic.

To send a goal from the CLI on the bridge's topic (a short rate-limited burst
avoids the one-shot publisher discovery race):

```bash
timeout 5 ros2 topic pub -r 2 /rviz_set_goal geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 0.0, y: 2.0}}}"
```

`nav_goal_node` still flies one goal at a time (a new goal *replaces* the
active one — last click wins) and clamps altitude to `[min_alt, max_alt]`.

---

## 5. Choosing a goal (world layout)

- The world (`ros_gz_example_gazebo/worlds/ardupilot.sdf`) contains:
  - `ground_plane` at z=0; the drone spawns at gz `(-2, 0)` facing +x.
  - `cube_grid` — a 0.5 x 0.5 m panel with small cubes at gz/world `(0, 0)`
    — that is **map ~(2, 0)**, i.e. ~2 m in front of the drone at startup.
    Do not put goals on it.
  - `column_field` — a **2 m grid of 10 m tall columns (r 0.15 m)** covering
    the whole world (columns at every even/odd combination around the origin,
    e.g. (-1,-1), (-3,-1), (1,3) ...). Flying between columns leaves ~1.7 m
    gaps — passable for the 0.9 m robot sphere, but the planner needs map
    coverage and solve time to thread them. **Avoid hovering low between
    columns** (see the ghost-cell limitation, sec. 13).
  - `nav_test_obstacles` — an east-side test cluster around gz/world x=2..4.5:
    a 2.6 m tall wall at (2, 0) spanning y -2..2, an overhead beam at
    (3, 3.5, 2.45), a 4 m pole at (3, -4), a 0.8 m cube at (4.5, 0).
- Good first goals: a few metres to the side or diagonally in open space,
  e.g. `(0, 2.0)` (verified) or `(-1.5, 1.5)`. Avoid straight ahead past the
  cube_grid until SLAM has mapped it, and avoid the column grid / east
  obstacle cluster until they are mapped and you have verified a route.
- Unmapped goals are fine (`unknown_policy: free` routes through unknown
  space), but remember thin/unmapped obstacles are then fly-through-able —
  prefer goals within/near the camera field of view, and keep goals at least
  ~0.6 m (robot_radius 0.45 m + obstacle) away from mapped obstacle axes.
  Goals inside a keep-out are rejected instantly (`goal inside obstacle
  keep-out`).
- Check what the planner sees before clicking: `fpv.rviz` has an **Octomap**
  display (`/octomap_binary`) — ghost/phantom cells show up there. Map
  coverage any time: `ros2 topic echo /map --no-arr --once`.
- Keep `z` within `[0.8, 10.0]` m (it is clamped anyway). The goal bridge's
  `altitude` param defaults to 1.0 m AGL — low goals fly in the ground-clutter
  band; 2.0-2.5 m is usually cleaner:
  `ros2 param set /goal_bridge_node altitude 2.5`.
- The verified regime is short hops (1-3 m). Longer flights need map coverage
  along the way and more time (`nav_timeout` is 240 s).

---

## 6. Monitoring progress

### 6.1 `/nav/status` (std_msgs/String) — every transition

| Status text | Meaning |
|---|---|
| `arming` / `armed` | motors armed |
| `waiting for altitude telemetry` | no `/mav/rel_alt` yet |
| `taking off to X m (now Y m)` | climbing |
| `at altitude X m` / `already at altitude X m` | cruise altitude reached |
| `requesting 3-D trajectory to (x, y, z) map` | GUIDED set, PlanPath goal sent |
| `planner accepted -- solving` | OMPL running |
| `trajectory ready (N samples, T s) -- executing` | executor streaming setpoints |
| `3-D planner rejected the goal` | goal invalid / keep-out violation (check goal choice, sec. 5) |
| `3-D planning FAILED (status=N): <reason> -- holding` | planner gave up; the reason names it |
| `ARRIVED at goal` | within `goal_tol_xy` 0.4 m / `alt_tolerance` z (TF map->base_link) |
| `holding position (LOITER)` | holding at the goal (default finish) |
| `goal NOT reached within N s (xy err ..., z err ...) -- holding` | trajectory done, goal not reached |
| `landing` / `landed` | only when `auto_land: true` |
| `planning timeout` | planner watchdog fired (goal cancelled + LOITER) |
| `new goal -- cancelling current navigation` | a goal arrived mid-flight — the active one is being replaced (last click wins) |
| `navigation replaced -- flying new goal` | the replacement goal is now being flown |
| `ERROR: ...` | exception; full traceback in the `[nav_goal_node]` log |

Other useful topics/logs:

```bash
ros2 topic echo /mav/rel_alt          # current AGL altitude (Float32)
ros2 topic echo /nav/status           # goal flow
ros2 topic echo /planner_status       # RViz marker array (section 6.2)
ros2 topic echo /mav/fix --once       # position telemetry (NavSatFix)
docker compose -f compose.sim.yaml logs -f ros2_gazebo   # [nav_goal_node], [path_planner_3d], [mavlink_cmd_node]
```

### 6.2 Planner status display in RViz

`planner_status_node` renders the goal-chain status as text markers in RViz
(RViz has no native text display): a `visualization_msgs/MarkerArray` on
`/planner_status` (TEXT_VIEW_FACING), rendered by the "Planner Status" display
in `fpv.rviz`:

- Line 1 — the latest `/nav/status` from `nav_goal_node`, with its age in seconds.
- Lines 2-3 — liveness of `path_planner_3d` and `nav_goal_node` (node existence
  in the graph — Jazzy's rclcpp_action exposes no action topic endpoints).
- Colours: red = failure/OFFLINE, green = arrived/ONLINE, yellow = in progress,
  grey = idle. Markers follow the drone (1.2 m above it), republished at 2 Hz
  with a 5 s lifetime.

Diagnosing a goal that "did not work": read the NAV line — it names the exact
failure.

### 6.3 "3D Nav Status" side panel in RViz

The `fpv_rviz_plugins/Nav3DStatusPanel` plugin (package `src/fpv_rviz_plugins/`)
adds a dockable side panel (auto-added by `fpv.rviz`; also available via
RViz > Panels > New Panel) showing the same information as the 3-D markers,
always visible regardless of the camera view:

- the latest `/nav/status` text, colour-coded with the same keyword
  classification as the markers (red = failure, green = arrived, yellow = in
  progress, grey = idle) plus a staleness age;
- liveness of the whole nav chain: `path_planner_3d`, `nav_goal_node`,
  `planner_status_node`, `goal_bridge_node`, `octomap_filter_node`.

The status topic is editable in the panel (Enter applies; the choice is saved
with the RViz config).

### 6.4 Failure paths in RViz ("Failed Paths" display)

When a PlanPath goal fails, `path_planner_3d` publishes the rejected attempt
as markers on `/traj3d/failed_path` (MarkerArray, rendered by the "Failed
Paths" display in `fpv.rviz`):

- a red polyline per rejected candidate — the resampled trajectory that failed
  the post-plan collision re-check (one per attempt, including the raw-path
  fallback);
- orange spheres on the individual colliding samples;
- a yellow dot + red reason text at the focus point: the collision centroid,
  the requested goal (goal-in-keep-out / OMPL timeout) or the start
  (start-in-keep-out / too low).

Markers persist until the next goal request clears them (DELETEALL).

### 6.5 OctoMap noise filter (`octomap_filter_node`)

RTAB-Map's raw OctoMap contains stereo-noise blobs (small occupied clusters).
`octomap_filter_node` (package `fpv_3d_nav`, started unconditionally at t=30 s)
republishes it on `/octomap_filtered_binary` with clusters smaller than
`min_component_voxels` (64, same solid-cluster criterion as the planner's
collision filter — see `src/fpv_3d_nav/src/collision_check.hpp`) marked free.
The `fpv.rviz` Octomap displays subscribe to the filtered topic, so the
displayed map matches what `path_planner_3d` actually avoids. The planner
itself keeps consuming the raw map (it applies the same filter internally);
config: `config/octomap_filter_node.yaml` — keep
`min_component_voxels` identical to `path_planner_3d.yaml`.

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
     — ArduPilot immediately stops tracking GUIDED setpoints and holds.
  2. Land: `/mav/land` service (descends, disarms on touchdown).
  3. Manual override: publishing `/mav/move` (Vector3) **cancels the traj3d
     executor** — hand-flying always wins over the trajectory stream.
- **Watchdogs:** `takeoff_timeout` 40 s (no climb -> LOITER + abort);
  `nav_timeout` 240 s (no plan/result -> goal cancelled + LOITER); the executor
  cancels on TF/map jumps > `traj3d_reset_jump` (3 m) and rejects trajectories
  older than `traj3d_timeout` (1 s) or while disarmed/not in GUIDED.
- Note: a manual `/mav/mode` change does **not** cancel the in-flight goal or
  clear the node's busy flag — `nav_goal_node` stays busy until the goal
  completes/fails/times out. For a fully clean reset, wait it out or restart
  the stack.
- **Executor safety (built in):** trajectory completion -> hold final position;
  manual `/mav/move`, TF/map reset, or disarm -> cancel; altitude clamped to
  `[traj3d_min_alt, traj3d_max_alt]` (0/15 m) and horizontal geofence
  `traj3d_max_horiz` (50 m).

---

## 8. Parameters

### 8.1 `nav_goal_node` (runtime-settable: `ros2 param set /nav_goal_node <name> <value>`)

| Parameter | Default | Meaning |
|---|---|---|
| `goal_topic` | `/nav/goal` | goal input (PoseStamped) |
| `status_topic` | `/nav/status` | progress output (String) |
| `plan_action` | `/traj3d/plan` | 3-D planner action (PlanPath) |
| `arm_service` / `land_service` | `/mav/arm`, `/mav/land` | mavlink_cmd_node services |
| `takeoff_topic` / `mode_topic` / `rel_alt_topic` | `/mav/takeoff`, `/mav/mode`, `/mav/rel_alt` | mavlink_cmd_node interfaces |
| `goal_frame` | `map` | expected goal frame (warns otherwise) |
| `min_alt` / `max_alt` | 0.8 / 10.0 | altitude clamp (m AGL) |
| `cruise_alt` | 2.0 | used when goal `z < 0.05` |
| `alt_tolerance` | 0.30 | "reached altitude" threshold (m) |
| `goal_tol_xy` | 0.4 | horizontal goal-reached tolerance (m) |
| `ground_z` | 0.0 | map-frame ground z; goal map z = ground_z + AGL |
| `plan_timeout` | 0.0 | PlanPath goal field (s); 0 = planner default |
| `settle_timeout` | 10.0 | extra s after trajectory end to reach the goal |
| `takeoff_timeout` / `nav_timeout` | 40.0 / 240.0 | watchdogs (s) |
| `auto_land` | false | land instead of LOITER-hold on arrival |
| `replan_on_map_update` | true | while executing, re-request the plan from the current position on every OctoMap update (previous trajectory keeps being flown until the new one arrives) |
| `octomap_topic` | `/octomap_binary` | map-update source watched for replanning |
| `replan_min_interval` | 1.0 | minimum s between replan requests |
| `replan_max` | 0 | max replans per goal (0 = unlimited; arrival / `nav_timeout` still end the nav) |
| `stop_on_replan_failure` | true | when a map-update replan fails (a new obstacle appeared on the path and no collision-free route was found), hold position (LOITER) instead of continuing on the now-invalid previous trajectory — the 2026-12-31 crash safety net. Set false to restore "continue on the previous trajectory" |

### 8.2 Trajectory executor (`mavlink_cmd_node` `traj3d_*` parameters)

| Parameter | Default | Meaning |
|---|---|---|
| `traj3d_enabled` | true | executor on/off |
| `traj3d_topic` | `/traj3d/trajectory` | Trajectory3D consumed (TRANSIENT_LOCAL) |
| `traj3d_setpoint_rate` | 15.0 | LOCAL_NED setpoint send rate (Hz) |
| `traj3d_timeout` | 1.0 | reject trajectories older than this at arrival (s) |
| `traj3d_min_alt` / `traj3d_max_alt` | 0.0 / 15.0 | altitude clamps (m) |
| `traj3d_max_horiz` | 50.0 | horizontal geofence radius (m) |
| `traj3d_max_vel` | 2.0 | per-cycle setpoint delta clamp (m/s) |
| `traj3d_use_feedforward` | false | also send trajectory vx/vy/vz |
| `traj3d_reset_jump` | 3.0 | cancel on map/TF jump larger than this (m) |
| `traj3d_forward_only` | true | yaw-first execution: turn in place before translating |
| `traj3d_turn_align_deg` | 10.0 | "aligned" once \|yaw error\| <= this (deg) |
| `traj3d_turn_threshold_deg` | 30.0 | freeze + turn in place once \|yaw error\| exceeds this while moving (deg) |
| `traj3d_turn_pause` | 1.0 | hold position this long after an in-place turn that changed the heading, so the front camera can observe/map the new direction before the next leg (0 disables) |
| `traj3d_heading_lookahead` | 0.5 | look-ahead distance (m) for the local path tangent |
| `traj3d_yaw_rate_dps` | 60.0 | assumed yaw rate (deg/s), only for the `/traj3d/duration` estimate |
| `traj3d_yaw_timeout` | 10.0 | cancel if a single in-place turn takes longer than this (s) |
| `traj3d_origin_ned` | [0, -2, -0.195] | coarse NED offset of the map origin (the vendored plugin's latched physics<->SLAM offset; SLAM_MODE_CONTROL.md) |
| `traj3d_align_rpy_deg` | [0, 180, -90] | map->NED alignment (must match rtabmap_gps_node) |

### 8.3 3-D planner (`path_planner_3d` parameters)

| Parameter | Default | Meaning |
|---|---|---|
| `robot_radius` | 0.45 | sphere robot model (keep-out radius) |
| `unknown_policy` | `free` | unknown OctoMap space is passable |
| `v_max` / `a_max` / `jerk_max` | 0.5 / 2.0 / 4.0 | trajectory limits; `v_max` is re-read per plan -- `ros2 param set /path_planner_3d v_max <m/s>` applies to the next goal, no restart |
| `plan_timeout` | 4.0 | OMPL solve budget (s); InformedRRT* keeps optimising until it expires — by design, the result is still delivered. Raised 2.0 -> 4.0 (2026-12-31): with the segment-bulge fix the extra time now finds cleaner paths through clutter instead of being wasted on post-check-rejected solves |
| `planner` | `informed_rrtstar` | `rrtstar` also selectable |
| `workspace_margin` | 2.0 | planning volume margin around the goal (m) |
| `resample_dt` | 0.05 | trajectory sample period (s) |
| `octomap_topic` | `/octomap_binary` | ColorOcTree input (a non-color octomap is rejected) |
| `traj_topic` / `path_topic` | `/traj3d/trajectory`, `/traj3d/path` | outputs |

To change planner/executor params: edit the files **inside the container**
(bind-mount rule), then `colcon build <pkg>` and restart the stack
(`./start_sim.sh` rebuilds on start).

---

## 9. Under the hood (for debugging)

### Flight sequence (`nav_goal_node`)

Each goal runs in a worker thread: arm -> resolve altitude (clamp; `z < 0.05`
-> `cruise_alt`; map z = `ground_z` + AGL) -> takeoff (publish `/mav/takeoff`,
poll `/mav/rel_alt` until `>= alt - 0.3`, 40 s timeout -> LOITER + abort) ->
set GUIDED -> send PlanPath goal (frame `map`, tolerances from params) -> poll
the result (240 s timeout -> cancel + LOITER) -> on success wait for the
executor to finish (trajectory end + `settle_timeout`) while checking the goal
via TF `map->base_link` (xy 0.4 m / z `alt_tolerance`) -> LOITER hold (or land
when `auto_land`). While waiting, every OctoMap update re-requests the plan
from the **current** position (`replan_on_map_update`, throttled by
`replan_min_interval`): the executor keeps flying the previous trajectory
until the new one is delivered, and the arrival deadline is extended per
successful replan (capped by `nav_timeout`). **If a map-update replan fails**
(a new obstacle appeared on the path and no collision-free route was found),
`stop_on_replan_failure` (default true) makes the copter **hold position**
(LOITER) instead of continuing on the now-invalid previous trajectory — the
2026-12-31 crash safety net (the copter had flown a stale path into a column
that was just mapped). A manual `/mav/move` disables replanning for the goal. **Last click wins:** a goal arriving mid-navigation
replaces it — the worker notices at its next checkpoint (solve wait, retry
delay, execution wait), holds position (LOITER) and restarts with the new
goal from the current pose. Any exception -> status `ERROR: ...` + LOITER.

### Planner (`path_planner_3d`)

- Ingests the RTAB-Map `ColorOcTree` on `/octomap_binary` (TRANSIENT_LOCAL —
  a map latched before the planner started is picked up). A non-color octomap
  is rejected with an error log.
- **Fail-fast pre-checks** (2026-12-31): start-inside-keep-out,
  goal-inside-keep-out and start-too-close-to-the-ground are rejected in <1 s
  with an actionable message, instead of burning 3 x 4 s solves on doomed
  requests. The retry clearance radius is capped by the start's ground
  clearance so inflation can never drive the sphere into the ground.
- Sphere validity checker: center + **26** direction surface samples (faces +
  edges + corners; was 14), `robot_radius` 0.45 m; unknown cells follow
  `unknown_policy` (`free` by default). States are validated with a
  **segment-bulge-corrected radius** `sqrt(r^2 + (range/2)^2) + 1 cm`: OMPL
  validates states spaced <= 0.4 m apart, but the emitted trajectory is
  resampled at 0.05 s and post-checked densely — without the correction,
  segment interiors dip below the clearance radius between two valid states
  and the post-check rejected every solve in clutter (2026-12-31
  column-forest failure: 14-29/158 samples rejected on every attempt).
- OMPL InformedRRT* over a workspace box (goal +/- `workspace_margin`, z from
  the bounds params); `PathSimplifier` + trapezoidal time parameterisation;
  **post-plan collision re-check** with raw-path fallback (the simplifier's
  shortcut segments are re-validated — without the fallback, valid plans were
  spuriously rejected; see the plan's progress log, 2026-12-29). Failure
  messages name the **blocked cluster centroid** so the caller/user knows
  where the path is blocked.
- Delivers the `Trajectory3D` both as the action result and latched on
  `/traj3d/trajectory`; mirrors it as `nav_msgs/Path` on `/traj3d/path` for
  RViz (RViz has no native Trajectory3D display).

### Executor (`traj3d_executor.py`, inside `mavlink_cmd_node`)

- Streams interpolated LOCAL_NED **position** setpoints at 15 Hz in GUIDED
  mode. Position-only type_mask: X/Y/Z bits stay CLEAR — ArduPilot lumps
  X|Y|Z into one `pos_ignore` test and discards the target otherwise
  (do-not-regress rule; same as `_POS_ONLY_MASK` for `/mav/move`).
- Frame conversion via the shared `frames.MapToNed` helper with the same latch
  point and `align_rpy_deg` as `rtabmap_gps_node`, plus `traj3d_origin_ned`
  (the vendored plugin's latched physics<->SLAM offset) — without it the
  copter flies ~2 m off plan (measured 2026-12-27).
- Watchdog: fresh trajectory -> stream; completion -> hold final position;
  manual `/mav/move`, TF/map reset, or disarm -> cancel.
- Forward-only (yaw-first) execution: the copter never translates unless it
  points the way it moves. At a sharp corner (\|yaw error\| >
  `traj3d_turn_threshold_deg`) the trajectory clock freezes, the copter holds
  position and turns in place; after a turn that actually changed the heading
  it then holds for `traj3d_turn_pause` s (default 1.0) so the front camera
  can observe (and SLAM map) the new direction before the next leg. The
  expected duration published on `/traj3d/duration` includes the turn + pause
  time.
- The host node also publishes `/mav/rel_alt` (Float32, m AGL) from
  `GLOBAL_POSITION_INT` — `nav_goal_node`'s altitude loop depends on it.

### Jazzy action-topic pitfall

rclcpp_action exposes no topic endpoints for actions — `/traj3d/plan/goal`,
`/traj3d/plan/result` etc. never appear in the graph — so liveness is checked
by node existence (`get_node_names_and_namespaces()`), not by action-topic
subscriber counts.

---

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `3-D planner rejected the goal` | goal inside the keep-out of a mapped obstacle (robot_radius 0.45 m + obstacle radius) or invalid. Move the goal (sec. 5). |
| `start inside obstacle keep-out` | the copter itself is within the keep-out of mapped cells (e.g. hovering between columns) — fly it clear (manual `/mav/move` or a manual mode change) before sending goals. |
| `goal inside obstacle keep-out` | the clicked goal is on/near a mapped obstacle — click elsewhere; check the RViz Octomap display first. |
| `start too close to the ground` | the copter is below `robot_radius` + 5 cm above the lowest mapped cell — climb first. |
| `3-D planning FAILED ... collisions ... blocked near (x, y, z)` | the simplified/raw path collides with the live OctoMap; the message names the blocked cluster. Run `traj3d_audit` on the latched trajectory, fly a shorter hop, or check for ghost cells in the RViz Octomap display. |
| `replan failed -- HOLDING (new obstacle on path, no valid route)` | a map-update replan failed mid-flight — the copter is holding (LOITER) rather than flying the stale path into the obstacle (`stop_on_replan_failure`). Re-send the goal (last click wins) or fly it clear manually. |
| Goal sent, no status change | `ros2 topic pub --once` dropped the message — re-run. Or the nav group is not up (`nav2_3d:=false`? check `ros2 node list`). |
| A goal click seems ignored | it is not — last click wins: the active navigation is replaced (status `new goal -- cancelling current navigation`). Watch `/nav/status`. |
| Takes off but never moves during `executing` | check the executor logs (`traj3d:` lines), that the mode is GUIDED, and that `/mav/rel_alt` updates. The executor rejects trajectories while disarmed or not in GUIDED. |
| Drone flies ~2 m off plan | `traj3d_origin_ned` wrong — it must carry the plugin's latched physics<->SLAM offset (the default is calibrated; SLAM_MODE_CONTROL.md). |
| Takeoff timeout | `/mav/rel_alt` not updating (telemetry), or the known wedged-props state after repeated arm/takeoff/land cycles: `docker compose -f compose.sim.yaml down && ./start_sim.sh`. |
| Edits to params/nodes have no effect | the launch reads the **install** space — `colcon build` + stack restart required (`./start_sim.sh` rebuilds on start). |
| GUIDED position control dead in general | SLAM GPS injection off — start with `rtabmap_gps:=true` (default). See `SLAM_MODE_CONTROL.md`. |
| `/map` or OctoMap empty | SLAM still building (~1-2 min after t=30s). The planner needs a `ColorOcTree` on `/octomap_binary` (RTAB-Map with OCTOMAP enabled). |
| `mavlink_cmd_node` never logs `MAVLink connected` | SITL not up yet (starts t=10s; the node retries), or another client owns TCP 5760 — SITL streams to the **first** client only. |
| Planner/arrival checks dead mid-session (TF "two or more unconnected trees") | perception collapse: Gazebo stereo cameras went blank (`stereo_odometry` `fromImageEmpty=1`), `/odom` silent, `odom->base_link` TF froze. Unrelated to nav changes; fix: restart the stack (`./start_sim.sh`). |

---

## 11. Verified flights

- **2026-12-27 (Phase A, executor):** parametric synthetic trajectories
  (circle/figure8/ramp via `synthetic_traj_node`) streamed through the traj3d
  executor; the `traj3d_origin_ned` calibration was measured.
- **2026-12-29 (end-to-end 3-D goal):** `/nav/goal` map (2.0, 0.0, AGL 2.5):
  arm -> takeoff 2.5 m -> InformedRRT* (2.03 s, 51 samples, 1.99 m, 0
  collisions) -> executor streamed LOCAL_NED setpoints -> `ARRIVED at goal`
  -> LOITER. Final map (2.120, 0.009, 2.505): 0.12 m error. A direct PlanPath
  request while disarmed also validated the planner + `traj3d_audit`
  (62/62 collision-free), with the executor correctly rejecting the
  trajectory ("not armed").
- Full progress log, obstacle scenarios and the known collision finding:
  `TRUE_3D_NAVIGATION_PLAN.md`.

To reproduce: send the goal in section 1 while echoing `/nav/status`.

---

## 12. File map

All paths relative to `data/project_ws/` (container: `/root/data/project_ws/`).
Edit files under `data/` **only inside the container** (bind-mount rule);
rebuild with `colcon build <pkg>` and restart via `./start_sim.sh`.

| File | Role |
|---|---|
| `src/fpv_ardupilot/fpv_ardupilot/nav_goal_node.py` | goal orchestrator (arm -> takeoff -> GUIDED -> PlanPath -> goal check -> hold/land) |
| `src/fpv_ardupilot/fpv_ardupilot/mavlink_cmd_node.py` | MAVLink bridge; hosts the traj3d executor; `/mav/rel_alt` publisher |
| `src/fpv_ardupilot/fpv_ardupilot/traj3d_executor.py` | LOCAL_NED position-streaming executor (mavlink_cmd_node mixin) |
| `src/fpv_ardupilot/fpv_ardupilot/frames.py` | shared map->NED transform helper (rtabmap_gps_node + traj3d executor) |
| `src/fpv_ardupilot/fpv_ardupilot/planner_status_node.py` | RViz planner-status text markers |
| `src/fpv_ardupilot/fpv_ardupilot/goal_bridge_node.py` | RViz "2D Goal Pose" -> `/nav/goal` bridge (section 4.1) |
| `src/fpv_ardupilot/fpv_ardupilot/synthetic_traj_node.py` | parametric 3-D test trajectories (Phase A spike) |
| `src/fpv_ardupilot/fpv_ardupilot/random_goal_node.py` + `random_goal.py` | random goal sampler |
| `src/fpv_3d_nav/` | true 3-D nav package: Trajectory3D/PlanPath interfaces, `path_planner_3d` (OMPL over the live OctoMap + failure-path markers), `octomap_filter_node` (noise-blob filter, section 6.5), `traj3d_audit` (post-hoc collision audit) |
| `src/fpv_rviz_plugins/` | RViz panel plugins: `Nav3DStatusPanel` side panel (section 6.3) |
| `src/ros_gz_example_bringup/launch/ardupilot.launch.py` | nav wiring: `nav2_3d:=` arg, t=60s nav group, t=30s octomap_filter, t=0 goal_bridge |
| `src/ros_gz_example_bringup/config/octomap_filter_node.yaml` | OctoMap noise-filter tuning (section 6.5) |
| `scripts/random_goal_campaign.py` | random-goal campaign runner |

Removed 2026-12-30 (Nav2 2-D): `src/ros_gz_example_bringup/config/nav2_params_fpv.yaml`,
the Nav2 bringup + lifecycle wiring in `ardupilot.launch.py`, the `nav_vel_*`
velocity bridge in `mavlink_cmd_node.py`, the `NavigateToPose` path in
`nav_goal_node.py`, and the `nav2_msgs` dependency. The diff-drive Nav2 files
(`diff_drive.launch.py`, `nav2_params_sim.yaml`, `nav2_params_rpi.yaml`,
`activate_nav2_lifecycle.sh`, `fpv_nav2_bridge/`) are untouched.

---

## 13. Related docs & known limitations

- `SLAM_MODE_CONTROL.md` — GPS-less position injection (the foundation).
- `TRUE_3D_NAVIGATION_PLAN.md` — 3-D nav design, progress log, known issues.
- `../../FLIGHT_STEPS.md` — manual arm/takeoff/land quick guide.
- `AGENTS.md` — startup rules (build2.sh entrypoint, single instance).

Limitations / extension points:

- **Single goal only.** Multi-waypoint = a small `nav_goal_node` extension
  (chain PlanPath goals). (Concurrent goals are handled: last click wins.)
- **No independent obstacle-stop layer** — the planner's sphere validity check
  (+ post-plan re-check) is the only collision protection, and `unknown_policy:
  free` means unmapped thin obstacles are passable (2026-12-29 collision
  finding). The map-update replan + `stop_on_replan_failure` (hold on replan
  failure) mitigates the stale-path crash (2026-12-31), but a reactive
  obstacle-stop in the executor (check the path ahead against the live map
  every cycle) is the proper fix for close-range obstacles.
- **OctoMap ghost cells** (2026-12-31 finding): long low hovers (especially
  between the `column_field` columns) accumulate stereo-depth-noise cells with
  no physical counterpart around the copter; the planner then rejects every
  path from that position ("stranded"). Mitigations: fly/climb out (manual
  takeover), restart the stack for a fresh map, avoid low hovers in clutter,
  and watch the RViz **Octomap** display for ghosts. The display now shows the
  denoised map (`octomap_filter_node`, section 6.5 — small clusters are
  removed with the same criterion the planner's collision check uses), but the
  ghost-cell root cause is on the mapping side (RTAB-Map occupancy raytrace
  clearing / stereo min-range crop) and remains a candidate follow-up.
- No terrain following; goals are point-to-point in the map frame.
- `auto_land` defaults to false (LOITER hold at the goal).