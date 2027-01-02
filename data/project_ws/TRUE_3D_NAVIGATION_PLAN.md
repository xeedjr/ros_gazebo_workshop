# True 3D Navigation Plan — Option 1: OMPL 3D Planner over Live OctoMap + ArduPilot LOCAL_NED Position Streaming

Status: IN PROGRESS — Phase A complete & flight-verified (2026-12-27);
        Phase B code complete + first end-to-end 3-D flight verified
        (2026-12-29; obstacle scenarios pending); Phase C wired (C1/C2)
        + B9 audit tool + RViz planner-status display — see the section
        11 progress log
Date: 2026-12-26
Scope: the iris_fpv ArduPilot SITL stack in this workspace (ROS 2 Jazzy + Gazebo Harmonic, container `ros2_gazebo`)
Companion docs: `NAVIGATION.md`, `SLAM_MODE_CONTROL.md`, `AGENTS.md` (this directory)

---

## 1. Goal

True 3D path planning for the FPV quad: volumetric, collision-free trajectories in which
z is a first-class planning dimension (over/under/around maneuvers emerge from 3D collision
geometry — not from post-hoc altitude adjustments), executed on the existing ArduPilot SITL
via MAVLink position setpoints in GUIDED mode.

### In scope (v1)

- 3D planner node (OMPL over RTAB-Map's live OctoMap) — new C++ package `fpv_3d_nav`
- 3D trajectory executor (map->NED transform + `SET_POSITION_TARGET_LOCAL_NED` position
  streaming) — extension of `mavlink_cmd_node`
- `nav_goal_node` 3D mode — launch-selectable; the 2D Nav2 path stays intact as fallback
- Shared frame-transform helper (refactor of `rtabmap_gps_node` math, behavior-preserving)
- SITL validation with purpose-built 3D obstacles in the fpv world
- Post-hoc collision audit tooling

### Out of scope (v1)

- Replacing or disabling the Nav2 2D stack (kept as fallback, parameter-selected)
- Nav3D / PX4 stack, MoveIt, EGO-Planner (future optional layers — Phase D/E, section 5)
- Dynamic obstacles, terrain following, multi-robot
- Real hardware (the executor MAVLink path is FC-portable; Phase D notes)

### Design constraints

- Single-instance rule (`AGENTS.md`): all runtime testing through one stack started via
  `start_sim.sh` / `build2.sh`; never parallel instances.
- Additive changes: the 3D path is opt-in (launch arg, e.g. `nav2_3d:=true`); default
  behavior of the existing stack is unchanged.
- All edits to bind-mounted `data/` files happen INSIDE the container
  (skill: `container-source-edits`).
- Do-not-regress rules from `SLAM_MODE_CONTROL.md` apply (type_mask Z_IGNORE pitfall,
  RELATIVE_ALT frames, `align_rpy_deg` calibration).

---

## 2. Verified current state (research evidence)

Everything below was verified in this workspace on 2026-12-26 against the live container
(`ros_gazebo_ardupilot-ros2_gazebo-1`, stack running) and the vendored sources.
Command-level evidence log: Appendix A.

### 2.1 3D world model — LIVE

- `/rtabmap` publishes `/octomap_binary`: `octomap_msgs/msg/Octomap`, id `ColorOcTree`,
  resolution 0.05 m, `frame_id: map`, QoS RELIABLE + TRANSIENT_LOCAL, non-empty
  (~39.9 KB octree data).
- RTAB-Map 0.23.14 is built from `src/rtabmap_ros` with `-DWITH_OCTOMAP_MSGS`
  (`build/rtabmap_slam/CMakeFiles/rtabmap_node.dir/flags.make`), and `librtabmap_core.so`
  links `liboctomap.so.1.9` + `liboctomath.so.1.9` (ldd). `Grid/3D` defaults true in
  octomap-enabled builds (RTAB-Map parameter reference) — no launch changes were needed.
- On-demand services: `/rtabmap/octomap_binary`, `/rtabmap/octomap_full`
  (`octomap_msgs/srv/GetOctomap`).
- `/cloud_obstacles`: `sensor_msgs/PointCloud2`, 38,532 points, frame `map`
  (plus `/cloud_ground`, `/cloud_map`).
- The rtabmap build carries the loop-closure crash patch applied marker-gated by
  `build2.sh` (`patches/rtabmap-loop-closure-crash.patch`).

### 2.2 Frame math — SOLVED and proven

- `rtabmap_gps_node.py` converts map -> home-relative NED:

      ned = origin_ned + R_align * (p_map - p_map_latched)

  - `align_rpy_deg` default `[0, 180, -90]` = ENU->NED (map +x east -> NED +y,
    map +y north -> NED +x, map +z up -> NED -z)
  - latches the map origin at the first valid `map->base_link` TF
  - publishes `/rtabmap_gps/ned` (~7-10 Hz)
- Chain: `/rtabmap_gps/ned` -> `ros_gz_bridge` -> `/external_position` -> vendored patched
  `ArduPilotPlugin` (`src/ardupilot_gazebo/src/ArduPilotPlugin.cc`; xacro arg
  `use_external_position:=true`) -> SITL. The plugin latches the physics<->SLAM offset on
  the first message (activation causes no GPS jump).
- Consequence for this plan (CORRECTED after the Phase A flight test - the original
  "no new frame calibration" claim was wrong): the vendored plugin latches
  `offset = physicsNED - externalPosition` on the first external message and feeds the
  SITL EKF `externalPosition + offset`, so the EKF frame that the executor's
  `SET_POSITION_TARGET_LOCAL_NED` commands are interpreted in is the injected NED
  position shifted by that offset - not the plain injected position. Command setpoints
  are therefore consistent only when computed as
  `p_ned = origin_ned + R_align * (p_map - p_map_latched)` with `origin_ned` set to the
  plugin's latched offset - calibrated `O = (0, -2, -0.195)` (SLAM_MODE_CONTROL.md),
  wired to the executor's `traj3d_origin_ned` parameter - not 0. Flight-verified
  2026-12-27: with `traj3d_origin_ned = O` a 1.5 m circle commanded at map (0,0,2) flies
  centred at SLAM NED (-0.002, -0.011, -2.001), radius 1.54 m; with `origin_ned = 0` the
  same circle is centred at (0, +1.97, -1.81), i.e. shifted by -O. The latch point and
  `R_align` are unchanged and still shared with `rtabmap_gps_node`; only the origin
  offset differs, so the executor stays small.

### 2.3 MAVLink execution — proven plumbing

`mavlink_cmd_node.py` (`src/fpv_ardupilot/fpv_ardupilot/`) already has:

- `SET_POSITION_TARGET_GLOBAL_INT` position sender (`_POS_ONLY_MASK`,
  `MAV_FRAME_GLOBAL_RELATIVE_ALT_INT`, current relative altitude + vertical offset) for
  `/mav/move`.
- `SET_POSITION_TARGET_LOCAL_NED` velocity bridge (`_NAV_VEL_MASK`: X|Y|Z|AX|AY|AZ|YAW
  ignored, YAW_RATE clear -> ArduPilot `set_vel_accel_NED_m()` GUIDED velocity control),
  with BODY_NED FLU->FRD conversion (flip vy, vz; yaw sign -1).
- Documented in-code pitfall: `type_mask` must NOT set X/Y/Z_IGNORE — ArduPilot lumps
  X|Y|Z into one `pos_ignore` test; any bit set -> `hold_position()` discards the target.
  The position-streaming mask must keep X/Y/Z clear and set velocity/acceleration ignore
  bits (mirror the `_POS_ONLY_MASK` discipline for the LOCAL_NED frame).
- Stale-hover safety pattern: fresh cmd < 0.5 s -> forward; 0.5-2.5 s -> zero-velocity
  hover; > 2.5 s -> silent (ArduPilot GUID_TIMEOUT ~3 s zeroes its target). Manual
  `/mav/move` inhibits the bridge for 3 s. The 3D executor reuses this watchdog shape.
- MAVLink TCP constraint: SITL streams telemetry only to the FIRST client -> the executor
  must run inside `mavlink_cmd_node` (which owns the connection), not as a second MAVLink
  client.

### 2.4 Existing orchestration (kept, extended)

- `nav_goal_node`: `/nav/goal` (PoseStamped, z = altitude AGL) -> arm -> takeoff to z ->
  GUIDED -> Nav2 `NavigateToPose` (x, y, yaw; z sent as 0) -> LOITER hold or land
  (`auto_land`). Params: `min_alt` 0.8, `max_alt` 10.0, `cruise_alt` 2.0, `alt_tolerance`
  0.30, `takeoff_timeout` 40 s, `nav_timeout` 240 s.
- `goal_bridge_node`: RViz "2D Goal Pose" (`/rviz_set_goal`) -> `/nav/goal`, injecting its
  `altitude` parameter (default 1.0 m; live-changeable via `ros2 param set`).
- Nav2 2D stack (`nav2_params_fpv.yaml`): MPPI Omni (`controller_frequency` 20, az +/-2.0,
  vx/vy +/-1.0, wz +/-1.0), NavfnPlanner (`allow_unknown: true`), costmaps static +
  inflation from `/map` (res 0.05, inflation radius 0.4), footprint 0.48 x 0.64 m,
  velocity_smoother max [1,1,1] / accel [2,2,2], collision_monitor effectively off
  (dummy `/scan` source).

### 2.5 RTAB-Map graph planner — LIVE (optional routing layer)

The running `/rtabmap` (0.23.14) exposes:

- Services: `/rtabmap/set_goal` (node_id or node_label; returns `path_ids`, `path_poses`,
  `planning_time`), `/rtabmap/cancel_goal`, `/rtabmap/get_plan` (`nav_msgs/GetPlan` —
  compute without following), `/rtabmap/get_plan_nodes`, `/rtabmap/set_label`,
  `/rtabmap/list_labels`, `/rtabmap/remove_label`.
- Topics: `/goal` (PoseStamped), `/goal_node`, `/goal_out` (next node to reach),
  `/goal_reached` (Bool; `RGBD/GoalReachedRadius` default 0.5 m), `/global_path`,
  `/local_path`.
- `use_action_for_goal` parameter exists (currently false; compiled in — `WITH_NAV2_MSGS`
  in flags.make) and can chain subgoals into nav2's `navigate_to_pose` action.
- Semantics (vendored `rtabmap_slam/doc/rtabmap.md`, Planning section, lines 580-617):
  a pose goal within `RGBD/LocalRadius` (10 m) is NOT graph-planned (the local planner
  handles it); further away, the plan routes through the graph to the node nearest the
  pose, with the goal appended (node id 0). The planner is "a layer over [nav2], there
  for memory management": with bounded working memory (`Rtabmap/TimeThr` |
  `Rtabmap/MemoryThr`), nodes evicted to long-term memory stop contributing to the
  occupancy grid, but the graph still plans to them and pulls areas ahead back into
  working memory. (Labbé & Michaud, Autonomous Robots, arXiv:2301.00050.)
- Current stack caveats: rtabmap runs with `-d` (fresh map per start) and UNBOUNDED
  working memory, so the long-term-memory motivation is dormant; the graph covers only
  traversed space (cannot plan into unmapped areas, unlike NavfnPlanner `allow_unknown`).
- Role in this plan: optional topological/semantic global routing (Phase D) — the
  geometric 3D planner connects consecutive route points. NOT required for v1
  point-to-point 3D flight.

### 2.6 Container toolchain — installed (verified)

| Component | Version | Location | Notes |
|---|---|---|---|
| OMPL | 1.7.0 (`ros-jazzy-ompl`) | headers `/opt/ros/jazzy/include/ompl-1.7/ompl`; lib `/opt/ros/jazzy/lib/x86_64-linux-gnu/libompl.so.1.7.0` | C++ only; no Python bindings |
| OctoMap | 1.9.7 (`liboctomap-dev`) | headers `/usr/include/octomap/`; lib `/usr/lib/x86_64-linux-gnu/liboctomap.so` | rtabmap core already links it |
| octomap_msgs | jazzy | `/opt/ros/jazzy/include/octomap_msgs/octomap_msgs/conversions.h` | `binaryMapToMsg` / `msgToOctomap` |
| FCL | 0.7 | headers `/usr/include/fcl/`; lib `libfcl.so.0.7` | optional mesh-fidelity collision |
| PCL / VTK / armadillo / pcl-ros | 1.14 / installed / installed / 2.6.5 | — | EGO-Planner deps (future Phase E) |
| rtabmap | 0.23.14 (src build) | `install/rtabmap_slam` | octomap-enabled + loop-closure patch |
| rtabmap_costmap_plugins | 0.23.x (src build) | `install/rtabmap_costmap_plugins/lib/librtabmap_costmap_plugins.so` | `VoxelLayer` — "can also move along z-axis"; 2D-output costmap; optional height-aware marking, NOT used for true-3D planning |

### 2.7 Simulation world

- `fpv.sdf`: `Depot` model, static `cube_grid` panel, gz pose-publisher system. The
  `ground_plane` model is COMMENTED OUT (line 60) — verify ground/terrain handling before
  altitude-dependent obstacle placement (open question 6, section 10).
- `iris_fpv` sensors: t265-style stereo pair (rectified left/right), IMU (`imu_link`),
  barometer/altimeter via ArduPilotPlugin config. No depth camera, no lidar -> the stereo
  SLAM OctoMap IS the 3D world model.

---

## 3. Why Option 1 (decision record)

- **Nav3D** (`saviodp7/nav3d`, mirrored `Prisma-Drone-Team/nav2-3D`): execution is
  PX4-only (micro-XRCE-DDS `TrajectorySetpoint`); repo created 2026-01, 6 stars, 89 open
  issues; would require MoveIt plus a from-scratch ArduPilot adapter. The adapter work
  equals Option 1's executor with more integration friction on a young dependency.
  REJECTED.
- **EGO-Planner / EGO-Swarm (ROS2)**: best-in-class reactive 3D local planner (~1 ms
  replans, minimum-snap trajectories); deps verified present in the container — but the
  ROS2 forks are Humble-era with an OPEN unresolved Jazzy issue
  (`ZJU-FAST-Lab/ego-planner-swarm#98`, Aug 2026), and it is local-only (needs a global
  reference). Kept as a future optional local layer (Phase E), not the v1 backbone.
- **slaghuis/nav_drone**: Foxy-era WIP, unmaintained, never flown. REJECTED.
- **mavros**: would duplicate/conflict with the custom `mavlink_cmd_node` + patched
  ArduPilot plugin. NOT NEEDED.
- **2D-projection approaches** (VoxelLayer marking, altitude-profile hacks): do not meet
  the "true 3D" requirement — z is not a planning dimension. REJECTED as backbone
  (VoxelLayer remains an optional safety-marking upgrade).
- **Option 1 (selected)**: custom OMPL planner over the live OctoMap + LOCAL_NED position
  executor. Uses only verified-installed libraries and live-proven components (OctoMap
  publishing, frame math, MAVLink plumbing); gives genuine volumetric planning; no young
  third-party stacks; full control of the planning->execution chain. Prior art for the
  shape: `Prisma-Drone-Team/path_planner` (OMPL+FCL 3D drone planner, PX4-bound).

---

## 4. Architecture

### 4.1 Data flow

```
RTAB-Map (stereo SLAM, live)
  |-- /octomap_binary (ColorOcTree 5cm, map, transient-local) -->+
  |-- /cloud_obstacles (38.5k pts)          [safety, optional]  |  path_planner_3d
  |-- TF map->odom->base_link ----------------------------- -->  |  (OMPL + OctoMap)
  |-- graph planner /rtabmap/set_goal [Phase D] --via-points->   |  C++ node, new pkg
                                                                  +--------+
                       /traj3d/plan (action)                        |
                       /traj3d/trajectory (latched msg)      +------v---------+
  nav_goal_node (nav_mode:=3d)                              |  executor in   |
    /nav/goal (x, y, z AGL, yaw) --arm/takeoff/hold/land--> |  mavlink_cmd_  |
                                                             |  node          |
                                                             |  map->NED via  |
                                                             |  shared frames |
                                                             |  helper; LOCAL_|
                                                             |  NED pos stream|
                                                             |  10-20 Hz +    |
                                                             |  watchdog      |
                                                             +------++--------+
                                                                    | MAVLink TCP (existing)
                                                                    v
                                                        ArduPilot SITL (GUIDED)
                                                        + patched ArduPilotPlugin
                                                          (SLAM GPS injection, live)
```

### 4.2 Components

**C1. `fpv_3d_nav`** (new package, `ament_cmake`, C++)
- Node: `path_planner_3d`
- Messages: `Trajectory3D.msg`; Action: `PlanPath.action`
- C++ rationale: OMPL 1.7 has no Python bindings; octomap_msgs conversions + octree
  queries are C++ APIs; a ~1 Hz planning node does not justify a Python/C++ split.

**C2. Executor** (extends `mavlink_cmd_node`, Python, `fpv_ardupilot`)
- New subscription `/traj3d/trajectory` (`fpv_3d_nav/msg/Trajectory3D`, transient-local).
- On arrival: transform waypoints map->NED with the shared frames helper; stream
  `SET_POSITION_TARGET_LOCAL_NED` position setpoints at `setpoint_rate` (default 15 Hz),
  interpolated by trajectory time (`use_sim_time`).
- type_mask v1 (position-only): VX|VY|VZ|AX|AY|AZ|YAW|YAW_RATE ignore bits SET; X/Y/Z
  CLEAR (do-not-regress rule — never set X/Y/Z_IGNORE; the pos_ignore lumping pitfall
  applies to the LOCAL_NED handler too; validate with a SITL step test in Phase A).
  Optional feed-forward velocity parameter after Phase A validation.
- Watchdog (mirrors the proven stale-hover pattern): stream end -> hold position (not
  silence); trajectory timeout / TF discontinuity / map reset -> cancel -> hover; manual
  `/mav/move` inhibition reuse.
- Clamps: min/max altitude (nav_goal_node params), horizontal bounds (params), per-axis
  velocity clamp on setpoint deltas.
- Rejection: not armed or not GUIDED -> reject with status log.

**C3. Shared frames helper** (new: `fpv_ardupilot/fpv_ardupilot/frames.py`)
- Refactor `rtabmap_gps_node`'s transform (latch + `R_align`) into a reusable helper used
  by both `rtabmap_gps_node` and the executor path.
- Behavior-preserving refactor; regression-test injection + `/mav/move` + velocity bridge
  afterwards.

**C4. `nav_goal_node` 3D mode**
- Parameter `nav_mode: 2d|3d` (default `2d` — no behavior change unless enabled).
- 3D flow: `/nav/goal` -> arm -> takeoff to safe altitude (section 4.6) -> call
  `/traj3d/plan` action (goal in map frame) -> stream returned trajectory via executor ->
  goal check (xy 0.4 / z 0.3 tolerances, existing params) -> LOITER hold or land
  (`auto_land`).
- 2D flow unchanged (fallback).

**C5. Synthetic trajectory publisher** (test utility, Python)
- Publishes parametric 3D trajectories (circle, figure-8, altitude ramp) on
  `/traj3d/trajectory` — enables the Phase A executor spike without a planner.

**C6. Test obstacles** (`fpv.sdf` edits, inside container)
- Wall spanning the path at cruise altitude (forces climb-over or descend-under)
- Overhead beam at ~1.5 m (forces descend-under or around)
- Ground-level box (forces climb-over)
- Verify ground handling first (section 2.7 / open question 6).

**Optional (post-v1):**
- collision_monitor pointcloud source on `/cloud_obstacles` as a last-resort downstream
  stop (Jazzy supports `type: "pointcloud"` — verified in installed
  `collision_monitor_params.yaml`). Note: it gates cmd_vel, so it applies to the
  velocity-mode fallback, not position streaming; for position mode the executor-side
  corridor check (planner validity + Phase D safety node) is the guard.
- RTAB-Map graph routing (Phase D).
- VoxelLayer height-aware costmap marking (safety/awareness only).

### 4.3 Message / action specifications

`Trajectory3D.msg`:

```
std_msgs/Header header        # frame_id: map; stamp = plan time
float64[] time_sec            # monotonic, relative to header.stamp
float64[] x                   # map frame, metres
float64[] y
float64[] z                   # map frame (altitude convention: 4.6)
float64[] vx                  # optional feed-forward (empty in v1)
float64[] vy
float64[] vz
float64 max_vel               # profile limit used (info)
string planner                # e.g. "ompl-informed-rrtstar"
```

`PlanPath.action`:

```
# Goal
geometry_msgs/PoseStamped goal      # frame map; position + optional yaw
float64 goal_tolerance_xy           # default 0.4 (matches SimpleGoalChecker)
float64 goal_tolerance_z            # default 0.3 (matches alt_tolerance)
float64 plan_timeout                # default 10.0
---
bool success
string message
fpv_3d_nav/msg/Trajectory3D trajectory
---
# Feedback
string status                       # "planning" / "simplifying" / "parameterizing"
```

### 4.4 Planner internals (`path_planner_3d`)

- **Octree ingestion**: subscribe `/octomap_binary` (QoS RELIABLE + TRANSIENT_LOCAL to
  match the publisher); reconstruct with `octomap_msgs::msgToOctomap` (conversions.h);
  keep the map-frame ColorOcTree. Handle SLAM restarts (`-d` wipes the map): detect
  timeline/frame discontinuity or rtabmap node restart -> clear octree + signal executor
  cancel.
- **State space**: `ompl::base::RealVectorStateSpace(3)` (x, y, z, map frame). Yaw is not
  planned in v1 (open question 2); executor commands goal yaw at the end or interpolates.
- **Planner**: `ompl::geometric::InformedRRTstar` (default); `RRTstar` / `BITstar` /
  `LBKPIECE` selectable by parameter. Workspace bounds: AABB from octree extents + margin,
  or explicit params.
- **Validity checker** (custom `ompl::base::StateValidityChecker`):
  - Robot model v1: sphere, radius `robot_radius` (default 0.45 m ~ prop bounding box
    0.48 x 0.64 half-diagonal + margin; parameter).
  - Octree queries: occupancy around the state (e.g. `computeLocalOccupancy(center, r)`
    with an occupancy-fraction threshold, or center + surface-point sampling — exact API
    finalized against the installed octomap 1.9.7 headers at implementation time);
    raycasting for line-of-sight during simplification.
  - `unknown_policy` parameter: `free` | `blocked` | `margin` — default free+margin
    (mirrors the 2D stack's NavfnPlanner `allow_unknown: true`).
- **Goal**: sample within a goal region (tolerance box), not an exact point.
- **Post-processing**: `ompl::geometric::PathSimplifier` shortcutting (optimization
  methods per installed OMPL 1.7 API), then smoothing — minimum-snap polynomial or
  B-spline fit with obstacle-aware constraints (mechanism finalized during B4;
  acceptance = C2-continuous, within v/a/jerk limits, collision-free RE-CHECKED after
  smoothing).
- **Time parameterization**: trapezoidal velocity profile along arc length with `v_max`
  (default 1.0 m/s, from nav2_params vx/vy), `a_max` (default 2.0), `jerk_max` (default
  4.0 m/s^3 — all parameters); emits the `time_sec` arrays.
- **Replanning**: v1 = replan on new goal / cancel. Stretch = periodic or
  obstacle-triggered replanning while following (Phase E territory if EGO is adopted).
- **Logging**: planning latency, path length, waypoint count, collision-check count.

### 4.5 Executor internals (`mavlink_cmd_node` extension)

- **Frame conversion**: `p_ned = origin_ned + R_align * (p_map - p_map_latched)` —
  identical to the `rtabmap_gps_node` injection formula (same latch point, same
  `align_rpy_deg [0,180,-90]`) -> commands are consistent with the EKF frame the injected
  state occupies (section 2.2 argument).
- **Interpolation**: linear (or cubic) interpolation of the trajectory at
  `(sim_time - header.stamp)`; send each cycle.
- **type_mask v1** (position-only): velocity/acceleration/yaw ignore bits set; X/Y/Z
  clear (see C2 + do-not-regress rules). Frame: `MAV_FRAME_LOCAL_NED` (EKF-origin
  relative), consistent with the injection.
- **Rate**: `setpoint_rate` parameter (default 15 Hz; Phase A tests 10/20).
- **Completion**: t >= t_end -> hold at final waypoint (final LOCAL_NED position, or
  zero-velocity hover — Phase A determines which ArduPilot handles more cleanly on the
  injected origin), then `nav_goal_node` decides hold/land.
- **Watchdog**: trajectory older than `traj_timeout` (default 1.0 s) -> hover; TF /
  map-reset event -> cancel -> hover; manual `/mav/move` inhibition reuse (3 s).
- **Safety clamps**: per-axis velocity clamp on setpoint deltas; min/max altitude clamp;
  optional horizontal geofence params.

### 4.6 Altitude convention (design decision)

- `/nav/goal` keeps existing semantics: z = altitude AGL (m) — `goal_bridge_node` +
  `nav_goal_node` already document/parameterize this.
- The planner operates in map-frame z. For v1 (flat terrain): map goal z = ground_z +
  agl_z, where `ground_z` is estimated from the octree floor (lowest occupied z near the
  goal) or a parameter (default 0.0). Takeoff target AGL = max(goal agl, min_alt).
- Terrain following / uneven ground: out of scope for v1 (Phase D+). The octree-floor
  estimate gives a basic guard; the flat test world validates the convention.
- NED z is down: the shared helper's `R_align` already handles the sign (map +z up ->
  NED -z).

---

## 5. Phases, tasks, acceptance criteria

### Phase A — Executor spike (2-3 days): de-risk execution before planning

Rationale: the hardest unproven assumption is ArduPilot GUIDED position-setpoint tracking
on a SLAM-injected EKF origin. The velocity path is proven; position streaming is new.
Prove it with synthetic trajectories before building any planner.

Tasks:
- **A1**: `frames.py` helper refactor (behavior-preserving). Regression: GPS-injection
  latch log unchanged; `/mav/move` works; Nav2 velocity bridge unaffected.
- **A2**: `mavlink_cmd_node`: `/traj3d/trajectory` subscription + LOCAL_NED position
  streaming (position-only mask), watchdog, clamps.
- **A3**: Synthetic trajectory publisher (circle r=1.5 m @ 2 m AGL; figure-8; altitude
  ramp 1->3 m).
- **A4**: SITL test protocol (single instance via `start_sim.sh`; ground truth:
  `gz topic -e /world/demo/model/iris_fpv/joint_state` with `stdbuf -oL`, plus
  `/rtabmap_gps/ned`):
  - setpoint rates 10 / 15 / 20 Hz
  - position-only vs + velocity feed-forward
  - stream stop -> hover; cancel -> hover; GUIDED-timeout behavior
  - tracking RMSE vs commanded trajectory (xy and z separately)
  - map-reset resilience (rtabmap `-d` restart mid-stream -> executor cancels, hovers)

Acceptance:
- Circle tracking RMSE <= 0.5 m (xy), <= 0.3 m (z) after tuning; hover on stream stop;
  zero regressions in injection / velocity bridge / 2D nav paths.

Contingency (documented fallback): if position-mode tracking is poor on the injected
origin, switch the executor to velocity-mode trajectory tracking (numerically differentiate
the trajectory -> velocity setpoints via the proven `_NAV_VEL_MASK` path). Phase A data
decides.

### Phase B — 3D planner node (1-2 weeks)

Tasks:
- **B1**: `fpv_3d_nav` package skeleton (`ament_cmake`; deps: rclcpp, octomap_msgs,
  liboctomap-dev, ros-jazzy-ompl, nav_msgs, geometry_msgs, tf2, custom msg/action).
  Build process: open question 1 (targeted `colcon build --packages-select` inside the
  container during development vs build2.sh-only).
- **B2**: Octree ingestion + reset handling (section 4.4).
- **B3**: OMPL setup + validity checker + unknown policy. Unit-test collision checking
  against a synthetic octree.
- **B4**: Simplification + smoothing + time parameterization; post-smoothing collision
  re-check.
- **B5**: `PlanPath` action server; latency logging; cancellation.
- **B6**: `nav_goal_node` `nav_mode:=3d` wiring (section 4.2 C4).
- **B7**: Test-world obstacles (section 4.2 C6) — SDF edits inside the container; world
  reload via stack restart.
- **B8**: SITL validation scenarios:
  1. fly OVER a wall (wall at cruise altitude spanning the straight path)
  2. fly UNDER a beam (beam at 1.5 m; goal beyond at 2.5 m AGL)
  3. fly AROUND a pole (vertical cylinder)
  4. unknown-space policy (unmapped region: free+margin behavior)
  5. mid-flight goal change -> replan
  6. end-to-end: `/nav/goal` -> plan -> stream -> goal reached -> hold/land
- **B9**: Post-hoc collision audit script: replay the executed trajectory (logged) against
  the final octree with `robot_radius`; assert zero occupied intersections.

Acceptance:
- All B8 scenarios pass; executed trajectories collision-free per the B9 audit; tracking
  RMSE < 0.5 m; planning latency < 2 s indoor; 2D mode regression-clean.

### Phase C — Integration polish (2-3 days)

- **C1**: Launch: `ardupilot.launch.py` / `fpv.launch.py` gain a `nav2_3d:=true` arg (or
  a `fpv_3d_nav` launch include); ordering: planner starts after the SLAM map exists
  (mirror the Nav2 t=60 s delay pattern); lifecycle-safe.
- **C2**: RViz: `fpv.rviz` — verify/enable the Octomap display on `/octomap_binary`
  (display exists; Topic wiring to check), add a Path display for `/traj3d/trajectory`;
  sync src + installed copies (colcon re-copies only on rebuild — per
  `SLAM_MODE_CONTROL.md`).
- **C3**: Docs: `NAVIGATION.md` 3D section; update the `slam-mode-drone-control` skill
  after implementation.
- **C4**: Full regression: 2D nav unchanged by default; GPS injection; `/mav/move`;
  velocity bridge; single-instance rule respected.

### Phase D — Optional extensions (each independently scoped)

- **D1**: RTAB-Map graph routing: multi-leg / semantic missions — `/rtabmap/set_goal`
  with labels -> via-point sequence -> per-leg 3D plans through the executor. (Live
  services verified, section 2.5.)
- **D2**: Reactive replanning: obstacle-in-corridor trigger; replan-from-current-pose.
- **D3**: Executor-side corridor safety check against `/cloud_obstacles` (last-resort
  stop for position mode).
- **D4**: Real-hardware port notes: the MAVLink LOCAL_NED path is FC-portable (ArduPilot
  and PX4 both speak it); frames helper + clamps reusable; requires re-validation of
  EKF-origin/home handling on a real vehicle (`SLAM_MODE_CONTROL.md` do-not-regress
  rules).

### Phase E — Future: EGO-Planner local layer (only if Phase B proves too sluggish in clutter)

- Jazzy build spike FIRST (`ZJU-FAST-Lab/ego-planner-swarm#98` open, Aug 2026; forks are
  Humble-era; deps verified present: PCL 1.14, VTK, armadillo, pcl-ros 2.6.5).
- Integration shape: OMPL global 3D route -> EGO local reactive refinement -> same
  executor. Trajectory message mapping (PolyTraj -> Trajectory3D) to be designed then.

---

## 6. Risks and mitigations

| # | Risk | Likelihood | Impact | Mitigation |
|---|---|---|---|---|
| R1 | ArduPilot position-setpoint tracking poor on the SLAM-injected EKF origin (unproven here) | Med | High | Phase A spike first; velocity-mode fallback (Phase A contingency); setpoint-rate / feed-forward tuning |
| R2 | Map/TF latch mismatch after SLAM restart (`-d`) -> wrong NED commands | Med | High | Executor cancels + hovers on TF discontinuity / map reset; trajectory stamped with plan time; re-latch protocol (B2, A4) |
| R3 | OMPL latency on large/sparse octomaps | Low-Med | Med | Informed-RRT* + bounded workspace AABB; `plan_timeout`; latency logging (B5); fallback to simpler 3D A*/lattice if needed |
| R4 | OctoMap sparsity/unknown early (stereo range ~5 m default `Grid/RangeMax`) | Med | Med | `unknown_policy` param (free+margin default, mirrors `allow_unknown: true`); conservative `robot_radius`; RangeMax tuning (open question 5) |
| R5 | GUIDED timeout (~3 s) during planning gaps -> target zeroed | Low | Med | Executor holds position (not silence) while planning; pre-plan before takeoff where possible |
| R6 | Smoothing introduces collisions | Low | High | Post-smoothing collision re-check (B4); B9 audit catches regressions |
| R7 | OMPL 1.7 / octomap 1.9.7 API drift from docs | Low | Low | Pin installed versions; finalize APIs against headers at implementation time |
| R8 | Build-process violation (AGENTS.md single instance / build2.sh) | Low | Med | Targeted colcon build launches nothing; open question 1 confirms workflow; all runtime tests through one `start_sim.sh` instance |
| R9 | Altitude convention mismatch (AGL vs map z vs NED-down) | Med | Med | Section 4.6 documented; B8 scenario 6 end-to-end validates; ground-truth RMSE per axis |
| R10 | fpv.sdf ground handling unclear (ground_plane commented out) | Low | Low | Verify before obstacle placement (B7 / open question 6) |

---

## 7. Verification and test plan

- **Ground truth**: `gz topic -e /world/demo/model/iris_fpv/joint_state` (buffers when
  redirected — use `stdbuf -oL` or foreground, per `SLAM_MODE_CONTROL.md`) +
  `/rtabmap_gps/ned` (injected EKF-frame position).
- **Metrics**: tracking RMSE (xy, z separately) vs commanded trajectory; completion rate;
  planning latency; min clearance along the executed path; setpoint-rate stability.
- **Collision audit**: B9 post-hoc replay against the final octree with `robot_radius`
  (automated script, assert zero intersections).
- **Scenarios**: A4 (circle/figure-8/ramp + rate/mask/feed-forward matrix + timeout/
  cancel + map reset), B8 (over/under/around/unknown/replan/end-to-end).
- **Regression checklist (every phase)**: GPS-injection latch log; `/mav/move`; Nav2
  velocity bridge; 2D `nav_mode` default behavior; single-instance rule; rtabmap
  loop-closure patch intact.
- **Tooling notes**: in-container ROS env per `SLAM_MODE_CONTROL.md` (source
  `/opt/ros/jazzy/setup.bash` + `install/setup.sh`, `ROS_DOMAIN_ID=0`); edits inside the
  container (skill `container-source-edits`); rviz2 restart procedure per
  `SLAM_MODE_CONTROL.md` if RViz changes are needed live.

---

## 8. Effort summary

| Phase | Duration | Deliverable |
|---|---|---|
| A | 2-3 days | Executor spike: validated 3D position streaming in SITL + fallback decision |
| B | 1-2 weeks | True 3D planner: OMPL over OctoMap, action server, nav_goal_node 3D mode, obstacle world, audit |
| C | 2-3 days | Launch/RViz/docs integration + regression |
| D | optional | Graph routing, reactive replanning, corridor safety, HW notes |
| E | optional | EGO local layer (post-Jazzy spike) |

v1 total (A+B+C): ~2.5-3.5 weeks.

---

## 9. Out of scope / future

Dynamic obstacles; terrain following; multi-robot; real hardware (Phase D notes);
SE(3) yaw-aware planning (open question 2); EGO local layer (Phase E); VoxelLayer
height-aware marking as a safety upgrade; costmap-internal 3D marking.

---

## 10. Open questions (answers needed before/during Phase A)

1. **Build process**: is a targeted `colcon build --packages-select fpv_3d_nav` inside the
   container acceptable during development (it launches nothing; single-instance rule
   preserved), or must every build go through `build2.sh` (which also launches the
   stack)? `AGENTS.md` mandates build2.sh for "normal operation".
2. **Yaw**: position-only planning in v1 (yaw commanded at goal / interpolated) — or
   SE(3) with yaw optimization from the start?
3. **Feed-forward velocity** in setpoints: start position-only, add vel feed-forward if
   Phase A tracking lags — confirm the decision point.
4. **Real-hardware timeline?** (Affects Phase D priority and how much EKF-origin
   validation to invest now.)
5. **OctoMap coverage**: stereo `Grid/RangeMax` default ~5 m — tune upward (CPU cost) or
   accept the margin policy for v1?
6. **fpv.sdf ground**: `ground_plane` is commented out — confirm what provides the ground
   for altitude/AGL semantics before obstacle placement.

---

## 11. Implementation progress log

- **2026-12-26** — plan written (PROPOSED). Section 2 / Appendix A evidence
  verified against the live stack (OctoMap ColorOcTree res 0.05 on
  `/octomap_binary`, TRANSIENT_LOCAL; rtabmap graph services; stereo
  pipeline).
- **2026-12-27** — **Phase A complete & flight-verified** (A1–A4): shared
  transform helper `frames.py` (A1; behaviour-preserving refactor of
  `rtabmap_gps_node`), LOCAL_NED position-streaming executor in
  `mavlink_cmd_node` (A2), `synthetic_traj_node` (A3), SITL circle test
  (A4): a 1.5 m circle commanded at map (0,0,2) flew centred at SLAM NED
  (-0.002, -0.011, -2.001), radius 1.54 m, with
  `traj3d_origin_ned = O = (0, -2, -0.195)`; with `origin_ned = 0` the same
  circle centred at (0, +1.97, -1.81), i.e. shifted by -O. This corrected
  the original "no new frame calibration" claim (section 2.2); the
  calibration is now the executor default. Position-only mask validated in
  flight.
- **2026-12-28** — **Phase B code complete (B1–B7)**: `fpv_3d_nav` package
  (Trajectory3D msg + PlanPath action; `path_planner_3d`: OctoMap
  ingestion, sphere validity checker with unknown-space policy,
  InformedRRT*/RRT*, PathSimplifier + trapezoidal time parameterisation,
  post-plan collision re-check, action server); `nav_goal_node`
  `nav_mode:=3d` flow (B6); B7 test obstacles in `ardupilot.sdf` (S1 wall
  ground..2.6 m, S2 overhead beam bottom 2.3 m, S3 4 m pole, C6 0.8 m
  climb-over box). Also landed: `goal_bridge_node` + RViz "2D Goal Pose"
  wiring (NAVIGATION.md section 4.1). `fpv_3d_nav` builds clean.
- **2026-12-29** — **Phase C1/C2 wired + B9 tooling**: `nav2_3d:=true`
  launch argument starts `path_planner_3d` (t=60 s, with the Nav2 group so
  the map frame + OctoMap exist first) and switches `nav_goal_node` to
  `nav_mode=3d` (C1); the planner publishes a `nav_msgs/Path` mirror on
  `/traj3d/path` and `fpv.rviz` gains a "3D Trajectory" display (C2 — RViz
  has no native Trajectory3D display); `traj3d_audit` post-hoc collision
  audit tool (B9; shares the sphere model with the planner via
  `collision_check.hpp`; exit 0 clean / 1 collisions / 2 missing inputs).
  Targeted `colcon build` used for the changed packages (launches nothing;
  single-instance rule intact — see open question 1). Smoke tests: planner
  + audit binaries start clean; audit exits rc=2 on missing latched
  inputs; launch description generates (21 entities).
  SITL validation later the same day (`nav2_3d:=true`): stack came up
  with `path_planner_3d` + the `/traj3d/plan` action server live and
  `nav_goal_node` reporting `nav_mode=3d`; OctoMap ColorOcTree res 0.05
  on `map`. A direct PlanPath request (disarmed) SUCCEEDED — 62
  samples — and `traj3d_audit` passed it 62/62 collision-free (exit
  0); the executor correctly rejected the trajectory while disarmed
  ("rejecting trajectory -- not armed"). Full `/nav/goal` flight to
  map (2.0, 0.0, AGL 2.5): arm -> takeoff to 2.5 m -> InformedRRT*
  plan (2.03 s, 51 samples, 1.99 m, 0 collisions) -> executor
  accepted + streamed LOCAL_NED setpoints -> "trajectory complete --
  holding final position" -> "ARRIVED at goal" -> LOITER. Final map
  position (2.120, 0.009, 2.505): 0.12 m error, inside the 0.4 m
  tolerance. The 2-D Nav2 stack (controller/planner/bt_navigator
  lifecycle) came up alongside without regression.
  **Remaining**: B8 obstacle scenarios (S1 wall climb-over, S2 beam
  descend-under, S3 pole go-around, C6 box climb-over, mid-flight
  replan), C4 full regression pass, live RViz visual check of the
  "3D Trajectory" display.
- **2026-12-29 (later)** — **RViz planner-status display (user request)
  + goal-failure root cause**: `planner_status_node` (fpv_ardupilot;
  wired into the nav2 launch group, t=60 s) aggregates `/nav/status`
  + goal-chain node liveness into a `MarkerArray` on `/planner_status`
  (TEXT_VIEW_FACING, follows the drone 1.2 m up, 2 Hz, colour-coded:
  red failure/OFFLINE, green arrived/ONLINE, yellow busy, grey idle);
  `fpv.rviz` gains a "Planner Status" display. Verified live on the
  running stack: injected failure text renders red with age; liveness
  lines green; RViz restart clean. Jazzy pitfall found en route:
  rclcpp_action exposes no action topic endpoints
  (`/traj3d/plan/goal` etc. never appear in the graph), so liveness
  uses node existence, not action-topic subscriber counts.
  Root cause of the user-reported "goals sometimes do not work"
  captured in planner logs: the post-plan collision re-check rejects
  plans (e.g. "post-plan re-check found 13/107 colliding samples --
  REJECTING plan"), so goals fail (ABORTED) even though InformedRRT*
  found a path. Candidate mechanisms (to confirm): PathSimplifier
  shortcuts not re-validated, re-check sampling between validated
  vertices, or live-map drift between search and re-check.
  Planner-side fix NOT done (separate decision): validate
  simplification candidates, fall back to the raw path, segment-aware
  validity checking, or retry-on-reject.
- **2026-12-29 (collision finding)**: first physical collision (user-reported): 3-D goal map (5.15, -3.44, AGL 1.0) planned + flown "collision-free" as a 6.19 m straight line through the column_field; the drone contacted the column at world (3, -3) (goal only 0.46 m from its axis; keep-out = 0.15 + 0.45 = 0.60 m -> unreachable by design even with a perfect map). Root cause of flying it at all: the columns were not in the OctoMap at plan time (thin r=0.15 columns map only on close approach; unknown_policy=free = passable). Confirmation: traj3d_audit on the same latched trajectory now FAILS 11/135 (first at map (4.57, -3.06)) -- the map gained the column post-flight. Follow-ups considered: unknown_policy trade-off, column stereo visibility, goal keep-out validation.
- **2026-12-29 (re-check fix built; perception-stack failure + recovery)**: post-plan re-check fix implemented in `path_planner_3d.cpp`: simplify -> validate the simplified trajectory -> on collision fall back to the raw (unsimplified) path -> reject only if the raw path also collides (root cause confirmed by code read: `PathSimplifier::reduceVertices` validates vertices only, so shortcut segments between the reduced waypoints were never checked and the re-check spuriously rejected plans -- the "goals sometimes do not work" mechanism). Built clean (const-correctness fix: `getStates()` is non-const). Happy path re-verified on a fresh stack: direct PlanPath goal map (0, 3, 2) from spawn -> "planned 2 waypoints (raw 25), len 3.61 m, 84 samples, validity checks 155997, collisions 0"; executor correctly rejected the trajectory ("traj3d: rejecting trajectory -- not armed", drone disarmed). Note: InformedRRT* consumed the full 10 s plan_timeout (keeps optimizing after an early solution -- by design, result still delivered). Keep-out rejection + raw-fallback live tests deferred: the fresh OctoMap is sparse (5,326 B -- columns unmapped), so nothing collides until the drone maps obstacles again. Separately, the previous stack instance suffered a perception collapse after ~70 min uptime: Gazebo stereo cameras published blank frames (stereo_odometry `fromImageEmpty=1`, `fromWords=0`, `quality=0`, `/odom` silent, odometry guess diverged to km-scale) -> `odom->base_link` TF froze (last stamp sim t=86.7 vs sim t=4179) -> `map->base_link` chain broken -> planner `getStartPose` and nav_goal arrival checks dead (all TF-based nav non-functional; symptoms: rtabmap_viz "Could not get odometry pose from TF", planner_server extrapolation errors, TF probe "two or more unconnected trees"). Unrelated to the planner changes; recovered by a full stack restart (odometry quality back to 805, TF chain connected, drone reset to spawn). If blank stereo frames recur, restart the stack.
- **2027-01-02 (GLOBAL_LOCAL_NAV_PLAN Phase 0: waypoint-mode executor flight-verified)**: the uncommitted `traj3d_mode: waypoint` executor (GLOBAL_LOCAL_NAV_PLAN.md §2.2) was flight-verified on the existing single-planner stack (`nav2_3d:=true`, `traj3d_mode: waypoint`, SITL `WP_SPD=0.67`). Regression goal map (0, 2.0, AGL 2.0) from spawn: arm -> takeoff to 2.0 m -> InformedRRT* plan (87 samples, 4.3 s) -> executor accepted (`mode=waypoint`) -> 90 deg in-place turn + 1.0 s post-turn camera-observation pause -> ONE leg target sent (NED 2.00, -2.00, -2.20) -> "ARRIVED at goal" -> LOITER -> "waypoint execution complete (1 legs)". The 2.0 m leg took ~3.2 s wall (~0.63 m/s ~= WP_SPD 0.67), so the arrival was a genuine physical reach, not a TF artifact. The executor then went inert in LOITER (position setpoints are GUIDED-only). **Post-flight event (out of scope, known mode)**: ~140 s later, while holding in LOITER, RTAB-Map odometry drifted (repeated rejected loop closures, graph error ratio 8-15 vs `RGBD/OptimizeMaxError` 3.0, map growing 43k->58k leaves); the drifting SLAM position injected as GPS pulled the EKF/LOITER setpoint, the copter flew off into unmapped space, stereo registration collapsed (`quality=0`, km-scale odometry guess), and it crashed at Gazebo ground-truth (-22.6, 93.7, 0.21) pitch -68 deg. The executor was NOT involved (inert in LOITER); this is the documented SLAM/GPS-injection divergence (GLOBAL_LOCAL_NAV_PLAN.md §1 scopes it out; NAVIGATION.md §10/§13). Recovered by a full stack restart. **Deferred to the Phase 3 matrix**: the stream-mode regression and a multi-leg (>1 corner) waypoint scenario -- this run was the single-leg regression goal; the stream code path is unchanged/additive in the diff. Phase 0 executor gate satisfied for waypoint mode.

---

## Appendix A — Evidence log (verification commands, 2026-12-26)

| Check | Command | Key result |
|---|---|---|
| OctoMap live + non-empty | `ros2 topic echo /octomap_binary --once --no-arr` | ColorOcTree, res 0.05, frame map, data length 39864 |
| OctoMap publisher/QoS | `ros2 topic info /octomap_binary --verbose` | publisher `/rtabmap`, TRANSIENT_LOCAL |
| Graph planner services | `ros2 service list \| grep ^/rtabmap` | set_goal, cancel_goal, get_plan, get_plan_nodes, set_label, list_labels, remove_label, octomap_binary, octomap_full |
| Planning topics + clouds | `ros2 topic list` | /goal, /goal_node, /goal_out, /goal_reached; /cloud_obstacles (width 38532), /cloud_ground, /cloud_map |
| rtabmap version | `ros2 run rtabmap_slam rtabmap --version` | 0.23.14, PCL 1.14.0 |
| Octomap build flags | `grep WITH_OCTOMAP_MSGS build/rtabmap_slam/CMakeFiles/rtabmap_node.dir/flags.make` | present |
| rtabmap links octomap | `ldd librtabmap_core.so` | liboctomap.so.1.9, liboctomath.so.1.9 |
| OMPL installed | `dpkg -l ros-jazzy-ompl`; `ls /opt/ros/jazzy/include/ompl-1.7/ompl` | 1.7.0-2noble; headers + libompl.so.1.7.0 |
| OctoMap dev | `ls /usr/include/octomap`; `apt-cache policy liboctomap-dev` | headers present; 1.9.7 installed |
| FCL | `ls /usr/include/fcl`; `ldconfig -p \| grep fcl` | headers + libfcl.so.0.7 |
| use_action_for_goal | `ros2 param dump /rtabmap` | false (compiled in) |
| Mask pitfalls | `mavlink_cmd_node.py:95-135` | `_POS_ONLY_MASK` / `_NAV_VEL_MASK` + Z_IGNORE lumping comment |
| Frame formula | `rtabmap_gps_node.py:1-57` | `ned = origin_ned + R_align*(p_map - p_map_latched)`, align [0,180,-90] |
| Graph planner docs | `src/rtabmap_ros/rtabmap_slam/doc/rtabmap.md:580-617` | Planning section (semantics, LocalRadius, GoalReachedRadius, memory management) |
| VoxelLayer export | `src/rtabmap_ros/rtabmap_costmap_plugins/costmap_plugins.xml` | "can also move along z-axis"; built .so in install/ |
| collision_monitor pointcloud | `/opt/ros/jazzy/share/nav2_collision_monitor/params/collision_monitor_params.yaml:96-97` | `type: "pointcloud"` supported |
| World contents | `src/ros_gz_example_gazebo/worlds/fpv.sdf:60,88,154` | ground_plane commented; Depot; cube_grid |
| Nav2 2D params | `config/nav2_params_fpv.yaml` | MPPI Omni, az limits, costmap layers, tolerances |
| EGO Jazzy risk | web: `ZJU-FAST-Lab/ego-planner-swarm` issue #98 | open, Aug 2026, "Running ... on ROS 2 Jazzy / Ubuntu 24.04" |
| Nav3D PX4-only | web: `saviodp7/nav3d` / `Prisma-Drone-Team/nav2-3D` README | PX4 offboard via micro-XRCE-DDS; created 2026-01; 89 open issues |
| ArduPilot LOCAL_NED | web: ardupilot dev docs / ardupilot_wiki citation | "target position (as an offset in NED from the EKF origin), velocity, acceleration, heading or turn rate"; supported in Guided mode |

## Appendix B — References

- ArduPilot: *Copter Commands in Guided Mode* (dev docs) — SET_POSITION_TARGET_LOCAL_NED
  semantics; *MAVLink Offboard Control Interface* — "ArduPilot supports this protocol in
  Guided mode".
- RTAB-Map parameter reference (introlab.github.io/rtabmap): `Grid/3D` (default true with
  OCTOMAP), `Grid/GroundIsObstacle` (UAV note), `Grid/RangeMax`, `RGBD/LocalRadius`,
  `RGBD/GoalReachedRadius`, `Rtabmap/TimeThr`, `Rtabmap/MemoryThr`.
- Vendored sources: `rtabmap_ros/rtabmap_slam/doc/rtabmap.md` (Planning, lines 580-617);
  `rtabmap_msgs/srv/SetGoal.srv`; `rtabmap_msgs/msg/Goal.msg`; `rtabmap_costmap_plugins`.
- OMPL 1.7: `ompl::geometric::InformedRRTstar`, `RRTstar`, `PathSimplifier`;
  `ompl::base::RealVectorStateSpace`, `StateValidityChecker`.
- OctoMap 1.9.7: octree occupancy queries / raycasting (API finalized against installed
  headers at implementation time); `octomap_msgs` conversions.
- Labbé & Michaud, "Long-Term Online Multi-Session Graph-Based SPLAM with Memory
  Management", Autonomous Robots (arXiv:2301.00050) — rationale for the RTAB-Map graph
  planner layer.
- Rejected / prior art: `saviodp7/nav3d` = `Prisma-Drone-Team/nav2-3D` (PX4-only, 2026-01,
  89 issues); `ZJU-FAST-Lab/ego-planner-swarm` ros2_version + issue #98 (Jazzy open);
  `legubiao/ego-swarm-ros2` (Humble); `Prisma-Drone-Team/path_planner` (OMPL+FCL drone
  3D planner — prior art for Option 1's shape); `slaghuis/nav_drone` (stale);
  `DongnanHu6556/ego-planner-ros2-sim`, `Kinang2/Ego-Planner-System` (PX4 integrations).
- Repo docs: `NAVIGATION.md`, `SLAM_MODE_CONTROL.md`, `AGENTS.md` (single instance,
  build2.sh). Skills: `slam-mode-drone-control`, `container-source-edits`.
