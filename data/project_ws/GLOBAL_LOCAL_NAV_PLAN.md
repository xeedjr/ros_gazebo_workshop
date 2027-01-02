# Global–Local 3D Navigation Plan — Visibility-Bounded Local Planner over the Stereo Camera Region

Status: IN PROGRESS (Phase 1 verified clean 2027-01-02 incl. on-stack visibility post-check; Phase 2 next)
Date: 2027-01-02
Scope: the iris_fpv ArduPilot SITL stack in this workspace (ROS 2 Jazzy + Gazebo, container `ros2_gazebo`), `nav2_3d:=true` navigation mode only.
Companion docs: `NAVIGATION.md`, `TRUE_3D_NAVIGATION_PLAN.md`, `SLAM_MODE_CONTROL.md`, `AGENTS.md` (this directory)

---

## 1. Goal

Split the current single-shot 3-D planner into a **global/local hierarchy** with the
following required behaviour (user requirement, 2027-01-02):

1. **Global planner** — creates a global path from the drone's current position to the
   goal over the whole (live) map.
2. **Local planner** — creates a short local path **only inside the region covered by
   the stereo camera**: at planning time the obstacles inside that region are the ones
   we actually know about. The local path never extends beyond what the stereo camera
   can see.
3. **Local planner is updated with every piece of camera information** (every OctoMap
   update coming from the stereo pipeline) — it continuously re-plans the short path.
4. **If the local planner cannot follow the global path, it triggers a global-planner
   recalculation** (a fresh full plan from the current position).
5. **Only the local plan is used for the drone's next point** — the executor flies the
   local planner's output; the global path is a reference for the local planner and for
   visualization, never a direct setpoint source.

Why: today `path_planner_3d` plans the whole route to the goal in one OMPL solve over
the entire OctoMap with `unknown_policy: free`, and `nav_goal_node` re-requests that
FULL plan on every OctoMap update (`replan_on_map_update`, throttle 1 s). Consequences
seen in the progress log: expensive solves per map update, stale-path flights into
just-mapped obstacles (2026-12-31 crash), ghost-cell "stranded" failures (2026-12-31),
and no reactive layer between map updates. A visibility-bounded local planner makes the
drone only ever commit to space it has actually sensed, re-plans cheaply at camera
rate, and escalates to the global planner only when the global route becomes invalid.

### In scope

- New `local_planner_3d` node in `fpv_3d_nav` (visibility-masked local planning).
- `path_planner_3d`: publish the global path as a first-class topic (already mirrored on
  `/traj3d/path`); act as the global replan engine on demand.
- `nav_goal_node`: orchestration change — stop full replanning on every map update;
  handle local-planner failure escalation; keep all watchdogs/arrival logic.
- `traj3d_executor` (mavlink_cmd_node mixin): fly the LOCAL trajectory only; adopt new
  local paths at leg boundaries; optional per-leg pre-send collision check.
- RViz visualization: global path vs local path vs camera-visibility region.
- Config + launch wiring, docs (`NAVIGATION.md` update after verification).

### Out of scope

- The diff-drive robot's Nav2 stack (untouched, per `NAVIGATION.md` note).
- Dynamic obstacles, terrain following, multi-robot, real hardware.
- Changes to the SLAM/GPS-injection foundation (`SLAM_MODE_CONTROL.md`).

### Design constraints (carry-over rules)

- Single-instance rule (`AGENTS.md`): all runtime testing through one stack started via
  `./start_sim.sh`; never parallel instances.
- Do-not-regress rules from `SLAM_MODE_CONTROL.md` / `NAVIGATION.md` §9: LOCAL_NED
  position-only type_mask (X/Y/Z bits stay CLEAR), `traj3d_origin_ned` + `align_rpy_deg`
  latch shared with `rtabmap_gps_node`, RELATIVE_ALT discipline.
- All runtime edits to `data/` happen inside the container; rebuild via `build2.sh`
  (container entrypoint). Planning docs are maintained from the host workspace.

---

## 2. Verified current state (research evidence, 2027-01-02)

### 2.1 Current navigation chain

```
/nav/goal -> nav_goal_node (arm -> takeoff -> GUIDED -> PlanPath action)
          -> path_planner_3d: OMPL InformedRRT* over the FULL live OctoMap
             (workspace = octree bounds + workspace_margin 2 m; unknown_policy "free";
             sphere robot_radius 0.45; solid-cluster noise filter min_component_voxels 64;
             post-plan re-check + raw fallback)
          -> latched Trajectory3D on /traj3d/trajectory (+ nav_msgs/Path mirror /traj3d/path)
          -> traj3d_executor (mavlink_cmd_node): SET_POSITION_TARGET_LOCAL_NED streaming
          -> nav_goal_node arrival check via TF map->base_link (xy 0.4 m / z 0.3 m)
```

In-flight replanning today: `nav_goal_node.replan_on_map_update` re-requests the FULL
plan from the current position on every `/octomap_binary` update (throttle
`replan_min_interval` 1.0 s, `plan_timeout` 4 s per solve); `stop_on_replan_failure`
(default true) holds position when a replan fails. The executor keeps flying the
previous trajectory until a new one arrives.

### 2.2 Uncommitted waypoint-mode executor (working tree, 2027-01-02 00:16–01:39)

`traj3d_executor.py` (+297 lines, uncommitted) adds `traj3d_mode: waypoint` — the
execution primitive this plan builds on:

- the dense trajectory is decimated into corner waypoints (`traj3d_corner_deg` 25°) +
  the goal;
- per leg: turn in place to face the leg -> post-turn observation pause
  (`traj3d_turn_pause`) -> send ONE position target -> poll arrival from TF
  (`traj3d_wp_accept` 0.3 m) -> next leg;
- `traj3d_leg_timeout` 60 s abort; `/traj3d/duration` estimate for `nav_goal_node`;
- per-cycle setpoint delta clamp disabled in this mode (ArduPilot limits approach speed);
- SITL `WP_SPD=0.67` set in `ardupilot.launch.py` (must stay in sync with
  `traj3d_wp_speed`, duration-estimate only).

**Status: code complete (syntax-checked), NOT yet flight-verified, NOT committed.**
Phase 0 of this plan verifies and commits it first.

### 2.3 Stereo camera geometry (verified in `ros_gz_example_description/models/iris_fpv/model.urdf.xacro`)

- t265-style stereo pair, mounted on `t265_link` at `base_link` +0.25 m x, facing
  forward along body +x (`rpy="1.57 0 -1.57"`); left/right joints at ±0.03014 m ->
  **baseline B = 0.0603 m**.
- Sensors: 640x480 L8 @ 30 Hz, `horizontal_fov` 1.75 rad (~100°), clip near 0.1 m /
  far 100 m, intrinsics fx=fy=253.09, cx=358.5, cy=194.1.
- Vertical FOV = 2·atan(240/253.09) ≈ **87°**; horizontal ≈ **103°** (sensor tag 100°).
- Stereo depth: `z = fx·B / disparity ≈ 15.3 m / disparity[px]`.
  - disparity 4 px -> 3.8 m; 2 px -> 7.6 m; 1 px -> 15.3 m (noise-dominated).
  - Practical reliable range with SGM-grade disparity on this texture level:
    **~0.5–6 m**. Default local planning range should sit inside it (param,
    default 4.0 m — see §4.7).
- The camera faces the direction of flight: waypoint mode is yaw-first (nose points at
  the leg before translating), so "visible region = ahead of the drone" holds by
  construction. Forward spot lights (commit 64cbf87) illuminate the stereo feed.
- World note (`ardupilot.sdf` line ~5629): static ORB-textured obstacles are placed
  inside the ±50° spawn FOV so they get mapped before planning.

### 2.4 OctoMap pipeline (verified)

- RTAB-Map 0.23.14 (`src/rtabmap_ros`, WITH_OCTOMAP_MSGS) publishes
  `/octomap_binary` (`octomap_msgs/Octomap`, ColorOcTree, res 0.05 m, frame `map`,
  RELIABLE + TRANSIENT_LOCAL) on SLAM updates (keyframe-driven, roughly 1–10 Hz while
  moving). `Grid/CellSize` 0.05; `GridGlobal/ProbHit` 0.55 etc. tuned 2027-01-01.
- **Wire-format caveat (2027-01-01, `path_planner_3d.yaml`):** every occupied leaf
  arrives at ~0.971 over this topic — a probability threshold cannot separate noise
  from obstacles. The working noise criterion is the **solid-cluster filter**:
  26-connected components with >= `min_component_voxels` (64) voxels
  (`fpv_3d_nav/src/collision_check.hpp`: `buildSolidVoxels`, `sphereFree`). Measured
  gap: noise clusters <= 15 voxels, real obstacles >= 180.
- `octomap_filter_node` republishes the denoised map on `/octomap_filtered_binary`
  (RViz display only; the planner filters internally).
- Known limitation (NAVIGATION.md §13): long low hovers accumulate **ghost cells**
  (stereo-depth-noise clusters with no physical counterpart); the solid filter is the
  current mitigation; root cause is mapping-side and still open.

### 2.5 Reusable pieces

- `fpv_3d_nav/src/collision_check.hpp` — `buildSolidVoxels(tree, min_component)` and
  `sphereFree(tree, x, y, z, r, policy, solid_set)`; header-only, already shared by
  `path_planner_3d`, `octomap_filter_node`, `traj3d_audit`. The local planner reuses it
  unchanged (same noise criterion, same sphere model).
- `fpv_3d_nav/msg/Trajectory3D.msg` — reused verbatim for the local trajectory.
- `fpv_3d_nav/action/PlanPath.action` — the global planner's interface (unchanged).
- `/traj3d/path` (nav_msgs/Path mirror of the global trajectory) — already published;
  the local planner consumes it as the global-path input.
- TF: `map -> odom -> base_link` from RTAB-Map + stereo odometry; camera optical frames
  (`camera_left_optical_link` etc.) are in the TF tree from the Gazebo bridge.

### 2.6 Prior art (consulted, not adopted)

- Nav2 global/local (costmap-based, 2-D, controller-server local planners) — wrong
  dimensionality and it assumes a static costmap, not a live SLAM OctoMap.
- ego-planner / fast-planner family (ZJU-FAST-Lab): local generation directly from
  depth images with a bounded front-end — conceptually close ("plan only where you
  sense"), but its solver stack (BSpline optimization, L-BFGS) is a heavy dependency
  and Jazzy support is an open issue there (see TRUE_3D_NAVIGATION_PLAN.md Appendix B).
  Our local planner stays inside the existing OMPL + OctoMap stack.

---

## 3. Target architecture

```
                       /nav/goal (PoseStamped, map frame)
                              |
                       nav_goal_node  (arm -> takeoff -> GUIDED -> orchestration)
                              |  PlanPath action (on new goal + on escalation)
                              v
                    path_planner_3d  = GLOBAL PLANNER
                      OMPL InformedRRT* over the full OctoMap (unchanged solver)
                      outputs: /traj3d/global_path (nav_msgs/Path)   [new alias topic]
                               + PlanPath action result (kept)
                              |
                              v  (global path, live OctoMap, TF)
                    local_planner_3d = LOCAL PLANNER (new node, fpv_3d_nav)
                      visibility region = camera frustum ∩ sphere(local_range)
                      local goal = deepest reachable point on the global path
                                   inside the visibility region
                      OMPL local solve (short budget) over the visibility-masked map
                      re-plans on EVERY /octomap_binary update (throttled)
                      outputs: /traj3d/local_trajectory (Trajectory3D)
                               /traj3d/local_status (String: ok / blocked / failed)
                              |
                              v
                    traj3d_executor (mavlink_cmd_node)
                      flies ONLY the local trajectory, waypoint-style:
                      turn -> one target per leg -> arrive -> next
                      adopts a newer local path at leg boundaries
                              |
                              v
                    ArduPilot GUIDED position control -> SITL

Escalation (local -> global):
  local planner reports failure (no collision-free local path that makes progress,
  or global path intersects a mapped solid obstacle inside the visibility region,
  N consecutive failures)  ->  nav_goal_node re-requests PlanPath from the current
  position (existing action machinery)  ->  new global path  ->  local planner resumes.
```

Division of labour:

| Layer | Knows | Plans | Rate | Output |
|---|---|---|---|---|
| Global (`path_planner_3d`) | whole OctoMap (unknown = free, as today) | start -> goal, full route | on goal + on escalation only | `/traj3d/global_path` |
| Local (`local_planner_3d`) | ONLY the stereo-visible region (frustum ∩ range); everything outside = unknown | current position -> local goal (short, inside visible region) | every OctoMap update (throttled ~2 Hz) | `/traj3d/local_trajectory` |
| Executor | latest local trajectory | one leg at a time (turn -> fly -> arrive) | leg-by-leg | LOCAL_NED setpoints |

Key properties:

- The drone never commits to a point it has not sensed: the local path lives entirely
  inside the camera visibility region (parametrizable policy for the border band, §4.1).
- Cheap re-planning at camera rate replaces today's "full 4 s OMPL solve per map
  update"; the expensive global solve runs only on a new goal or an escalation.
- "Local cannot follow global" is an explicit, testable trigger (§4.5), not an
  implicit stale-trajectory timeout.

---

## 4. Design

### 4.1 Visibility region

Defined per plan cycle in the **map frame** from live TF:

- Frustum: camera optical frame (`camera_left_optical_link`; both eyes share the
  geometry) -> hFOV 1.75 rad, vFOV ~1.5 rad (use the intrinsics from
  `camera_info` at runtime, not hard-coded), near clip 0.1 m.
- Range cap: sphere of radius `local_range` (default 4.0 m) centred on the drone —
  inside the reliable stereo depth band (§2.3: z ≈ 15.3/d px; 4 m ≈ 3.8 px disparity).
- A state (candidate path point) is **visible** if it is inside the frustum AND within
  `local_range`. Collision knowledge inside the region: mapped solid clusters
  (>= `min_component_voxels`, same filter as the global planner) block; mapped free is
  free; **unmapped inside the region** follows `local_unknown_policy`
  (default `free` — consistent with today's global policy; `blocked` is the
  conservative option for clutter testing).
- Outside the region: unknown by definition. The local planner does NOT plan through
  it; the border band (`local_border_m`, default 0.5 m inside `local_range`) may be
  used for the final approach point only, so the local goal sits at the edge of what
  is sensed and the next cycle extends it after the drone moves.
- The frustum is recomputed every cycle from TF (drone yaw changes with each turn);
  no static cache.

### 4.2 Global planner changes (`path_planner_3d`)

- Solver, collision model, pre-checks, post-plan re-check: **unchanged**.
- New: publish the planned path as `nav_msgs/Path` on `/traj3d/global_path` (the
  existing `/traj3d/path` mirror already carries the same data — either alias it or
  keep `/traj3d/path` as THE global-path topic and have the local planner subscribe
  to it; decision at implementation, preference: reuse `/traj3d/path`, add no topic).
- New (small): when a PlanPath goal arrives with `source: escalation` (new action goal
  field or a separate service), skip nothing — same solve — but log/flag it so the
  status chain can attribute the replan. (Optional; can be deferred.)
- The global Trajectory3D time profile is no longer flown; it remains in the action
  result for compatibility and auditing (`traj3d_audit`).

### 4.3 Local planner (`local_planner_3d`, new node in `fpv_3d_nav`)

Inputs (subscriptions):

- `/octomap_binary` (ColorOcTree, TRANSIENT_LOCAL) — the camera-information trigger.
  Every update schedules a re-plan (throttled by `local_replan_min_interval`,
  default 0.4 s; between solves the previous local trajectory stays valid — same
  "fly the previous plan until the new one arrives" pattern as today).
- Global path: `/traj3d/path` (nav_msgs/Path) — latched/reliable QoS.
- TF: `map -> base_link` (position + yaw) and `map -> camera_left_optical_link`.

Output:

- `/traj3d/local_trajectory` (`fpv_3d_nav/msg/Trajectory3D`, frame `map`,
  header.stamp = plan time) — short time-parameterized path (trapezoidal
  parameterization reused, `local_v_max` default 0.5 m/s, consistent with WP_SPD).
- `/traj3d/local_status` (`std_msgs/String`) — `ok` / `no_progress` / `failed: <reason>`
  / `global_path_blocked` — consumed by `nav_goal_node` for escalation.

Algorithm (v1 — keep it inside the existing stack):

1. Rebuild the solid-voxel set from the fresh OctoMap (`buildSolidVoxels`,
   `min_component_voxels` — same as global; cost is already paid once per map update
   in `path_planner_3d`; the local node pays it again — acceptable at 0.05 m res and
   ~2 Hz; optimize with a shared filtered topic later if needed).
2. Compute the visibility region (§4.1) in the map frame.
3. Local goal selection: walk the global path from the drone's projected position;
   pick the furthest global-path point that is (a) inside the visibility region and
   (b) reachable — i.e. a collision-free local path exists to it. Fallback: if even
   the nearest visible point on the global path is unreachable, local goal = the
   closest visible point toward it (progress check, §4.5).
4. Local OMPL solve: small RealVectorStateSpace box around the drone
   (clipped to the visibility region), InformedRRT* or RRTConnect,
   `local_plan_timeout` 0.5 s, sphere validity checker = `sphereFree` with the solid
   set; on success: PathSimplifier + trapezoidal parameterization + post-check
   (reuse the global planner's helpers — factor them into a shared header if the
   duplication grows).
5. Publish + status `ok`. On solve failure: status `failed`, keep the previous local
   trajectory ONLY if the executor is mid-leg and the previous path is still
   collision-free against the new map (check the leg segment, §4.4); otherwise hold
   semantics come from the executor (stale trajectory -> hold, existing watchdog).

Rate/latency budget: OctoMap update (~1–10 Hz) -> throttle 0.4 s -> solve <= 0.5 s ->
publish. The executor always has a local path <= ~1 s old; at WP_SPD 0.67 m/s the
drone covers <= 0.7 m between local plans — well inside the 4 m visibility horizon.

### 4.4 Executor changes (`traj3d_executor.py`)

- Input topic switches to the LOCAL trajectory: config change
  `traj3d_topic: /traj3d/local_trajectory` (the mixin already reads the topic from
  params — no code change for the switch itself).
- Waypoint mode (uncommitted work) is the execution primitive: one target per leg,
  arrival-polled, turn-first. The local trajectory is short (<= `local_range`), so a
  "trajectory" is typically 1–4 corner waypoints.
- **Adoption at leg boundaries:** when a newer local trajectory arrives while a leg is
  in progress, keep flying the current leg target; re-decimate from the current
  position when the leg completes (or immediately if the current leg target is no
  longer collision-free — see next bullet). Never reverse mid-leg.
- **Per-leg pre-send check (new, small, recommended):** before sending a leg target,
  check the leg segment (start -> target, sampled at <= 0.25 m) against the latest
  solid voxels (`sphereFree`, same params). If blocked: do NOT send; publish
  `local_status`-style hold and let the orchestrator re-plan. This is the reactive
  obstacle-stop that NAVIGATION.md §13 lists as the proper fix — with the local
  planner it becomes a cheap per-leg segment check instead of a per-cycle one.
  (Phase 2; the system is safe without it because the local planner re-plans at
  camera rate, but it closes the between-update window.)
- Existing watchdogs unchanged: `traj3d_timeout` (reject stale trajectories), reset
  jump, disarm/GUIDED guards, altitude clamps, geofence. In waypoint mode the stale
  rule becomes: local trajectory older than `traj3d_timeout` AND leg complete -> hold
  position and wait (do not fly an old path into unmapped space).

### 4.5 Orchestrator changes (`nav_goal_node`)

- New goal flow (unchanged): arm -> takeoff -> GUIDED -> **PlanPath (global)** ->
  wait for the first local trajectory -> executor flies.
- **Removed/retired:** `replan_on_map_update` full-plan-per-map-update loop (its role
  is now the local planner's). Keep the parameter for one release as a fallback
  (`replan_mode: local | global`, default `local`).
- **Escalation triggers** (any -> re-request PlanPath from the current position, i.e.
  the existing `_try_replan` machinery):
  1. `/traj3d/local_status` = `failed` / `global_path_blocked` for
     `escalation_failures` consecutive updates (default 3);
  2. local planner reports the global path intersects a mapped solid obstacle inside
     the visibility region (the global route is invalid where we can see);
  3. no local trajectory at all for `local_missing_timeout` s while a global path
     exists (local planner stuck/dead);
  4. executor reports leg-target blocked (per-leg pre-send check, §4.4).
- Escalation cooldown: at most one global replan per `escalation_cooldown` s
  (default 5 s) to avoid solve storms when the map oscillates; between escalations
  the drone holds (LOITER semantics via the executor's stale-hold).
- Global replan failure -> existing behaviour: `stop_on_replan_failure` -> hold +
  status message. Arrival check, `nav_timeout`, `settle_timeout`, auto-land: unchanged.
- Status chain: new `/nav/status` lines — `local planning`, `local blocked -> global
  replan (reason)`, kept consistent with the RViz status panel colouring.

### 4.6 Interfaces (summary)

| Interface | Type | Direction | Notes |
|---|---|---|---|
| `/traj3d/plan` | PlanPath action | nav_goal -> planner | unchanged (global) |
| `/traj3d/path` | nav_msgs/Path | planner -> local planner, RViz | global path (reuse existing mirror) |
| `/octomap_binary` | Octomap | RTAB-Map -> local planner (+ global) | unchanged; the camera-information trigger |
| `/traj3d/local_trajectory` | Trajectory3D | local planner -> executor | NEW; executor `traj3d_topic` points here |
| `/traj3d/local_status` | std_msgs/String | local planner -> nav_goal_node | NEW |
| `/traj3d/global_path` | — | — | NOT added if `/traj3d/path` is reused (decision at impl) |

No new message types; `Trajectory3D` is reused for the local trajectory.

### 4.7 New parameters (all in the existing self-commented YAML convention)

`local_planner_3d.yaml` (new config file + launch entry at t=60 s with the nav group):

| Parameter | Default | Meaning |
|---|---|---|
| `local_range` | 4.0 | visibility sphere radius [m] (inside reliable stereo band, §2.3) |
| `local_border_m` | 0.5 | border band inside `local_range` reserved for the local-goal approach point |
| `local_unknown_policy` | `free` | unmapped cells INSIDE the visibility region (`free`/`blocked`) |
| `local_plan_timeout` | 0.5 | OMPL local solve budget [s] |
| `local_replan_min_interval` | 0.4 | min s between local solves (OctoMap-update throttle) |
| `local_v_max` | 0.5 | local trajectory speed limit [m/s] |
| `local_corner_deg` | 25 | decimation angle for the emitted local waypoints (matches executor) |
| `escalation_failures` | 3 | consecutive local failures before global replan |
| `escalation_cooldown` | 5.0 | min s between global replans |
| `local_missing_timeout` | 3.0 | s without a local trajectory -> escalation |
| `robot_radius` / `min_component_voxels` / `min_occupancy` | 0.45 / 64 / 0.8 | MUST stay identical to `path_planner_3d.yaml` (single-source comment cross-reference) |

`mavlink_cmd_node.yaml`: `traj3d_topic: /traj3d/local_trajectory`;
`traj3d_leg_blocked_check: true` (per-leg pre-send check, §4.4).
`nav_goal_node.yaml`: `replan_mode: local` (fallback `global` = today's behaviour).

---

## 5. Failure handling (decision table)

| Condition | Detection | Action |
|---|---|---|
| New obstacle mapped inside visibility region, local path invalid | local re-plan on OctoMap update | re-plan; if a new collision-free path exists -> fly it; else hold |
| Local solve fails (no route inside visible region) | `local_status: failed` x N | hold; escalate -> global replan from current position |
| Global path crosses a mapped solid obstacle in view | local planner segment check vs global path | escalate immediately (global route invalid where sensed) |
| Global replan fails | PlanPath ABORTED | hold (LOITER), status message (existing `stop_on_replan_failure` path) |
| Leg target blocked at send time | per-leg pre-send check | do not send; hold; escalate |
| Local trajectory stale (planner dead/stuck) | `local_missing_timeout` / `traj3d_timeout` | executor holds; escalate on timeout |
| TF/perception collapse (known failure mode) | TF lookup failures everywhere | all layers hold; stack restart (documented, NAVIGATION.md §10) |
| Ghost cells near drone block local plans | repeated local failures with no physical obstacle | solid filter already mitigates; if persistent: escalate -> global replan also fails -> hold + status (manual takeover path unchanged) |
| Manual `/mav/move` | existing executor cancel | hand-flying wins; local planner keeps planning but executor stays cancelled (existing inhibit pattern) |

---

## 6. Phases

### Phase 0 — Land the waypoint-mode executor (prerequisite)

1. Build the current working tree in the container; fix any compile/runtime issues.
2. Flight-verify on the existing single-planner setup (stream mode regression +
   waypoint mode): goal (0, 2.0, AGL 2.0) -> turn/fly/arrive legs -> `ARRIVED at goal`.
3. Commit the waypoint-mode work (it is uncommitted since 2027-01-02 01:39).
   Exit criterion: one clean end-to-end waypoint-mode flight logged in
   `TRUE_3D_NAVIGATION_PLAN.md` §11 style.

### Phase 1 — `local_planner_3d` node (core)

1. Skeleton node in `fpv_3d_nav`: OctoMap + global-path + TF subscriptions,
   visibility-region computation (§4.1), solid-voxel rebuild, local-goal selection,
   OMPL local solve, Trajectory3D publish, `/traj3d/local_status`.
2. Offline/dry validation first: dump a live OctoMap (`tmp/fpv_sim/octo_dump.py`
   pattern), run the planner against it in a test harness (the
   `test_solid_filter.cpp` pattern) — verify visibility masking and local-goal
   selection before any flight.
3. Launch wiring (t=60 s, nav group) + `local_planner_3d.yaml`.
   Exit criterion: on a running stack with a global path present, the node publishes
   a local trajectory inside the frustum at ~2 Hz; RViz shows global vs local.

### Phase 2 — Executor + orchestrator integration

1. Executor: `traj3d_topic` -> local trajectory; adoption-at-leg-boundaries;
   stale-hold semantics in waypoint mode; per-leg pre-send collision check.
2. `nav_goal_node`: `replan_mode: local`; escalation triggers + cooldown;
   retire the per-map-update full-replan loop (keep as fallback param).
3. RViz: local-path display + visibility-region marker (frustum wireframe or
   range sphere), global path keeps its display.
   Exit criterion: goal flight completes with the executor fed ONLY by the local
   planner; `/nav/status` shows the local->global escalation at least once in a
   forced test (map an obstacle onto the global path mid-flight).

### Phase 3 — Hardening & verification scenarios

Flight-test matrix (each logged with `/nav/status` trace):

1. Open-space short hop (regression: (0, 2.0, AGL 2.0)).
2. Column corridor: local detours around newly mapped columns while the global path
   stays valid.
3. Mid-flight obstacle mapped onto the global path inside view -> local detour if a
   route exists, else escalation -> global replan -> fly new route.
4. Obstacle beyond the visibility horizon: flown toward until visible, then handled
   as (3).
5. Local-planner kill test (`ros2 daemon`/node stop) -> stale-hold + escalation on
   `local_missing_timeout`.
6. Ghost-cell resilience: low hover in clutter, then a goal — confirm the solid
   filter + local layer do not strand the drone worse than today.
7. `traj3d_audit` on the latched global trajectory + a local-trajectory audit pass
   (extend the tool to accept any Trajectory3D topic — small change).

### Phase 4 — Docs & cleanup

- `NAVIGATION.md`: architecture section rewrite (global/local), new parameter tables,
  new status lines, troubleshooting rows; §13 limitations update (the "no independent
  obstacle-stop layer" item is resolved by the local planner + per-leg check).
- `TRUE_3D_NAVIGATION_PLAN.md` §11 progress-log entries for each verified phase.
- Remove/retire dead code paths only after the `global` fallback mode is proven
  unneeded (one release of deprecation, per repo convention).

---

## 7. Risks & open questions

| # | Risk / question | Mitigation / decision needed |
|---|---|---|
| R1 | OctoMap update rate lags the drone at 0.67 m/s -> local path stale by the time it is flown | per-leg pre-send check (§4.4) + short legs (corner decimation) + `local_range` >> leg length; measure update rate in Phase 1 |
| R2 | `local_unknown_policy: free` lets the local path cross unmapped-visible-region cells (thin unmapped obstacle) | same exposure as today's global planner, but bounded to <= `local_range`; test `blocked` in scenario 3/4; do NOT change the global policy in this plan (separate decision) |
| R3 | Ghost cells inside the visibility region block all local plans | solid filter (64-voxel criterion) is the mitigation; escalation path gives a clean hold + manual takeover; root cause stays a mapping-side follow-up |
| R4 | Double solid-voxel rebuild (global + local node) per map update | acceptable at 0.05 m / ~2 Hz; if profiling shows cost, publish a shared filtered solid-set topic (future optimization, not v1) |
| R5 | Local-goal oscillation at the visibility border (goal jumps between cycles) | hysteresis: keep the previous local goal if the new one is within `local_border_m` of it and still reachable (implement in Phase 1, test in Phase 3) |
| R6 | Waypoint mode itself unverified (Phase 0) | Phase 0 is a hard gate — do not build the hierarchy on an unverified executor |
| Q1 | Default `local_range`: 4.0 m proposed (≈3.8 px disparity). Confirm against measured stereo depth quality in sim (RTAB-Map `/cloud_map` density vs range) during Phase 1 |
| Q2 | Should the local planner also avoid the *ground clutter band* (< 0.8 m AGL) more strictly than the global planner? (ground = huge solid component, already blocks; probably no extra rule needed) |
| Q3 | `/traj3d/path` reuse vs a dedicated `/traj3d/global_path` topic — decide at Phase 1 implementation (reuse preferred) |
| Q4 | Keep the global Trajectory3D latched on `/traj3d/trajectory` at all (executor no longer reads it)? Keep for `traj3d_audit` compatibility; remove the latch only after Phase 4 |

---

## 8. Do-not-regress checklist (apply to every phase)

- LOCAL_NED position-only type_mask: X/Y/Z bits CLEAR (ArduPilot `pos_ignore` lumping).
- `traj3d_origin_ned` + `align_rpy_deg` latch shared with `rtabmap_gps_node` — frame
  math untouched by this plan.
- Single stack instance; `build2.sh` is the only entrypoint; edits to `data/` inside
  the container.
- `min_component_voxels` / `min_occupancy` / `robot_radius` identical across
  `path_planner_3d`, `local_planner_3d`, `octomap_filter_node`, `traj3d_audit`.
- Manual `/mav/move` always cancels/wins over automated flight.
- The diff-drive Nav2 stack and `fpv_nav2_bridge/` stay untouched.

---

## 9. Progress log

- **2027-01-02** — Plan written after research pass: current chain verified
  (NAVIGATION.md §2/§9 + code read), camera geometry measured from
  `model.urdf.xacro` (B = 0.0603 m, fx 253.09, hFOV 1.75 rad -> z ≈ 15.3/disparity),
  OctoMap wire-format + solid-filter status confirmed (`path_planner_3d.yaml`
  2027-01-01 notes), uncommitted waypoint-mode executor identified as the Phase 0
  prerequisite. No code changes yet.
- **2027-01-02** — **Phase 0 waypoint-executor gate VERIFIED (waypoint mode).**
  Flight-verified the uncommitted `traj3d_mode: waypoint` executor on the existing
  single-planner stack: regression goal map (0, 2.0, AGL 2.0) -> arm -> takeoff 2.0 m
  -> InformedRRT* (87 samples) -> executor accepted (`mode=waypoint`) -> 90 deg turn +
  1.0 s observation pause -> ONE leg target -> "ARRIVED at goal" -> LOITER ->
  "waypoint execution complete (1 legs)". Leg speed ~0.63 m/s ≈ WP_SPD 0.67 confirms a
  genuine physical arrival. Post-flight (~140 s, while holding in LOITER) the known
  SLAM/GPS-injection divergence crashed the copter (RTAB-Map odometry drift -> rejected
  loop closures -> EKF/LOITER chased the drifting injected GPS -> stereo registration
  collapse -> crash at Gazebo GT (-22.6, 93.7)); the executor was inert in LOITER and NOT
  involved. Out of scope per §1; recovered by stack restart. Stream-mode regression +
  multi-leg waypoint scenario deferred to the Phase 3 matrix (stream path unchanged in
  the diff). Waypoint executor committed; Phase 1 (`local_planner_3d`) is next. Full
  detail in `TRUE_3D_NAVIGATION_PLAN.md` §11.
- **2027-01-02** — **Phase 1 `local_planner_3d` implemented; core mechanism verified
  live.** New node `fpv_3d_nav/src/local_planner_3d.cpp` (+ CMake `local_planner_3d`
  exe, `sensor_msgs` dep; `config/local_planner_3d.yaml`; launched in the nav group at
  t=60 s behind `nav2_3d:=true`). Design per §4.1/§4.3: visibility region = camera
  frustum (runtime `camera_info` intrinsics, `camera_left_optical_link` TF) ∩ sphere
  (`local_range` 4.0 m); local goal = furthest point ON THE GLOBAL PATH (`/traj3d/path`)
  inside the region and within `local_range - local_border_m` (3.5 m), with R5
  hysteresis; RRTConnect local solve (0.5 s budget) over a box about the drone whose
  validity checker = the SAME sphere model as the global planner (`collision_check.hpp`,
  identical `robot_radius`/`min_component_voxels`/`min_occupancy`) ANDed with the
  visibility test; re-plans on every `/octomap_binary` update + a periodic timer.
  Publishes `/traj3d/local_trajectory` (Trajectory3D), `/traj3d/local_path` (nav_msgs/Path
  RViz mirror), `/traj3d/local_status` (ok / no_global_path / no_progress / failed:<r> /
  global_path_blocked). **Live verification (single stack, `./start_sim.sh`):**
  goal-capping + extension confirmed on an 8 m goal — the local goal pinned to the 3.5 m
  sensing horizon and extended as the drone advanced (seq 239-243: y 5.47→6.27→7.02→
  7.65→8.31, local path ~3.48-3.50 m), then shrank to the goal on approach; solve time
  0-5 ms (budget 500 ms); status `no_global_path` before a goal, `ok` after. **Rate fix:**
  first run throttled to 1.25 Hz because `last_solve_ns_` was stamped at solve completion
  (next timer tick landed a hair under `local_replan_min_interval`); now stamped at trigger
  with a 10% tolerance -> steady **2.5 Hz** (0.4 s cadence). **Visibility finding (honest
  caveat):** an offline point-by-point check (`tmp/fpv_sim/phase1_visibility_check.py`,
  `phase1_probe.py`) found some emitted samples outside the frustum — (a) a thin near-field
  shell at d≈0.45-0.7 m (the apex-exemption sphere lets RRTConnect's first segment clip the
  FOV edge) and (b) brief **yaw-alignment transients** (the frustum moves while the drone
  rotates to face a new leg; two TF reads mid-turn disagree). Steady-state frustum math is
  confirmed correct (drone aligned: `base_link` yaw 89.4°, camera optical forward = +y,
  they agree). Added a visibility post-check (counts outside-frustum samples, WARN on far
  leaks >1.5 m) for observability. In Phase 1 the executor still flies the GLOBAL
  trajectory, so local paths are not flown; Phase 2's yaw-first executor aligns before each
  leg and will not commit transient paths. **Pending:** the post-check is compiled but its
  on-stack run is deferred — the final clean verification flight needs a stack restart,
  which was blocked pending approval; the running stack had also begun degrading (stereo
  odometry quality ~200, std dev ~0.19 m — the known SLAM/GPS-injection divergence of
  §1 out-of-scope). Next: restart, one clean verification flight, then Phase 2.
- **2027-01-02** — **Phase 1 verification gate CLOSED (clean flight + on-stack
  post-check).** Fresh stack (`./start_sim.sh` with `rtabmap_gps:=true nav2_3d:=true`,
  stereo odometry healthy at start: quality 901, std dev 0.0003 m). Clean verification
  flight, goal map (0, 8.0, AGL 2.0) from spawn: arm -> takeoff 2.0 m -> InformedRRT*
  global plan (4.02 s, 326 samples, 8.00 m, 0 collisions) -> executor accepted
  (mode=waypoint) -> 90 deg turn + 1.0 s observation pause -> leg 1/1 -> **ARRIVED at
  goal** -> LOITER. Goal-capping + extension re-confirmed: local goal pinned at the
  3.5 m horizon and extended (y 3.49 -> 4.71 -> 5.24 -> 6.21 -> 6.74 -> 7.84) as the
  drone advanced, then shrank (2.72 -> 1.68 -> 0.80 -> 0.11 m) on approach; solves
  0-4 ms. **The deferred visibility post-check ran on-stack for all 152 local plans:
  `0 outside frustum, max_d=0.00` on every one** — cleaner than the earlier run (no
  near-field shell / yaw-transient leaks observed this flight; the post-check WARN
  path stays armed for future runs). The old `replan_on_map_update` loop was still
  active during the flight (4 full replans) as expected in Phase 1; the executor
  still flew the GLOBAL trajectory (local paths observe-only). Drone landed via
  `/mav/land` after arrival to avoid the known §1 LOITER-divergence crash window.
  Phase 1 is complete; **Phase 2 (executor + orchestrator integration, §4.4/§4.5)
  is next.** Session state snapshot: `tmp/fpv_sim/RESUME_STATE.md` (untracked).