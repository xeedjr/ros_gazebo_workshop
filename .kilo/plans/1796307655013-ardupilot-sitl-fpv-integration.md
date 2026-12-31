# ArduPilot SITL as the FPV flight controller (Gazebo Harmonic + ROS 2 Jazzy)

## Goal
Replace the custom ROS-side stabilization (`fpv_controll` + `auto_control` + RC topic chain +
ROS `robot_localization` EKF / `fpv_body_velocity` stack) with **ArduPilot SITL (ArduCopter)**
running as the flight controller inside the existing Gazebo Harmonic + ROS 2 Jazzy sim.

- ArduPilot drives the Gazebo propellers and reads the Gazebo IMU (stabilization in firmware, not ROS).
- **RTAB-Map's global map position is injected into SITL as the GPS fix**, mirroring the real-HW
  topology (ArduPilot FC flies; ROS computes the map position and provides it to ArduPilot as a
  "fixed GPS").
- A thin ROS **MAVLink** node provides high-level commands (arm / mode / takeoff / land /
  set-position) and joystick RC override.

## Confirmed decisions (from interview)
| # | Decision | Choice |
|---|----------|--------|
| 1 | Airframe | Adopt `iris_with_ardupilot` (the `iris_with_standoffs` quad + LiftDrag + ApplyJointForce + ArduPilotPlugin). Do **not** reuse the old FPV box. |
| 2 | Model packaging | **Single xacro/URDF source of truth** (same pattern as `models/fpv/model.urdf.xacro`) so `robot_state_publisher` keeps publishing the `map→odom→base_link` TF tree RTAB-Map depends on. |
| 3 | IMU | One iris IMU sensor **with a gz `<topic>`** feeds both the ArduPilotPlugin (subscribes to the IMU topic) and the ROS bridge (`→ /bno080/imu` → Madgwick → RTAB-Map). |
| 4 | Scope | Full, 3 ordered phases: ① flying core → ② RTAB-Map→GPS injection → ③ MAVLink commands. Each independently verifiable. |
| 5 | Control channel | **MAVLink** (GCS UDP 14540 / TCP 5760). Phase 1 = MAVProxy bring-up. Phase 3 = ROS pymavlink nodes (commands + joystick `RC_CHANNELS_OVERRIDE`). The stock plugin emits **no** `rc` channels, so the old RC topic chain is retired. |
| 6 | Phase-2 GPS mechanism | **G1**: small optional patch to `ArduPilotPlugin` — when enabled, it reports an *external* NED position (gz topic published by a new `rtabmap_gps_node`) as the vehicle `position`, so SITL's simulated GPS == RTAB-Map. Attitude still from the IMU. |

## Key technical facts (verified)
- `iris_with_standoffs` main link is **`base_link`** (1.5 kg), 4 `rotor_N_joint` (revolute, z-axis),
  IMU at `imu_link::imu_sensor`. Rotor link inertials/poses are the physics-relevant geometry.
- `iris_with_ardupilot` = `<include model://iris_with_standoffs>` + 8 `LiftDrag` + 4
  `ApplyJointForce` + `ArduPilotPlugin`. Plugin config: `fdm_addr 127.0.0.1`, `fdm_port_in 9002`,
  `lock_step 1`, `no_time_sync 1`, `modelXYZToAirplaneXForwardZDown 0 0 0 180 0 0`,
  `gazeboXYZToNED 0 0 0 180 0 90`, `imuName iris_with_standoffs::imu_link::imu_sensor`, 4
  `VELOCITY` control channels on `rotor_N_joint` (multiplier ±838, servo 1100–1900, p_gain 0.2).
- `ArduPilotPlugin` reads the IMU by **subscribing to its gz topic** (`scopedName(imuSensor)+"/imu"`,
  logged at runtime). It emits JSON: `timestamp/imu/position(NED)/quaternion/velocity/rng*/
  windvane/no_time_sync/no_lockstep`. **No `rc`, no WGS84 lat/lon/alt** — SITL's GPS is derived from
  the NED `position` (home + offset). Hence the G1 patch for Phase 2.
- Current SLAM chain to preserve (topics unchanged): `camera_left/right` →
  `/stereo/stereo_camera/{left,right}/image_raw_raw` (+`camera_info_raw`); `imu` → `/bno080/imu`
  → Madgwick → `/imu/data` → RTAB-Map (`frame_id: base_link`, `odom_frame_id: odom`).
- Entry point is `build2.sh` (single instance only; ends with
  `ros2 launch ros_gz_example_bringup fpv.launch.py`). Sim starts via `./start_sim.sh`.
  Networking is `network_mode: host` → localhost sockets (9002, 14540) work directly.

## Architecture / data flow
```
Gazebo Harmonic (world: warehouse + ground)
  └─ iris_fpv model (base_link + 4 rotor joints + t265 stereo cam + IMU[topic] + ArduPilotPlugin)
        ├─ IMU ──gz topic──┬─> ArduPilotPlugin  ──JSON state (IMU + position)──> SITL
        │                  └─> ros_gz_bridge ──/bno080/imu──> Madgwick ──/imu/data──> RTAB-Map
        ├─ camera L/R ──gz──> bridge ──/stereo/...──> rectify ──> RTAB-Map stereo VO + SLAM
        └─ ArduPilotPlugin <──JointVelocityCmd── SITL servo PWM (UDP 9002)
RTAB-Map (map→odom→base_link TF)
  └─ rtabmap_gps_node: map→base_link pose → NED (rel. home) ──ROS topic──> bridge ──gz topic──> [patched] ArduPilotPlugin.position
MAVLink (GCS UDP 14540 / TCP 5760)
  ├─ Phase 1: MAVProxy (host) — arm / mode / takeoff
  └─ Phase 3: ROS mavlink_cmd_node (arm/mode/NAV_TAKEOFF/NAV_LAND/SET_POSITION_TARGET)
              + joy_rc_node (Joy → RC_CHANNELS_OVERRIDE)
SITL (ArduCopter, gazebo-iris frame, JSON FDM): EKF fuses IMU (attitude) + GPS(=RTAB-Map, Phase 2).
```

## Phase 0 — Build & environment (one-time)
Tasks:
1. **Dockerfile** (`/home/bogdan/docker/ros_gazebo_ardupilot/Dockerfile`):
   - Add ArduPilot SITL build deps (waf toolchain: `python3-dev`, `libglib2.0-dev`,
     `protobuf-compiler`, `libusb-1.0-0-dev`, `cmake`, `g++`, etc. — confirm against the pinned
     ArduPilot's `waf` requirements).
   - Clone ArduPilot at a **pinned release tag** (e.g. the current 4.5.x/4.6.x; record the exact
     tag) into e.g. `/root/ardupilot`; `waf configure --board sitl && waf` to build **ArduCopter**.
     Result: `sim_vehicle.py` + `build/ArduCopter/arducopter`.
   - Ensure Gazebo Harmonic dev libs for the plugin build are present (`libgz-sim8-dev` / matching
     Harmonic `-dev` packages).
2. **Workspace** (`data/project_ws/src/`):
   - Vendor/clone **`ArduPilot/ardupilot_gazebo`** (has `package.xml` + `CMakeLists.txt` → buildable
     by colcon as a CMake/ament package; confirm it builds under Jazzy/Harmonic).
   - **Install its `models/`** (`iris_with_standoffs`, `iris_with_ardupilot`) into the Gazebo model
     path so `model://` mesh URIs resolve (set `GZ_SIM_RESOURCE_PATH` / `GZ_MODEL_PATH`, or copy to
     `~/.gz/models` — preserved by the `gazebo_data` volume).
   - New model xacro: `ros_gz_example_description/models/iris_fpv/model.urdf.xacro`
     (see "Model" below).
   - New ROS package for the new nodes (e.g. `fpv_ardupilot`): `rtabmap_gps_node` (Phase 2),
     `mavlink_cmd_node` + `joy_rc_node` (Phase 3).
3. **build2.sh**: keep the single-instance rule; change the final launch line to the new launch file
   (see Phase 1). Keep `LD_LIBRARY_PATH` + OpenCV args (RTAB-Map unchanged).

### Model (`iris_fpv/model.urdf.xacro`)
Single URDF used for both Gazebo spawn and `robot_state_publisher`:
- `base_link`: iris body inertial (1.5 kg + iris inertia). Visual: iris mesh via
  `model://iris_with_standoffs/meshes/iris.dae` (fallback: a simple box — SLAM/ArduPilot do not need
  the body mesh, only camera/IMU/rotor geometry). Collision: `iris_collision.stl` or a box.
- 4 `rotor_N` links + `rotor_N_joint` (continuous, axis z, poses/inertials copied from
  `iris_with_standoffs`: e.g. `rotor_0` at `0.13 -0.22 0.023`, 0.025 kg, etc.).
- `imu_link` + `imu_joint` (revolute, locked) + IMU sensor **with `<topic>imu</topic>`**, 1000 Hz
  (matches iris; keep `<pose>0 0 0 180 0 0</pose>` so the plugin's frame math holds).
- t265 stereo camera: copy the FPV model's `t265_link`, `camera_left/right_link`,
  `camera_left/right_optical_link` + joints + the two `<sensor type="camera">` blocks **verbatim**
  (topics `camera_left`/`camera_right`, L8 640×480, intrinsics) so the bridge + RTAB-Map are
  unchanged.
- `<gazebo>` plugins block: `JointStatePublisher`, `Imu` (gz-sim-imu-system), 8 `LiftDrag`,
  4 `ApplyJointForce` (on `rotor_N_joint`), and `ArduPilotPlugin` with the iris control-channel
  config (above) + Phase-2 `external_position` hook (flag default off).

## Phase 1 — Flying core (ArduPilot stabilizes/flies the iris, Gazebo-GT GPS)
Tasks:
1. **New launch** `ros_gz_example_bringup/launch/ardupilot.launch.py` (leave `fpv.launch.py` as
   reference); point `build2.sh` at it.
   - `gz_sim` (world = warehouse; **enable the ground plane** in `fpv.sdf` so the iris can land).
   - Spawn `iris_fpv` on the ground (z ≈ 0.25 m, above the legs), safe open spot.
   - **Start ArduPilot SITL** as an `ExecuteProcess`:
     `sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console` (host net →
     FDM 127.0.0.1:9002, GCS 127.0.0.1:14540).
   - `ros_gz_bridge` with the **updated** bridge yaml (below); `robot_state_publisher`;
     `madgwick_filter`; rectify nodes; `rtabmap_odom/slam/viz` (unchanged).
   - **Remove**: `fpv_controll`, `auto_control_node`, `rc_joy_tx12_node`, `rc_virtual_joy_node`,
     `fpv_nav2_bridge`, `ekf_node`, `imu_ekf_prep_node`, `body_velocity_node`, `altimeter_ekf_node`
     (verify none are consumed elsewhere before deleting).
   - Keep `gz_auto_play` (resume sim).
2. **Bridge yaml** (`ros_gz_fpv_bridge.yaml` → new `ros_gz_ardupilot_bridge.yaml`):
   - Keep: `camera_left/right` → `/stereo/stereo_camera/{left,right}/image_raw_raw`
     (+`camera_info_raw`); **iris IMU topic** → `/bno080/imu`; `/clock`.
   - Drop: `imu_control`, `altimeter`, and the ROS→GZ `fpv/gazebo/command/motor_speed` (no longer
     driven from ROS).
3. **ArduPilot params**: use the `gazebo-iris` frame defaults; minimal overrides only. Confirm the
    SITL GPS is Gazebo-GT for this phase (stock plugin `position`).

Verify Phase 1:
- `docker compose logs` / console: plugin logs "ArduPilot ready to fly", then "online" after the
  first servo packet.
- `ros2 topic hz /bno080/imu` and `/stereo/stereo_camera/left/image_raw_raw` are live.
- Connect **MAVProxy** to `udp:14540`: see GPS fix + IMU; `arm` (motors spool), `takeoff`
  (or `NAV_TAKEOFF`) → iris lifts off and **holds attitude/hovers** in Gazebo; `land` → touches
  ground. No flips/unstable drift (would indicate a frame-convention error).

## Phase 2 — RTAB-Map → SITL GPS (G1 plugin patch)
Tasks:
1. **Patch `ArduPilotPlugin.cc`** (in the vendored `ardupilot_gazebo`):
   - New SDF params: `<external_position_topic>` (gz topic) and `<use_external_position>` (bool,
     default **false** so Phase 1 behavior is unchanged).
   - In `PreUpdate`, subscribe to the external-position gz topic (latch latest, like the IMU).
   - In `CreateStateJSON`, when `use_external_position` is true and a valid external NED pose is
     present, use it for the `position` field; **keep** the existing `quaternion` (attitude from
     IMU/physics). Guard: if no external value yet, fall back to the IMU-link `WorldPose`.
2. **New node `rtabmap_gps_node`** (package `fpv_ardupilot`):
   - Reads RTAB-Map's `map→base_link` pose (TF listener or `/rtabmap/transform` / `map_data`).
   - Converts map frame (≈ x-north/y-east/z-up, origin = home) → **NED relative to home**:
     `ned = (north, east, -up)`. Home WGS84 origin is a launch param (default a local point, e.g.
     a lat/lon/alt constant; must match the SITL home so offsets are consistent).
   - Publishes NED (e.g. `geometry_msgs/Pose` or a small custom msg) on a ROS topic.
3. **Bridge**: ROS topic → gz `external_position_topic` (ROS_TO_GZ).
4. **Model/launch**: set `<use_external_position>true</use_external_position>` + the topic name;
   start `rtabmap_gps_node` (delayed, after RTAB-Map publishes the `map` frame).

Verify Phase 2:
- `rtabmap_gps_node` publishes; plugin logs the external topic subscription.
- In MAVProxy, the **GPS position tracks RTAB-Map's map position** (fly the drone; the reported
  lat/lon/alt follows the SLAM estimate, not raw Gazebo ground truth).
- ArduPilot EKF: no GPS glitches; **position hold** steers according to RTAB-Map (intentionally
  mirrors real HW — if SLAM drifts, the drone drifts; expect to tune/shorten flights).

## Phase 3 — MAVLink high-level commands + joystick RC
Tasks:
1. **`mavlink_cmd_node`** (pymavlink, connects to SITL GCS 127.0.0.1:14540):
   - ROS services/topics → MAVLink: arm/disarm (`COMMAND_LONG ARM_DISARM`), mode (`SET_MODE`
     RATE/ATTI/ALT/POS_HOLD/GUIDED/AUTO), `NAV_TAKEOFF`, `NAV_LAND`,
     `SET_POSITION_TARGET_LOCAL_NED` / `_GLOBAL_INT` (set-position).
2. **`joy_rc_node`** (pymavlink):
   - Subscribe `/joy` (from the existing `rc_virtual_joy_node` GUI in sim, or the real TX12 via
     `rc_joy_tx12_node` re-wired to emit Joy), map the 4–8 sticks to RC channels, publish
     `RC_CHANNELS_OVERRIDE` at ~30–50 Hz so the pilot flies ATTITUDE/ALT/POS_HOLD from the stick.
   - Keep `rc_virtual_joy_node` (default on) for sim; document the real-stick wiring.
3. Retire any remaining old RC-chain nodes once `joy_rc_node` is verified.

Verify Phase 3:
- `mavlink_cmd_node`: arm → mode POS_HOLD → takeoff → set-position (drone moves to the commanded
  point) → land.
- `joy_rc_node`: from the (virtual) stick, roll/pitch/yaw/throttle move the drone (RC override
  active in MAVProxy).

## Risks / failure modes
- **ArduPilot waf build** (deps/version) — pin the tag; build in the Dockerfile once; verify
  `sim_vehicle.py` runs headless.
- **Plugin build vs Harmonic** — build `ardupilot_gazebo` against the container's exact
  `libgz-sim8`; a version mismatch breaks the `.so`.
- **IMU topic mismatch** — the plugin subscribes to `scopedName(imu)+"/imu"`; read the plugin log
  line "Computed IMU topic to be: …" and make the bridge use that exact topic.
- **Frame convention** — a wrong `gazeboXYZToNED`/`modelXYZToAirplaneXForwardZDown` or IMU pose
  causes flip/roll drift on hover. Use the iris model's proven values verbatim; confirm a stable
  hover in Phase 1 before proceeding.
- **Phase-2 feedback loop** — ArduPilot now flies to the SLAM estimate; SLAM drift ⇒ drone drift
  (faithful to real HW but can be unstable). Start with short, low-speed flights; monitor EKF/GPS
  residuals.
- **Single-instance rule** — never run `build2.sh`/two sims at once; SITL + Gazebo both bind fixed
  ports (9002, 14540) under host networking.

## Out of scope
- Real-HW NMEA/GPS driver and physical FC bring-up (this plan is the sim that mirrors it).
- Nav2 / stereo-disparity re-enable (still disabled).
- Multi-vehicle, Gazebo Classic, or any non-Harmonic Gazebo.

## Open / pin during implementation (non-blocking)
- Exact ArduPilot release tag + the matching `ardupilot_gazebo` commit.
- Default home WGS84 origin (lat/lon/alt) for the map↔NED↔WGS84 conversions.
- Whether `ardupilot_gazebo` builds cleanly under colcon on Jazzy, or needs a standalone CMake build
  + manual `.so` install into Gazebo's plugin path.

---

## Implementation log — verified facts & decisions (2026-12-06)

### Open items resolved
- **ArduPilot tag**: `Copter-4.7.3`. **ardupilot_gazebo commit**:
  `f116b03552d05c8d0b0bed5ed67033a1183121d1` (vendored, `.git` stripped; see
  `src/ardupilot_gazebo/VENDOR.md`).
- **Home origin**: Adelaide, `-35.363262 / 149.165237 / 584 m / 0°` (EARTH_WGS84),
  set as the world's spherical-coordinates origin in `ardupilot.sdf`. This equals
  the `gazebo-iris` frame's SITL defaults, so **no `.parm` append is needed**.
- **ardupilot_gazebo builds cleanly under colcon** on Jazzy (ament_cmake) against
  the image's `libgz-sim8` 8.15.0 / `libgz-cmake3` 3.6.0 — all four plugins link.
  No standalone CMake/manual `.so` install needed. (Requires gstreamer dev, now
  baked into the Dockerfile.)

### Verified technical corrections
- **rosdep**: `gz-sim8` (no rule) and `gz-cmake3` (no definition) must be
  `--skip-keys`'d in `build2.sh`. `rapidjson-dev`, `libopencv-dev`,
  `libgstreamer1.0-dev`, `libgstreamer-plugins-base1.0-dev`,
  `gstreamer1.0-plugins-{bad,ugly}`, `gstreamer1.0-libav`, `gstreamer1.0-gl`
  all resolve via `#apt` (rosdep would install them; the Dockerfile bakes them
  in so rosdep is a no-op and the build is self-contained).
- **Plugin search path**: gz-sim8 searches `GZ_SIM_SYSTEM_PLUGIN_PATH` (the
  vendored `.sh` hook's `GZ_SIM_PLUGIN_PATH` is **not** read). `ardupilot.launch.py`
  sets `GZ_SIM_SYSTEM_PLUGIN_PATH` (=<install>/lib/ardupilot_gazebo),
  `GZ_SIM_RESOURCE_PATH`, `SDF_PATH` explicitly.
- **IMU topic**: the `iris_fpv` IMU sensor has **no** `<topic>` (required so the
  plugin's scoped subscription resolves), so gz publishes it at
  `/world/demo/model/iris_fpv/link/imu_link/sensor/imu_sensor/imu`. The bridge
  maps that exact scoped topic → `/bno080/imu`.
- **SITL wiring**: origin params are `SIM_OPOS_LAT/LNG/ALT/HDG` (not
  `SIM_ORIGIN_*`). MAVLink `serial0 = tcp:127.0.0.1:5760` (**single client**).
  JSON FDM ports: `SIM_IN_PORT 9003` (SITL listens for state JSON),
  `SIM_OUT_PORT 9002` (plugin `fdm_port_in`), `RCIN_PORT 5501` (unused with the
  JSON FDM → RC goes via MAVLink `RC_CHANNELS_OVERRIDE`).
- **sim_vehicle.py**: lives at `Tools/autotest/sim_vehicle.py`; resolves the
  binary relative to the checkout (`root_dir`), so cwd-independent. Launch:
  `python3 /root/ardupilot/Tools/autotest/sim_vehicle.py -v ArduCopter -f
  gazebo-iris --model JSON --no-mavproxy` with `cwd=/root/ardupilot`. No
  `--map`, no `--console`. `gazebo-iris` is an `external` frame with the JSON
  model; `--model JSON` + `--no-mavproxy` confirmed as valid options.
- **mavproxy excluded from the image** (fails to import under `--no-deps`).
  `pymavlink` 2.4.50 + `pyserial defusedxml pynmeagps packaging` install via
  `pip3 --break-system-packages --no-deps`. Manual GCS = stop `mavlink_cmd_node`
  (`mavlink_node:=false`) + on-demand mavproxy.
- **NAV_TAKEOFF**: sent as COMMAND_LONG; ArduPilot forces
  `MAV_FRAME_GLOBAL_RELATIVE_ALT`, `param7` = altitude [m] **above home**
  (`handle_MAV_CMD_NAV_TAKEOFF`, `GCS_MAVLink_Copter.cpp`).
- **Frame**: the plugin's Aircraft world frame `wldA` is NED (ArduPilot earth
  frame) — exactly what SITL's JSON `position` consumes and what
  `rtabmap_gps_node` publishes (home-relative). The Phase-2 patch gates the
  `"position"` write on `use_external_position`.
- **xacro**: `<xacro:arg name="X" default="Y"/>` values must be referenced as
  `${xacro.arg('X')}`; a bare `${X}` raises "name 'X' is not defined".

### Implementation decisions / deviations from the plan sketch
- **Phase 1 verification via `mavlink_cmd_node` ROS services** (`/mav/arm`
  SetBool, `/mav/land` Trigger, `/mav/takeoff` Float32, `/mav/mode` String)
  instead of MAVProxy (not in the image). The node is the single TCP 5760
  client, sends GCS heartbeats (~1 Hz, avoids the ArduPilot GCS failsafe),
  reconnects automatically, and maps `/joy` → `RC_CHANNELS_OVERRIDE` (~30 Hz,
  only while the stick is fresh; mode-2 axes 0/1/3/2 → ch1/2/3/4).
- **Control stack retired** from the new launch (packages stay in `src/`):
  `rc_joy_tx12`, `auto_control`, `fpv_controll`, `imu_ekf_prep`, `ekf_node`,
  `body_velocity`, `altimeter_ekf`, `fpv_nav2_bridge`. **Kept**: RTAB-Map stereo
  pipeline (rectify ×2, stereo_odometry, rtabmap, rtabmap_viz), Madgwick,
  `sim_stereo_camera_node`, `robot_state_publisher`, rviz, `joy_node` +
  virtual joy, `gz_auto_play`.
- **`iris_fpv` is the single source of truth**
  (`ros_gz_example_description/models/iris_fpv/model.urdf.xacro`); the vendored
  `ardupilot_gazebo` models/worlds are unused. World `ardupilot.sdf`: world name
  `demo`, no fuel depot, ground plane enabled, `cube_grid` kept, world-level
  Physics/Sensors/UserCommands/SceneBroadcaster/Imu/NavSat plugins, 1 ms physics
  `type="ignore"`. Spawn at `(-2, 0, 0.25)` yaw 0 (faces the cube_grid panel).
- **Phase-2 calibration**: `rtabmap_gps_node` `align_rpy_deg` (default
  `[0, 180, 90]`) and `origin_ned` (default `[0,0,0]`) map the RTAB-Map map
  frame onto NED/home and are tuned empirically in Phase 2 by comparing
  `/mav/fix` with the drone's actual motion.

### Files created / modified
- `src/ros_gz_example_description/models/iris_fpv/model.urdf.xacro` (new; validated).
- `src/ros_gz_example_gazebo/worlds/ardupilot.sdf` (new; `gz sdf -p` OK).
- `src/fpv_ardupilot/` (new ament_python pkg: `mavlink_cmd_node.py`,
  `rtabmap_gps_node.py`; py_compile OK).
- `src/ros_gz_example_bringup/launch/ardupilot.launch.py` +
  `config/ros_gz_ardupilot_bridge.yaml` (new; py_compile / YAML OK).
- `src/ardupilot_gazebo/src/ArduPilotPlugin.cc` (Phase-2 patch; compiles) +
  `VENDOR.md` (new).
- `Dockerfile` (gstreamer dev+runtime, ArduPilot Copter-4.7.3 waf build,
  pymavlink pip) and `build2.sh` (rosdep `--skip-keys gz-sim8 gz-cmake3`;
  launch `ardupilot.launch.py "$@"`).
