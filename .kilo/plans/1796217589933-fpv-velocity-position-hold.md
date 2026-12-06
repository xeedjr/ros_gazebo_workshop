# FPV Velocity + Position Hold Controller

Goal: stabilize the FPV drone in the air (relative position hold) and command
velocities — **forward and sideways in the horizontal plane perpendicular to
gravity**, plus vertical — from the RC sticks and/or a ROS topic, on top of
the existing attitude/altitude controller.

## Context (what already exists, do not rebuild)

- **Fast inner loop (keep untouched):** `fpv_controll/controll.py`
  (data/project_ws/src/fpv_controll/fpv_controll/controll.py) — angle PIDs →
  rate PIDs → motor mix at **250 Hz** on `/imu_control/data_raw`
  (`imu_control_sensor` update_rate 250 in model.urdf.xacro); vertical
  velocity → throttle PID (channel 1500 = "hold 0 m/s vertical velocity" =
  hover). Consumes `/rc_input_corrected` (UInt16MultiArray):
  `[0]=roll, [1]=pitch, [2]=yaw, [3]=throttle`, 1500 center, ±500 range.
  Channel → control mapping (invert when generating channels):
  - angle deg = `(ch-1500)/500 * 20`  →  `ch = 1500 + deg*25`
  - yaw rate deg/s = `(ch-1500)/500 * 50 * -1`  →  `ch = 1500 - rate*10`
  - vertical vel m/s = `(ch-1500)/500 * 2.5`  →  `ch = 1500 + v*200`
  - existing quirk: vertical-velocity PID `output_limits = (10, 100)` —
    descent authority is capped (keep as-is, document).
- **Observation (already verified):** Gazebo IMU → Madgwick (`/imu/data`,
  100 Hz; roll/pitch gravity-referenced via accel, yaw by gyro integration) →
  `imu_ekf_prep_node` + RTAB-Map stereo VO `/odom` + `altimeter_ekf_node`
  `/altimeter_odom` → `ekf_node` (config/ekf_fpv.yaml, 3D, 50 Hz) →
  `/odometry/filtered`; `body_velocity_node` → `/fpv/body_velocity`
  (TwistStamped, **body frame: x=forward, y=left (right = −y), z=up**).
  Altimeter is the z-position authority (VO z drifts −1.45 m/25 min).
- **RC input:** `rc_joy_tx12_node` → `/rc_input` (UInt16MultiArray):
  `[0]=roll, [1]=pitch, [2]=yaw, [3]=thr, [4]=btnA, [5]=swB, [6]=swC,
  [7]=btnD, [8]=swE` (1500 center, ±500). TX12 switchB = `data[5]`.
  `rc_virtual_joy_node` (default on) publishes the same TX12 layout on
  `/joy` with keyboard (W/S pitch, A/D roll, arrows throttle/yaw) and a
  SWITCH B checkbox — used for stick testing.
- `auto_control_node` (experimental Manual/Hold/Navigate state machine) is
  superseded and removed from the launch (package kept in repo). Its
  `/yaw_effort` subscriber disappears; `image_recogn` (publisher) is not in
  this launch, so nothing else is affected.
- Same topic chain exists on the real drone (BNO080 + stereo + baro), so the
  new node must be pure ROS with no Gazebo dependencies.

## Resolved design decisions

| Decision | Choice |
|---|---|
| Setpoint source | Sticks **and** `geometry_msgs/Twist` on `/fpv/cmd_vel`; topic wins when fresh (< 0.5 s) |
| `/fpv/cmd_vel` meaning | `linear` = **(forward, right, up)** m/s in the **gravity-level plane tied to the drone's yaw** (same semantics as the sticks); `z = 0` → alt-hold; `angular.z` = yaw rate rad/s |
| Command plane | Forward/right commands are **projected onto the horizontal plane perpendicular to gravity** — no vertical component from body tilt (user requirement); vertical is always pure up/down |
| Hold semantics | Relative hold: centered = zero velocity setpoint, EKF feedback cancels drift (no GPS, no map-frame targeting) |
| Horizontal law | Stick gives an immediate attitude component (same scale as manual mode) **plus** a velocity-PI correction that drives velocity error to zero (position hold). `stick_gain=1.0` default; `0.0` = pure velocity mode |
| Vertical | Throttle centered (deadband) = alt-hold (altitude PI on EKF z, latch at hold entry); deflected = vertical velocity ±2.5 m/s |
| Yaw | HOLD: stick yaw channel passes through unchanged (deadband→1500) = exact manual feel; centered = heading hold. Topic `angular.z` overrides when fresh |
| Mode switch | TX12 switchB (`/rc_input` `data[5]`, debounced 200 ms): 0=Manual (angle pass-through), 1=Velocity Hold |
| `auto_control_node` | Removed from `fpv.launch.py`; new node sits directly after `rc_joy_tx12_node` |

### Horizontal-plane command construction (core of the design)

Attitude source: Madgwick orientation quaternion from `/imu/data` →
`R_b2e` (body → gravity-level frame E: z = −gravity, x/y = horizontal plane).
Roll/pitch are gravity-referenced (accelerometer) and drift-free; yaw
accuracy is irrelevant because the command round-trips through `R_b2e`
(`R_b2eᵀ · R_b2e` cancels) — only the tilt removal matters.

Per control cycle (20 Hz), given command magnitudes
`(v_fwd, v_right, v_up)` [m/s]:

1. `f = R_b2e·[1,0,0]ᵀ` (nose direction in E), `û = [0,0,1]`.
2. `f_h = f − (f·û)û`; if `‖f_h‖ < min_proj (0.5)` (nose near vertical),
   fall back to yaw-only: `ψ` = Euler yaw of `R_b2e`,
   `f_h = [cosψ, sinψ, 0]`.
3. `f_h /= ‖f_h‖`; `r_h = f_h × û` (right direction, unit, horizontal,
   ⊥ forward and ⊥ gravity).
4. `v_cmd_E = v_fwd·f_h + v_right·r_h + v_up·û`.
5. `v_cmd_body = R_b2eᵀ · v_cmd_E` → used by the body-frame loop below
   (same math pattern as `body_velocity_node.quat_to_rot_matrix`).

Feedback is `/fpv/body_velocity` (body frame, EKF attitude). Residual:
EKF-attitude vs Madgwick-attitude mismatch (both from the same IMU) leaves
a small bias, not a drift; acceptable.

## Tasks

### 1. New package `src/fpv_velocity_control` (ament_python)

`velocity_control_node.py`, entry point `velocity_control` (mirror
`fpv_body_velocity/setup.py` style; `simple_pid` already installed by
`build2.sh`).

Subscribes:
- `/rc_input` (UInt16MultiArray)
- `/fpv/body_velocity` (TwistStamped)
- `/odometry/filtered` (Odometry, altitude z)
- `/imu/data` (Imu, orientation quaternion for the projection)
- `/fpv/cmd_vel` (Twist, optional)

Publishes:
- `/rc_input_corrected` (UInt16MultiArray) — the only control output
- `/fpv/flight_status` (String): `MANUAL` | `HOLD` | `HOLD_STALE`
- Debug traces (Float64MultiArray `[setpoint, measured, output]`, existing
  style): `/fpv/vel_pid/x`, `/fpv/vel_pid/y`, `/fpv/vel_pid/z`

Runs a 20 Hz timer. Behavior:

**MANUAL (switchB=0, or hold not ready, or HOLD_STALE):** pass through
`[roll, pitch, yaw, thr]` from `/rc_input`. If `/rc_input` stale > 0.5 s,
publish `[1500,1500,1500,1500]` (level hover) in **any** mode.

**HOLD (switchB=1 and hold ready):**
- Hold-ready = `/fpv/body_velocity`, `/odometry/filtered`, `/imu/data` all
  fresh (< 0.5 s) for ≥ 2 s. Until ready, stay MANUAL and log.
- Latch `alt_ref` = current EKF z on entry to HOLD (relative hold).
- Command selection: if `/fpv/cmd_vel` fresh → `(forward, right, up)` =
  `linear.x/y/z`, yaw rate = `angular.z` rad/s (→ deg/s); else sticks with
  deadband 0.05: `v_fwd = norm(pitch_stick)·VMAX`,
  `v_right = norm(roll_stick)·VMAX`, `v_up = norm(thr_stick)·2.5`, where
  `norm = (ch−1500)/500` clamped [−1,1] and scaled by sign params (verify in
  sim, see Risk 1). Topic `z = 0` and stick in deadband both mean alt-hold.
- Build `v_cmd_body` via the projection above.
- Measured velocity: first-order low-pass (~`lpf_cutoff_hz 4.0`) on
  `/fpv/body_velocity` before error computation (VO velocity is noisy at the
  20 Hz loop rate).
- Horizontal (per axis x=forward→pitch channel, y=left→roll channel):
  `angle_sp = clamp( stick_gain·stick_angle_equiv + clamp(Kp_v·(v_cmd_body −
  v_meas) + Ki_v·∫err, ±corr_max_deg), ±max_angle_deg )`, where
  `stick_angle_equiv` uses the **exact manual-mode transform**
  (`norm·20°`), so a deflected stick feels like manual flight with velocity
  stabilization added. Slew-limit `angle_sp` at `slew_rate_deg_s` (40°/s).
  Channel: `ch = 1500 + deg·25` (sign params).
- Vertical: if in deadband → `vz_cmd` from altitude PI on `(alt_ref −
  z_ekf)` clamped ±2.5 m/s; else `vz_cmd = norm_thr·2.5` (topic z overrides
  when fresh and non-zero). Channel: `ch = 1500 + vz·200`.
- Yaw: pass through the stick yaw channel (deadband → 1500); topic override:
  `ch = 1500 − yaw_rate_deg_s·10` (built-in sign flip in `fpv_controll`;
  `yaw_sign` param for verification).
- **Safety fallback:** while in HOLD, if `/fpv/body_velocity` stale > 0.5 s
  → immediately output MANUAL pass-through, publish `HOLD_STALE`, log a
  warning once per event; re-arm when fresh again. RC staleness does **not**
  change the mode (a HOLD drone with RC loss simply levels off and hovers:
  zero velocity setpoint + alt-hold).

Parameters (declare_parameter, defaults are starting points, tune per
validation): `vmax_horizontal 2.0`, `vmax_vertical 2.5`, `yaw_rate_max_deg
50.0`, `max_angle_deg 20.0`, `stick_gain 1.0`, `kp_v 4.0` (deg per m/s),
`ki_v 0.0`, `corr_max_deg 10.0`, `alt_kp 0.8` (m/s per m), `alt_ki 0.1`,
`slew_rate_deg_s 40.0`, `lpf_cutoff_hz 4.0`, `min_proj 0.5`, `deadband
0.05`, `loop_hz 20`, `stale_timeout 0.5`, `switch_debounce 0.2`,
`pitch_sign 1.0`, `roll_sign 1.0`, `yaw_sign 1.0`.

Node must be crash-proof: no work before first message on any input (lazy
init), no exceptions on partial data — the workspace contains core dumps from
previous instability, so defensive coding matters.

### 2. Launch change — `src/ros_gz_example_bringup/launch/fpv.launch.py`

- Remove the `auto_control_node` Node and its entry in
  `delayed_control_actions`.
- Add `velocity_control_node` (package `fpv_velocity_control`,
  `use_sim_time` param) in the same `delayed_control_actions` timer group
  (t=10 s), with `UnlessCondition(LaunchConfiguration('autonomous'))` so
  `/rc_input_corrected` has exactly one publisher in both modes
  (autonomous mode keeps `fpv_nav2_bridge` as the publisher).
- No bridge config changes (all topics are internal ROS).

### 3. Build + start

- Rebuild via the normal single-instance flow: on the host `./start_sim.sh`
  (runs `build2.sh` inside `compose.sim.yaml`; grants X display; streams
  output). Verify no instance already runs first
  (`ps aux | grep -E "build2.sh|ros2 launch|gz sim"`).
- Wait for the t=30 s SLAM/EKF group; confirm
  `ros2 topic hz /fpv/body_velocity` and `/odometry/filtered` are publishing
  before arming HOLD.

## Validation (in sim, in order)

1. **Manual baseline (switchB=0):** fly as before; must feel identical to
   pre-change behavior (no regression from the new node in the chain).
2. **Hover/alt-hold:** enter HOLD with sticks centered at z≈3 m; log EKF pose
   for 5 min. Accept: z within ±0.1 m of entry; x/y within ±0.3 m (slow VO
   drift acceptable, no sustained drift rate).
3. **Horizontal-plane requirement (key test):** in HOLD, command forward
   1.0 m/s for 10 s via topic; the drone pitches forward while accelerating,
   but **EKF z must stay within ±0.1 m of entry altitude** — no dive from
   body tilt. Repeat with a rightward 1.0 m/s command (banked right, z held).
4. **Velocity commands via topic** (each: command, hold 5 s, command 0, check
   decel + hold):
   - forward: `ros2 topic pub -1 /fpv/cmd_vel geometry_msgs/msg/Twist
     "{linear: {x: 1.0}}"` → `/fpv/body_velocity.linear.x` ≈ +1.0
   - right: `linear.y: 1.0` → body `linear.y` ≈ −1.0 (right = −y in body frame)
   - up: `linear.z: 1.0` → `linear.z` ≈ +1.0, then 0 → alt-hold resumes
   - yaw: `angular.z: 0.5` → steady ~28.6 °/s
5. **Stick commands** via the virtual joystick (keyboard/sliders): deflection
   ≈ VMAX-normalized velocity with immediate manual-like attitude response;
   centered = hold.
6. **Yaw feel / signs:** verify stick yaw direction and all sign params; flip
   params if reversed (do not hard-code).
7. **VO failover:** in the container `pkill -f stereo_odometry`; within ~0.5 s
   the node logs the fallback, publishes `HOLD_STALE`, and the drone stays
   level under manual pass-through. Restart the SLAM stack and confirm HOLD
   re-arms.
8. **RC loss:** stop the virtual joy process; expect level hover at
   `[1500×4]` output (behavior change: the old stack kept the last RC input).
9. **Single publisher:** `ros2 topic info /rc_input_corrected` shows exactly
   one publisher in both `autonomous:=false` and `autonomous:=true` modes.
10. **No regressions:** existing trace topics (`pid_roll`, `angl_pid_pitch`,
    `vert_speed_pid`, …) still publish; no new core dumps in the workspace.

## Risks / notes

1. **Sign conventions unverified:** `/fpv/body_velocity` uses y=left while
   the RC mapping and the user's "right" are opposite, and `fpv_controll`
   flips yaw sign internally. All signs are parameters; validation steps 3–6
   resolve them before any tuning.
2. **VO quality in `fpv.sdf`:** the world is a Depot + a small 0.21 m cube
   checkerboard at 0.2 m height (sparse texture, drone spawns at z=3 m).
   Weak features degrade hold quality. If hold is unstable, first suspect VO
   (check `/odom` rate/noise in RViz), not the controller gains. World
   enrichment is out of scope for this plan.
3. **Relative hold only:** with no GPS, long-duration hold drifts with VO
   error — documented limitation, matches the decision above.
4. **EKF/VO start at t=30 s:** HOLD cannot arm before that; status topic +
   logging make this visible.
5. **Odom vs gravity tilt:** the EKF odom frame is not guaranteed
   gravity-aligned; the command projection uses the gravity-referenced
   Madgwick attitude, leaving a small (bias-level) mismatch with the
   body-velocity measurement frame. Acceptable for hold; revisit only if
   steady-state velocity offset > ~0.1 m/s appears.
6. **Vertical descent authority** is capped by the existing `output_limits
   (10, 100)` on the vertical-velocity PID in `fpv_controll` (unchanged).
7. `auto_control`'s experimental Navigate (L1) feature disappears from the
   launch; the package remains in the repo for reference.
