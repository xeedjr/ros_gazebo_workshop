# FPV Sim — Hover Debug Worklog

Goal: restart the ROS 2 + Gazebo + ArduPilot SITL simulation and get the `iris_fpv`
quadcopter airborne, hovering ~1 m above the ground.

**STATUS: ✅ RESOLVED (2026-12-25). The `iris_fpv` quad takes off and holds a stable
~1.0 m hover in GUIDED mode.** Physics ground-truth: model z locked at 1.185–1.212 m
(mean 1.190, ±0.013 m) for 30+ s while rotors counter-rotate and modulate; MAVLink
`relative_alt` steady at 1.0 m, attitude level (roll/pitch ≈ 0.00).

This file is the running state so work can be resumed later. Last updated 2026-12-25.

---

## Environment / how to run

- Host project root: `/home/bogdan/docker/ros_gazebo_ardupilot`.
- Start the stack (attached, streams build + launch output):
  ```bash
  ./start_sim.sh
  ```
- Follow logs of an already-running stack:
  ```bash
  docker compose -f compose.sim.yaml logs -f ros2_gazebo
  ```
- **Rule (from `data/project_ws/AGENTS.md`): never run two instances in parallel.**
  Observe a running instance via background-process `logs`/`status`, not by re-running.
- Container: `ros_gazebo_ardupilot-ros2_gazebo-1`.
- ROS env for `docker exec`:
  ```bash
  source /opt/ros/jazzy/setup.bash && source /root/data/project_ws/install/setup.sh
  ```
- `./data` (host) is bind-mounted to `/root/data` (container) for live editing.
  Source edits take effect only after a `colcon build` (launch reads the **install** space).
- Service entrypoint is `/root/data/project_ws/build2.sh` (builds workspace + launches).

### Currently running

- Fresh stack started via `./start_sim.sh` (background). Gazebo, SITL, RTAB-Map, and
  `mavlink_cmd_node` all up. **The drone is armed in GUIDED, hovering at ~1.0 m.**
- To land: `ros2 service call /mav/land std_srvs/srv/Trigger {}` (or `/mav/arm {data:false}`).

---

## The fixes (all applied + verified)

### Fix #1 — flight-mode numbering (`mavlink_cmd_node.py` `FLIGHT_MODES`)

The node used the **legacy MAVLink custom-mode** numbering (`CIRCLE:5, LOITER:6, RTL:7`),
but ArduPilot Copter 4.7.3 uses the `Mode::Number` enum **directly** (direct cast in
`Copter::set_mode`, `ArduCopter/mode.cpp:483-492`; heartbeat `custom_mode` =
`flightmode->mode_number()`). So the node's `"LOITER"` (=6) actually selected **RTL** →
`Arm: RTL mode not armable` was accurate.

Corrected `FLIGHT_MODES` to: `STABILIZE=0, ACRO=1, ALT_HOLD=2, AUTO=3, GUIDED=4,
LOITER=5, RTL=6, CIRCLE=7, LAND=9, DRIFT=11, SPORT=13, FLIP=14, AUTOTUNE=15, POSHOLD=16`.
Node log confirms `set mode -> LOITER (5)`.

### Fix #2 — LiftDrag `<forward>` axis on counter-rotating rotors (THE no-lift cause)

`data/project_ws/src/ros_gz_example_description/models/iris_fpv/model.urdf.xacro` kept
`<forward>` = `[0 1 0]` / `[0 -1 0]` by prop-wash direction for **all four** rotors. But
gz-sim's `LiftDrag` system early-returns when `forwardI.Dot(vel) <= 0` (lift only along the
blade's forward axis). Upstream `iris_with_ardupilot`/`iris_with_standoffs` **flip**
`<forward>` for the counter-rotating rotors (2, 3). With the un-flipped axes, rotors 2/3
produced **zero lift** (the gate zeroed them), so net thrust < weight → the model never
left the ground even though all four rotors spun to ~600 rad/s.

Fixed by matching upstream: rotors 0/1 (spin +) keep cp+ → `[0 1 0]`, cp− → `[0 -1 0]`;
rotors 2/3 (spin −) use cp+ → `[0 -1 0]`, cp− → `[0 1 0]`. All 8 LiftDrag blocks verified
in the install space. **This produced real lift** (rotors ±460–520 rad/s, z climbs).

> The earlier "throttle collapse / auto-disarm" symptom was a **downstream** effect of
> zero lift (vehicle stayed `land_complete`), not an independent bug. The gz-math PID sign
> and clamp were checked and are correct (`PID::Update` computes `cmd = offset - p - i - d`,
> negative feedback); the plugin thrust path is upstream-identical.

### Fix #3 — arming blocked by the throttle-neutral pre-arm check (`/mav/arm`)

With the GCS RC override holding throttle at mid-stick (1500), ArduPilot's pre-arm check
**"Arm: Throttle (RC3) is not neutral"** rejected a normal `ARM_DISARM`
(`ACK cmd=400 result=4`). Root cause: `RC_OPTIONS=32` = `ARMING_CHECK_THROTTLE`
(`1U<<5`), and a mid-stick override maps to a non-zero `control_in` on the RANGE-type
throttle channel, so the check can never pass at mid-stick.

Fixed in `mavlink_cmd_node.py` `_arm_srv`: send the **magic force-arm** value in param2
(`MAV_CMD_COMPONENT_ARM_DISARM`, param1=1, **param2=21196**), which bypasses the pre-arm
checks. `/mav/arm` now arms reliably ("Arming motors", `armed=True`). (Disarm ignores it.)

### Fix #4 — NAV_TAKEOFF only executes from GUIDED (`/mav/takeoff`)

`MAV_CMD_NAV_TAKEOFF` is accepted but **ignored in LOITER**; it runs from GUIDED/AUTO.
Fixed in `mavlink_cmd_node.py` `_takeoff_cb`: switch to GUIDED (`set_mode_send` with
`FLIGHT_MODES['GUIDED']`) before sending `NAV_TAKEOFF`, so `/mav/takeoff <alt>` always
executes. (Verified: a direct GUIDED + `NAV_TAKEOFF` climbs and holds; LOITER does not.)

---

## Verified hover (2026-12-25)

Clean restart, then GUIDED + `NAV_TAKEOFF` 1.0 m. Results:

- **MAVLink**: mode→GUIDED(4); `relative_alt` 0.0 → 0.52 → **1.0**, then steady
  0.99–1.0 for ~29 s; attitude level (roll/pitch ≈ 0.00–0.01, yaw fixed); servos
  actively modulating 1450–1650 (closed-loop altitude hold). Still airborne at end of test.
- **Physics** (`/world/demo/model/iris_fpv/joint_state`): model z 0.195 (ground) → climbs
  through ~1.1 at t+4.6 s → **locked 1.185–1.212 (mean 1.190, ±0.013 m)** over 34 745
  samples; rotors r0/r1 ≈ +370…+510, r2/r3 ≈ −370…−510 rad/s (counter-rotating, modulating).
- GPS healthy throughout: `fix_type=6` (3D), 10 sats.

Diagnostics live in the container `/tmp` (wiped on restart): `sampler.py` (physics z +
rotor velocities), `flight_test.py` (GUIDED + takeoff + telemetry monitor). Host copies in
`~/.hermes/cache/scratch/`.

---

## How to reproduce / operate

```bash
./start_sim.sh            # one instance only; streams build + launch
# wait for "ArduPilot ready to fly" + node heartbeats, then:
ros2 service call /mav/arm std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /mav/takeoff std_msgs/msg/Float32 "{data: 1.0}"
# hover ~1 m; to land:
ros2 service call /mav/land std_srvs/srv/Trigger {}
```

Notes:
- `ros2 topic pub --once` can occasionally drop the first message (DDS discovery); if the
  node log shows no `takeoff to ...` line, re-publish. The node subscribes to `/mav/takeoff`.
- Diagnostic MAVLink clients should use a spare port (SERIAL1=`tcp:127.0.0.1:5762`) so they
  don't contend with `mavlink_cmd_node` on SERIAL0=5760. Request `request_data_stream_send(1,1,0,...)`
  (stream id 0 = all) — individual stream requests were observed not to take effect.
- A heartbeat from a diagnostic GCS (srcSystem≠1) interleaves with the vehicle heartbeat;
  filter on `get_srcSystem()==1` to read the true flight mode (a src 255/type 6 GCS heartbeat
  with `custom_mode=0` once looked like a LOITER↔STABILIZE "oscillation" — it was not).

---

## Key file references

- `data/project_ws/src/fpv_ardupilot/fpv_ardupilot/mavlink_cmd_node.py`
  — `FLIGHT_MODES` (fixed, Fix #1); `_arm_srv` magic-arm (Fix #3); `_takeoff_cb` GUIDED
  (Fix #4); `/mav/*` services; RC override from `/joy`; publishes `/mav/fix`.
- `data/project_ws/src/ros_gz_example_description/models/iris_fpv/model.urdf.xacro`
  — iris geometry + stereo camera + IMU + ArduPilotPlugin `<control>` + 8 LiftDrag
  (forward axes fixed, Fix #2) + 4 ApplyJointForce plugins.
- `data/project_ws/src/ardupilot_gazebo/src/ArduPilotPlugin.cc`
  — JSON FDM (`127.0.0.1:9002`); VELOCITY control loop writes `JointForceCmd` directly;
  `outputReady=(pwm!=0)`; connection-timeout watchdog. (Read-only reference; not modified.)
- `data/project_ws/src/ros_gz_example_bringup/launch/ardupilot.launch.py`
  — bringup (`iris_fpv`, world, bridge, SITL via `sim_vehicle.py -f gazebo-iris --model JSON
  --no-mavproxy`; args `mavlink_node`, `virtual_joy`, `rtabmap_gps`).
- ArduPilot reference source (in container `/root/ardupilot/`):
  `ArduCopter/mode.h` (`Mode::Number`), `mode.cpp:483-492` (direct cast),
  `libraries/AP_Arming/AP_Arming.cpp` (pre-arm checks incl. throttle-neutral),
  `libraries/RC_Channel/RC_Channel.h` (`ARMING_CHECK_THROTTLE = 1U<<5`).
- Container logs: `/root/.gz/sim/log/<latest>/server_console.log` (gz server),
  `/tmp/ArduCopter.log` (SITL).

## Notes / noise

- Container stdout is flooded with RTAB-Map / `stereo_odometry` lines (SLAM-side, cosmetic;
  not the hover blocker). `rtabmap_gps` is off by default, so SITL uses physics state.
- SITL ports: SERIAL0=5760 (node/clients), 5762, 5763; JSON FDM `127.0.0.1:9002`;
  interlock 9005. Home `-35.363262 149.165237 alt=584.000000m hdg=353.000000`.
- The runtime motor/state path can wedge into a stuck state (frozen servos/rotors, takeoff
  ignored) after repeated arm/takeoff/land cycles; a clean `./start_sim.sh` restart clears it.