# Controlling the Drone in SLAM Mode Without GPS

How this stack flies the `iris_fpv` ArduPilot quad with **no GPS at all**:
position comes from RTAB-Map visual SLAM and is injected into SITL as an
*external position*. ArduPilot's EKF fuses it, so GUIDED / LOITER position
control works with zero satellites.

Verified in flight 2026-12-25: takeoff 1.5 m, +4.0 m forward -> GPS east
+4.003 m, -4.0 m back -> |back to start| 0.000 m, clean land, rtabmap stable.

---

## 1. Pipeline

```
gz stereo camera
  -> stereo_odometry (rtabmap_odom, stereo VIO)     -> /odom TF + odometry
  -> rtabmap (SLAM graph, rtabmap.db)               -> map->odom->base_link TF
  -> rtabmap_gps_node (fpv_ardupilot)               -> /rtabmap_gps/ned (Pose, 10 Hz)
  -> ros_gz_bridge  (/rtabmap_gps/ned -> /external_position, ROS_TO_GZ)
  -> ArduPilotPlugin (vendored + patched)           -> SITL "GPS" / external position
  -> ArduPilot EKF fuses it -> position control (GUIDED/LOITER) with no GPS
```

- `rtabmap_gps_node` listens to the TF tree `map -> base_link`, latches the
  first valid transform as the map origin, and publishes
  `ned = origin_ned + R_align * (p_map - p_map_latched)`.
- The plugin latches the physics<->SLAM frame offset on the **first** external
  position (`offset = physicsNED - externalPos`; observed `(0, -2, -0.195)`),
  so enabling injection causes **no GPS jump** even though the drone spawns at
  gz `(-2, 0)` which is not the SLAM map origin.

## 2. Enabling SLAM mode (Phase 2)

```
./start_sim.sh                    # Phase 2 ON by default (SIM_LAUNCH_ARGS=rtabmap_gps:=true)
SIM_LAUNCH_ARGS="" ./start_sim.sh # Phase 1 only: NO SLAM GPS injection
```

- The system must be started through `build2.sh` (the container entrypoint);
  run exactly one instance; `xhost +local:` first. See `AGENTS.md`.
- `rtabmap_gps:=true` also passes `use_external_position:=true` to the
  `iris_fpv` xacro, so the plugin subscribes to `/external_position`.
- **Never edit bind-mounted (`data/`) files from the host** — make every edit
  inside the container (`docker exec` / `docker cp`).

## 3. Control interfaces (`mavlink_cmd_node`)

MAVLink TCP client to SITL at `tcp:127.0.0.1:5760` (`source_system` 255).
SITL streams telemetry **only to the first connected client**.

Services — must be **called**; publishing to them is silently dropped:

| Interface | Type | Use |
|---|---|---|
| `/mav/arm`  | `std_srvs/srv/SetBool` | `{data: true}` arm, `{data: false}` disarm |
| `/mav/land` | `std_srvs/srv/Trigger` | land |

Topics:

| Interface | Type | Use |
|---|---|---|
| `/mav/mode`    | `std_msgs/msg/String`      | flight mode name (see below) |
| `/mav/takeoff` | `std_msgs/msg/Float32`     | climb to N m above home; auto-switches to GUIDED |
| `/mav/move`    | `geometry_msgs/msg/Vector3`| `x`=forward, `y`=right, `z`=up (metres, **body frame**, rotated by current yaw into the NED target). `z=0` holds the current relative altitude; `z>0` climbs |
| `/joy`         | `sensor_msgs/msg/Joy`      | RC override (`rc_enabled=true` by default, 30 Hz) |
| `/mav/fix`     | `sensor_msgs/msg/NavSatFix`| telemetry, for verification |

`FLIGHT_MODES`: `STABILIZE=0 ACRO=1 ALT_HOLD=2 AUTO=3 GUIDED=4 LOITER=5 RTL=6 CIRCLE=7 LAND=9`

## 4. Flying in SLAM mode (GUIDED)

```
# inside the container: source /opt/ros/jazzy/setup.bash + install/setup.sh, export ROS_DOMAIN_ID=0
ros2 service call /mav/arm std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /mav/takeoff std_msgs/msg/Float32 "{data: 1.5}"
ros2 topic pub --once /mav/move geometry_msgs/msg/Vector3 "{x: 4.0, y: 0.0, z: 0.0}"
ros2 topic pub --once /mav/move geometry_msgs/msg/Vector3 "{x: -4.0, y: 0.0, z: 0.0}"
ros2 service call /mav/land std_srvs/srv/Trigger "{}"
```

Position control requires **GUIDED**. `NAV_TAKEOFF` is ignored outside
GUIDED/AUTO, so the takeoff handler switches the mode itself. GUIDED position
setpoints are sent as `MAV_SET_POSITION_TARGET_GLOBAL_INT`.

## 5. MAVLink rules that must not regress

- **type_mask:** never set `POSITION_TARGET_TYPEMASK_X/Y/Z_IGNORE`. ArduPilot
  4.7.3 (`GCS_MAVLink_Copter.cpp`) lumps X|Y|Z into one `pos_ignore` test; ANY
  of those bits makes the handler call `hold_position()` and discard lat/lon.
  This was the root cause of "SLAM GPS does not work". See `_POS_ONLY_MASK`.
- **Frame** is `MAV_FRAME_GLOBAL_RELATIVE_ALT_INT` -> send **relative**
  altitude (current `relative_alt` + climb). Sending MSL (~585 m here) would
  command an absurd altitude. The node tracks `relative_alt` from
  `GLOBAL_POSITION_INT`.

## 6. Frame alignment

- `align_rpy_deg` (default `[0, 180, -90]`) rotates map-frame axes onto NED.
  The drone spawns facing gz `+x` (= east). Getting this wrong makes commanded
  motion go the wrong way.
- `origin_ned` (default `[0,0,0]`) is a coarse map-origin offset; the plugin's
  offset latch makes it largely moot.

## 7. Verification / debugging

- **Injection active:** gz `server_console.log` contains
  `subscribing to external position on /external_position` and
  `external position active; latched physics-external offset (...)`.
- **SLAM pose rate:** `ros2 topic hz /rtabmap_gps/ned` (expect ~7-10 Hz).
- **Odometry quality:** `stereo_odometry` logs quality + std dev (good: < ~0.001 m).
- **Ground truth:** `gz topic -e /world/demo/model/iris_fpv/joint_state`.
  NOTE: `gz topic` buffers when stdout is redirected — use `stdbuf -oL` or run
  in the foreground, else you record 0 lines.
- `AP_GPS_SITL` hardcodes `GPS_OK_FIX_3D` / 15 satellites, so "fix type" is
  never a useful diagnostic; trust the physics topic + `/mav/fix` deltas.
- **rtabmap loop-closure crash** was fixed by a guard in `Rtabmap.cpp`
  (`patches/rtabmap-loop-closure-crash.patch`, applied marker-gated by
  `build2.sh`). If you see
  `Condition (loopIter!=sLoop->getLinks().end()) not met!` the patch is missing.
- `rtabmap.db` persists in the `ros2_data` volume across restarts (a stale map
  can carry over; delete it to start a fresh map).

## 8. Without GPS on real hardware (general)

Same principle: ArduPilot's EKF accepts external position / vision estimates in
place of GPS (MAVLink external-position or vision-pose messages); GUIDED,
Loiter and PosHold then fly on the fused estimate. Here that estimate is the
RTAB-Map SLAM pose, fed to SITL through the patched `ArduPilotPlugin`.