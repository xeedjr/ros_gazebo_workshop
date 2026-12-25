# Getting the `iris_fpv` Drone Flying — Quick Guide

Step-by-step to bring the quadcopter airborne and hovering in the ROS 2 + Gazebo +
ArduPilot SITL simulation. For the underlying debugging history and the fixes that made
this work, see `SIM_HOVER_WORKLOG.md`.

**Verified working (2026-12-25):** the drone takes off and holds a stable ~1.0 m hover.

---

## 0. Rules & prerequisites

- Work from the host project root: `/home/bogdan/docker/ros_gazebo_ardupilot`.
- **One simulation instance at a time** (see `data/project_ws/AGENTS.md`). Observe a running
  stack via logs — do not start a second one.
- The `ros2` commands below run **inside the container** (the host has no ROS 2).

---

## 1. Start the simulation

```bash
cd /home/bogdan/docker/ros_gazebo_ardupilot
./start_sim.sh
```

- Runs attached and streams the build + launch output. Leave it running.
- First start takes a few minutes (apt/rosdep, incremental `colcon build`, then Gazebo +
  SITL + RTAB-Map + `mavlink_cmd_node` come up).
- **Ready when** the log shows `ArduPilot ready to fly` and `mavlink_cmd_node` heartbeat
  lines. Follow with:
  ```bash
  docker compose -f compose.sim.yaml logs -f ros2_gazebo
  ```

## 2. Open a ROS shell in the container

```bash
docker exec -it ros_gazebo_ardupilot-ros2_gazebo-1 bash
source /opt/ros/jazzy/setup.bash
source /root/data/project_ws/install/setup.sh
export ROS_DOMAIN_ID=0
```

## 3. Arm

```bash
ros2 service call /mav/arm std_srvs/srv/SetBool "{data: true}"
```

- Expect `success=True`, and `Arming motors` in the node log.
- The node sends the magic force-arm bit (param2 = 21196), which bypasses the
  throttle-neutral pre-arm check — so this arms reliably with the GCS RC override.

## 4. Take off (climbs and hovers)

```bash
ros2 topic pub --once /mav/takeoff std_msgs/msg/Float32 "{data: 1.0}"
```

- `1.0` is the target altitude in metres above home — change as needed.
- The node switches to **GUIDED** first, because `NAV_TAKEOFF` is only executed from
  GUIDED/AUTO (it is ignored in LOITER). The drone then climbs and holds altitude + position.
- If the node log does **not** show `takeoff to 1.0 m above home (switched to GUIDED)`,
  re-run the command — `ros2 topic pub --once` can occasionally drop the first message.

## 5. Confirm the hover

- Node log: `heartbeat: armed=True mode=4` (mode 4 = GUIDED).
- Position: `ros2 topic echo /mav/fix` → `relative_alt` ≈ 1.0.
- Physics (optional ground truth):
  ```bash
  gz topic -e -t /world/demo/model/iris_fpv/joint_state
  ```
  model `pose.position.z` ≈ 1.19 (0.195 on the ground), rotor joints counter-rotating.

## 6. Land

```bash
ros2 service call /mav/land std_srvs/srv/Trigger {}
```

- Sends `NAV_LAND` at the current position; the drone descends and disarms on touchdown.
- To disarm immediately instead: `ros2 service call /mav/arm std_srvs/srv/SetBool "{data: false}"`.

---

## Other useful commands

```bash
# Set a flight mode by name (LOITER, GUIDED, ALT_HOLD, AUTO, RTL, LAND, ...)
ros2 topic pub --once /mav/mode std_msgs/msg/String "{data: LOITER}"

# Move in GUIDED (Vector3 offset)
ros2 topic pub --once /mav/move std_msgs/msg/Vector3 "{x: 1.0, y: 0.0, z: 0.0}"
```

---

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Arm rejected: `Throttle (RC3) is not neutral` | Should not happen (magic-arm). If it does, the running node predates the fix — rebuild `fpv_ardupilot` and restart. |
| Takeoff accepted but no climb | Confirm the mode went to GUIDED (the node sets it). Check rotors spin up. |
| Motors/rotors frozen, takeoff ignored | Known wedged state after repeated arm/takeoff/land cycles. Fix: `docker compose -f compose.sim.yaml down && ./start_sim.sh`. |
| `stereo_odometry` / RTAB-Map registration warnings | Cosmetic. Visual SLAM has no parallax while hovering stationary; it is **not** in the control loop (`rtabmap_gps` off). Flight uses GPS + physics. |
| `ros2` commands see no topics/services | Ensure the ROS shell sources both setup files and `ROS_DOMAIN_ID=0`, and the stack is fully up. |

---

## Notes

- SITL ports: SERIAL0 = `5760` (used by `mavlink_cmd_node`), `5762`/`5763` for extra GCS /
  diagnostics; JSON FDM `127.0.0.1:9002`; interlock `9005`.
- Home position: `-35.363262, 149.165237`, alt `584 m`.
- Source edits under `data/` only take effect after a `colcon build` (the launch reads the
  **install** space); `./start_sim.sh` rebuilds on start.