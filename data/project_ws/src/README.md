# ros_gz_project_template
A template project integrating ROS 2 and Gazebo simulator.

## Included packages

* `ros_gz_example_description` - holds the sdf description of the simulated system and any other assets.

* `ros_gz_example_gazebo` - holds gazebo specific code and configurations. Namely this is where systems end up.

* `ros_gz_example_application` - holds ros2 specific code and configurations.

* `ros_gz_example_bringup` - holds launch files and high level utilities.

## FPV stabilization modes

The drone is piloted through a single RC control channel. The chain (same in
simulation and on the real drone) is:

```
/joystick (Joy) ── rc_joy_tx12_node ──> /rc_input
                                          │
      velocity_control_node ──> /rc_input_corrected ──> fpv_controll
      (MANUAL / HOLD select)        (UInt16MultiArray       (rate + angle
      (+ optional /fpv/cmd_vel)       [roll,pitch,yaw,thr])    + altitude PIDs)
                                                                          │
                                                    fpv/gazebo/command/motor_speed
```

Two layers do the stabilising:

1. **Attitude stabilizer (always on)** — `fpv_controll`. A rate inner loop on
   the IMU angular velocity, an angle outer loop on the Madgwick attitude
   (self-levels to the commanded roll/pitch angle), and a vertical PID that
   holds hover altitude from the altimeter. This base "angle mode" stabilizer
   runs in every mode.
2. **Mode select + velocity/position hold** — `velocity_control_node`. Sits
   between the sticks and the attitude stabilizer, selects the flight mode
   below, and adds velocity/position correction on top of the manual feel.

### Flight modes

| Mode | Trigger | Behaviour |
|---|---|---|
| **MANUAL** | switch B off (default) | Direct stick pass-through. The attitude stabilizer self-levels to the stick angle; the pilot holds position and speed. Classic FPV angle control. |
| **HOLD** | switch B on, and the drone is *hold-ready* | Relative velocity + position hold. Sticks (or a `Twist` on `/fpv/cmd_vel`) set a target velocity in the gravity-level plane tied to the drone's yaw; a velocity-PI correction drives the measured EKF body velocity to that target. **Centred = hover.** Throttle centred = altitude hold. |
| **HOLD_STALE** | in HOLD, feedback goes stale | Safety fallback: reverts to MANUAL pass-through (drone stays level) and re-arms automatically when the feedback is fresh again. |
| **AUTONOMOUS** | launch arg `autonomous:=true` | Nav2 `/cmd_vel_nav` drives the drone through `fpv_nav2_bridge` (hover altitude, 2-D navigation); the RC nodes are skipped so there is a single publisher on `/rc_input_corrected`. |

### How a mode is enabled

**HOLD / MANUAL — TX12 switch B.** The mode is selected by switch B on the
Radiomaster TX12 (`data[5]` of `/rc_input`, debounced 200 ms):

- switch B **off** → MANUAL
- switch B **on** → HOLD, *provided* the three feedback topics
  (`/fpv/body_velocity`, `/odometry/filtered`, `/imu/data`) have all been fresh
  for ≥ 2 s ("hold-ready"). If not ready it stays MANUAL and logs
  `HOLD requested but not ready`.

In simulation the **GUI virtual joystick** (`rc_virtual_joy_node`, launched by
default with `virtual_joy:=true`) has a "Switch B" checkbox that does the same
thing; set `virtual_joy:=false` when flying from the real TX12 stick. Virtual
stick keyboard shortcuts: Up/Down = throttle, Left/Right = yaw, W/S = pitch,
A/D = roll.

**Autonomous — launch argument.**

```bash
ros2 launch ros_gz_example_bringup fpv.launch.py autonomous:=true
```

**Live tuning (no restart).** The velocity/hold gains are re-read every control
cycle (20 Hz), so they can be tuned per airframe/world while flying:

```bash
ros2 param set /velocity_control_node kp_v 8.0        # deg per m/s
ros2 param set /velocity_control_node corr_max_deg 15 # velocity correction limit
ros2 param set /velocity_control_node vmax_horizontal 2.0
# full list: ros2 param list /velocity_control_node
```

### Stabilization feedback (the sensor stack)

HOLD stabilises against the **EKF body-frame velocity** — no GPS:

```
IMU ─ Madgwick (/imu/data) ─ imu_ekf_prep_node (/imu/data_ekf, real covariance)
RTAB-Map stereo VO (/odom) ┐
altimeter (/altimeter_odom) ┴─ EKF (robot_localization) ─> /odometry/filtered
                                                                  │
                                            body_velocity_node ──> /fpv/body_velocity
                                            (base_link: x=forward, y=left/right=-y, z=up)
```

- **Horizontal:** the EKF fuses the IMU with the RTAB-Map stereo visual-odometry
  rates; `body_velocity_node` rotates the fused world-frame velocity into the
  body frame.
- **Vertical position:** the altimeter is the vertical authority (the VO z
  drifts); the VO supplies the rates.
- **Attitude plane:** the gravity-referenced Madgwick attitude defines the
  command plane so forward/right commands carry no vertical component from
  body tilt.

### Observing the mode

- `/fpv/flight_status` (`std_msgs/String`) — current mode: `MANUAL`, `HOLD`, or
  `HOLD_STALE`.
- `/fpv/vel_pid/{x,y,z}` (`Float64MultiArray`) — `[setpoint, measured, output]`
  traces for forward / lateral / vertical.
- `/rc_input`, `/rc_input_corrected` — the raw and the corrected RC channels
  (`[roll, pitch, yaw, thr]`).

### Related packages

| Package | Role |
|---|---|
| `rc_receiver` | Joystick / TX12 / GUI virtual-joy → `/rc_input` |
| `fpv_velocity_control` | Mode select + MANUAL/HOLD + velocity & position hold |
| `fpv_controll` | Attitude/motor stabilizer (rate + angle + altitude PIDs) |
| `fpv_body_velocity` | EKF prep + body-frame velocity + altimeter→odom |
| `fpv_nav2_bridge` | Nav2 `/cmd_vel_nav` → RC channel (autonomous mode) |

## Install

For using the template with Gazebo Fortress switch to the `fortress` branch of this repository, otherwise use the default branch `main` for Gazebo Harmonic onwards.

### Requirements

1. Choose a ROS and Gazebo combination https://gazebosim.org/docs/latest/ros_installation
   Note: If you're using a specific and unsupported Gazebo version with ROS 2, you might need to set the `GZ_VERSION` environment variable, for example:

    ```bash
    export GZ_VERSION=fortress
    ```

1. Install necessary tools

    ```bash
    sudo apt install python3-vcstool python3-colcon-common-extensions git wget
    ```

### Use as template
Directly `Use this template` and create your project repository on Github.

Or start by creating a workspace and cloning the template repository:

   ```bash
   mkdir -p ~/template_ws/src
   cd ~/template_ws/src
   wget https://raw.githubusercontent.com/gazebosim/ros_gz_project_template/main/template_workspace.yaml
   vcs import < template_workspace.yaml
   ```

## Usage

1. Install dependencies

    ```bash
    cd ~/template_ws
    source /opt/ros/<ROS_DISTRO>/setup.bash
    sudo rosdep init
    rosdep update
    rosdep install --from-paths src --ignore-src -r -i -y --rosdistro <ROS_DISTRO>
    ```

1. Build the project

    ```bash
    colcon build --cmake-args -DBUILD_TESTING=ON
    ```

1. Source the workspace

    ```bash
    . ~/template_ws/install/setup.sh
    ```

1. Launch the simulation

    ```bash
    ros2 launch ros_gz_example_bringup diff_drive.launch.py
    ```

For a more detailed guide on using this template see [documentation](https://gazebosim.org/docs/latest/ros_gz_project_template_guide).
