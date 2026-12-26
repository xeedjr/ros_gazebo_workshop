# Copyright 2022 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# ArduPilot SITL FPV quadcopter bringup (Phase 1 of the integration plan).
#
#   - model : ros_gz_example_description/models/iris_fpv (xacro: iris geometry
#             + t265 stereo camera + IMU + ArduPilotPlugin config; the IMU has
#             no explicit <topic> so the plugin's scoped subscription works)
#   - world : ros_gz_example_gazebo/worlds/ardupilot.sdf (Adelaide spherical
#             origin == SITL home; ground plane + cube_grid, no fuel depot)
#   - bridge: ros_gz_example_bringup/config/ros_gz_ardupilot_bridge.yaml
#   - flight control: ArduPilot SITL (ArduCopter Copter-4.7.3, JSON FDM over
#             the vendored ArduPilotPlugin) started via sim_vehicle.py
#             (-f gazebo-iris --model JSON --no-mavproxy). mavlink_cmd_node is
#             the single TCP 5760 client (arm/land/takeoff/mode services +
#             /joy -> RC_CHANNELS_OVERRIDE). MAVProxy is NOT in the image; use
#             mavlink_node:=false + a manually installed mavproxy for manual GC.
#   - SLAM: the RTAB-Map stereo pipeline is carried over unchanged (same
#             camera topics as the fpv launch). The RC/attitude/motor control
#             stack (rc_joy_tx12, auto_control, fpv_controll, EKF chain) is
#             retired - ArduPilot flies the quad now.
#
# Phase 2 (RTAB-Map -> SITL GPS): launch with rtabmap_gps:=true to also start
# rtabmap_gps_node (bridges the home-relative NED pose to the plugin's
# external-position input; requires the Phase-2 plugin patch).
#
# Phase 3 (Nav2 autonomous navigation): on by default (nav2:=true). Starts the
# Nav2 stack (Navfn planner + Omni MPPI controller + behavior tree) consuming
# RTAB-Map's /map occupancy grid, and nav_goal_node. mavlink_cmd_node bridges
# Nav2's /cmd_vel_smoothed to ArduPilot GUIDED velocity setpoints. Fly with:
#   ros2 topic pub --once /nav/goal geometry_msgs/msg/PoseStamped \
#     "{header: {frame_id: map}, pose: {position: {x: 3.0, y: 1.0, z: 2.0}}}"
# (z = altitude AGL; the node arms, climbs, navigates, then holds in LOITER).

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Setup project paths
    pkg_project_bringup = get_package_share_directory('ros_gz_example_bringup')
    pkg_project_gazebo = get_package_share_directory('ros_gz_example_gazebo')
    pkg_project_description = get_package_share_directory('ros_gz_example_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_ardupilot_gazebo = get_package_share_directory('ardupilot_gazebo')

    # The vendored ArduPilotPlugin .so is installed to <prefix>/lib/ardupilot_gazebo
    # (see ardupilot_gazebo/CMakeLists.txt). gz-sim8 only searches
    # GZ_SIM_SYSTEM_PLUGIN_PATH (the .sh hook's GZ_SIM_PLUGIN_PATH is NOT read),
    # so it must be set explicitly here.
    gz_install_prefix = os.path.dirname(os.path.dirname(pkg_ardupilot_gazebo))
    plugin_path = os.path.join(gz_install_prefix, 'lib', 'ardupilot_gazebo')
    models_path = os.path.join(pkg_ardupilot_gazebo, 'models')

    gz_env = [
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH',
            plugin_path + os.pathsep + os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
            models_path + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        SetEnvironmentVariable('SDF_PATH',
            models_path + os.pathsep + os.environ.get('SDF_PATH', '')),
    ]

    # Load the iris_fpv description (xacro -> URDF). use_external_position is
    # forwarded from the rtabmap_gps launch argument (Phase 2 plugin patch).
    xacro_file = os.path.join(pkg_project_description, 'models', 'iris_fpv', 'model.urdf.xacro')
    robot_description_config = Command([
        'xacro ', xacro_file,
        ' use_external_position:=', LaunchConfiguration('rtabmap_gps'),
    ])

    use_sim_time = True

    # Setup to launch the simulator and Gazebo world
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': PathJoinSubstitution([
            pkg_project_gazebo,
            'worlds',
            'ardupilot.sdf'
        ])}.items(),
    )

    # Bridge ROS topics and Gazebo messages (SLAM cameras/IMU + Phase-2 GPS).
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(pkg_project_bringup, 'config', 'ros_gz_ardupilot_bridge.yaml'),
            'qos_overrides./tf_static.publisher.durability': 'transient_local',
        }],
        output='screen'
    )

    # Spawn the FPV quad (iris geometry, low drop so it settles on the ground
    # before SITL starts; yaw 0 faces the cube_grid panel at the origin).
    ignition_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-string', robot_description_config,
                '-name', 'iris_fpv',
                '-allow_renaming', 'true',
                '-x', '-2.0',
                '-y', '0',
                '-z', '0.25'],
    )

    # ---- ArduPilot SITL ----
    # sim_vehicle.py resolves the binary relative to the ArduPilot checkout
    # (root_dir), so cwd=/root/ardupilot. No --map / --console; --no-mavproxy
    # keeps mavlink_cmd_node as the single TCP 5760 client. gazebo-iris is an
    # external frame (SITL does not launch its own simulator) with the JSON
    # FDM model (state JSON <-> servo packets via the ArduPilotPlugin).
    sitl = ExecuteProcess(
        cmd=['python3', '/root/ardupilot/Tools/autotest/sim_vehicle.py',
             '-v', 'ArduCopter', '-f', 'gazebo-iris',
             '--model', 'JSON', '--no-mavproxy'],
        cwd='/root/ardupilot',
        output='screen',
    )

    # MAVLink command bridge: /mav/arm, /mav/land services, /mav/mode,
    # /mav/takeoff topics, /mav/fix (GLOBAL_POSITION_INT), /joy -> RC override.
    # Disable (mavlink_node:=false) to free TCP 5760 for MAVProxy.
    mavlink_cmd = Node(
        package='fpv_ardupilot',
        executable='mavlink_cmd_node',
        name='mavlink_cmd_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('mavlink_node')),
    )

    # Phase 2: publishes the home-relative NED pose from the RTAB-Map TF
    # (map -> base_link) on /rtabmap_gps/ned -> bridged to the plugin's
    # /external_position. Needs the Phase-2 plugin patch + rtabmap_gps:=true.
    rtabmap_gps = Node(
        package='fpv_ardupilot',
        executable='rtabmap_gps_node',
        name='rtabmap_gps_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rtabmap_gps')),
    )

    # ---- Nav2 3-D navigation (Phase 3) ----
    # Started after RTAB-Map (t=60s) so the map -> odom -> base_link TF tree and
    # the /map occupancy grid exist first. The global costmap's static layer
    # subscribes to /map (QoS RELIABLE + TRANSIENT_LOCAL); no map_server is used.
    # MPPI runs the Omni (holonomic) motion model; velocity_smoother publishes
    # /cmd_vel_smoothed, which mavlink_cmd_node bridges to ArduPilot GUIDED
    # SET_POSITION_TARGET_LOCAL_NED (BODY_NED velocity) setpoints. nav_goal_node
    # turns a single /nav/goal pose into a full arm -> takeoff -> NavigateToPose
    # -> hold/land sequence. Disable everything with nav2:=false.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={
            'params_file': os.path.join(pkg_project_bringup, 'config', 'nav2_params_fpv.yaml'),
            # No static map: the global costmap consumes the occupancy grid that
            # RTAB-Map publishes on /map.
            'map': '',
            'use_sim_time': str(use_sim_time),
            'slam': 'False',
            # Disable Nav2's AMCL and the static map_server: RTAB-Map provides
            # localization via its map -> odom -> base_link TF tree and /odom.
            'use_localization': 'False',
            'use_composition': 'False',
        }.items(),
        condition=IfCondition(LaunchConfiguration('nav2')),
    )

    # nav2's lifecycle_manager (autostart) hardcodes collision_monitor and stalls
    # on it, so the lifecycle transitions are driven explicitly (same safety net
    # as the diff-drive stack). The script is node-name based and robot-agnostic.
    nav2_lifecycle_script = os.path.join(
        pkg_project_bringup, 'launch', 'activate_nav2_lifecycle.sh')
    nav2_lifecycle = ExecuteProcess(
        cmd=['bash', nav2_lifecycle_script],
        output='screen',
        condition=IfCondition(LaunchConfiguration('nav2')),
    )

    # Goal orchestrator: /nav/goal (PoseStamped, frame map) -> arm -> takeoff to
    # the goal altitude -> GUIDED -> Nav2 NavigateToPose -> LOITER hold (or land).
    nav_goal = Node(
        package='fpv_ardupilot',
        executable='nav_goal_node',
        name='nav_goal_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('nav2')),
    )

    # ---- SLAM stack (unchanged from the fpv bringup) ----
    # GUI stand-in for the HW joystick: publishes Joy on /joy. Disable with
    # virtual_joy:=false when flying from the real stick.
    joy = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        condition=IfCondition(LaunchConfiguration('virtual_joy')),
    )

    virtual_joy_node = Node(
        package='rc_receiver',
        executable='rc_virtual_joy_node',
        name='rc_virtual_joy_node',
        condition=IfCondition(LaunchConfiguration('virtual_joy')),
    )

    sim_stereo_camera_node = Node(
        package='stereo_camera_package',
        executable='sim_stereo_camera_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    madgwick_filter = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter',
        output='both',
        parameters=[os.path.join(pkg_project_bringup, 'config', 'imu_filter.yaml'),
                    {'use_sim_time': use_sim_time}],
        remappings=[('/imu/data_raw', '/bno080/imu'),
                    ('/imu/mag', '/bno080/mag')]
    )

    # Takes the description and joint angles as inputs and publishes the 3D poses of the robot links
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[{'use_sim_time': use_sim_time},
                    {'robot_description': ParameterValue(robot_description_config, value_type=str)}],
    )

    # Visualize in RViz
    rviz = Node(
       package='rviz2',
       executable='rviz2',
       arguments=['-d', os.path.join(pkg_project_bringup, 'config', 'fpv.rviz')],
       parameters=[{'use_sim_time': use_sim_time}],
       condition=IfCondition(LaunchConfiguration('rviz'))
    )

    image_proc_rect_left_node = Node(
        package='image_proc',
        executable='rectify_node',
        name='rectify_node_rect',
        namespace='stereo/stereo_camera/left',
        output='screen',
        remappings=[
            ('image', '/stereo/stereo_camera/left/image_raw'),
            ('camera_info', '/stereo/stereo_camera/left/camera_info'),
            ('image_rect', '/stereo/stereo_camera/left/image_rect')
        ]
    )

    image_proc_rect_right_node = Node(
        package='image_proc',
        executable='rectify_node',
        name='rectify_node_rect',
        namespace='stereo/stereo_camera/right',
        output='screen',
        remappings=[
            ('image', '/stereo/stereo_camera/right/image_raw'),
            ('camera_info', '/stereo/stereo_camera/right/camera_info'),
            ('image_rect', '/stereo/stereo_camera/right/image_rect')
        ]
    )

    parameters_odom=[{
          'frame_id':'base_link',
          'subscribe_stereo':True,
          'subscribe_odom_info':True,
          'subscribe_imu':True,
          'wait_imu_to_init':False,
          'use_sim_time':use_sim_time,
           'always_check_imu_tf': False,
            'Rtabmap/ImagesAlreadyRectified':"true",
            'Rtabmap/Odom/Strategy': 0,
             'ORB/Gpu': 'true',
             'publish_tf':True}]

    parameters_slam=[{
          'frame_id':'base_link',
          'odom_frame_id':'odom',
          'subscribe_stereo':True,
          'subscribe_odom_info':True,
          'wait_imu_to_init':False,
          'use_sim_time':use_sim_time,
           'always_check_imu_tf': False,
          #  'Grid/MaxObstacleHeight': "0.35",
            'Grid/CellSize': "0.05",
             'ORB/Gpu': 'true',

             'RGBD/ProximityPathFilteringRadius': '2.0',
             'Vis/PnPVarianceMedianRatio': '2',
             'RGBD/OptimizeMaxErrorRepairRadius': '5.0',
             'Rtabmap/MaxRetrieved': '5',

             'publish_tf':True}]

    remappings=[
          ('left/image_rect', '/stereo/stereo_camera/left/image_rect'),
          ('left/camera_info', '/stereo/stereo_camera/left/camera_info'),
          ('right/image_rect', '/stereo/stereo_camera/right/image_rect'),
          ('right/camera_info', '/stereo/stereo_camera/right/camera_info'),
          ('imu', '/imu/data')]

    # Visual odometry
    rtabmap_odom_node =   Node(
            package='rtabmap_odom', executable='stereo_odometry', output='screen',
            parameters=parameters_odom,
            remappings=remappings)

    rtabmap_slam_node = Node(
            package='rtabmap_slam', executable='rtabmap', output='screen',
            parameters=parameters_slam,
            remappings=remappings,
            arguments=['-d'])

    # rtabmap_viz only displays the map; it must not publish the map -> odom TF
    # (rtabmap_slam already does), otherwise two nodes would publish the same frame.
    rtabmap_viz_node = Node(
            package='rtabmap_viz', executable='rtabmap_viz', output='screen',
            parameters=parameters_slam + [{'publish_tf': False}],
            remappings=remappings)

    # Automatically resume (play) the simulator on startup.
    gz_auto_play_script = '''
import sys, time
for _p in ("/opt/ros/jazzy/opt/gz_transport_vendor/lib/python",
           "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python"):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import gz.transport as t
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.boolean_pb2 import Boolean
node = t.Node()
wc = WorldControl()
wc.pause = False
def find_control():
    for s in node.service_list():
        if s.startswith("/world/") and s.endswith("/control"):
            return s
    return None
done = False
for _ in range(30):
    svc = find_control()
    if svc:
        try:
            ok, _ = node.request(svc, wc, WorldControl, Boolean, 2000)
            if ok:
                print("Gazebo auto_play: simulation resumed via " + svc)
                done = True
                break
        except Exception:
            pass
    time.sleep(1)
print("Gazebo auto_play: done" if done else "Gazebo auto_play: could not resume simulation")
'''
    gz_auto_play = TimerAction(
        period=10.0,
        actions=[ExecuteProcess(
            cmd=['python3', '-c', gz_auto_play_script],
            output='screen',
            condition=IfCondition(LaunchConfiguration('auto_play')),
        )],
    )

    # Control group (t=10s): SITL + MAVLink bridge + joystick + Madgwick.
    # SITL boots fast (binary prebuilt in the image); mavlink_cmd_node retries
    # the TCP connection until it is up.
    delayed_control_actions = TimerAction(
        period=10.0,
        actions=[
            sitl,
            mavlink_cmd,
            joy,
            virtual_joy_node,
            madgwick_filter,
        ]
    )

    # RTAB-Map pipeline (t=30s) so the map frame (map -> odom -> base_link) is
    # established before anything consumes it (Phase-2 GPS injection, RViz).
    delayed_actions = TimerAction(
        period=30.0,
        actions=[
            image_proc_rect_left_node,
            image_proc_rect_right_node,
            rtabmap_odom_node,
            rtabmap_slam_node,
            rtabmap_viz_node,
            rtabmap_gps,
            rviz,
        ]
    )

    # Nav2 stack (t=60s) so RTAB-Map's map frame + /map grid are up first.
    delayed_nav2_actions = TimerAction(
        period=60.0,
        actions=[nav2, nav_goal],
    )
    # Lifecycle activation (t=75s): drive the Nav2 node transitions explicitly
    # (the lifecycle_manager autostart stalls on collision_monitor).
    delayed_nav2_lifecycle = TimerAction(
        period=75.0,
        actions=[nav2_lifecycle],
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                            description='Open RViz.'),
        DeclareLaunchArgument('auto_play', default_value='true',
                            description='Automatically resume/play the simulator on startup.'),
        DeclareLaunchArgument('virtual_joy', default_value='true',
                            description='Open the GUI virtual joystick (rc_virtual_joy_node) that publishes '
                                        'Joy on /joy. Set false when using the real HW stick.'),
        DeclareLaunchArgument('mavlink_node', default_value='true',
                            description='Start mavlink_cmd_node (single TCP 5760 client). '
                                        'Set false to use MAVProxy manually instead.'),
        DeclareLaunchArgument('rtabmap_gps', default_value='false',
                            description='Phase 2: start rtabmap_gps_node and enable the plugin '
                                        'external-position input (use_external_position:=true).'),
        DeclareLaunchArgument('nav2', default_value='true',
                            description='Phase 3: start the Nav2 3-D navigation stack (planner + Omni '
                                        'MPPI controller consuming RTAB-Map /map) plus nav_goal_node. '
                                        'Publish a PoseStamped on /nav/goal (frame map) for autonomous '
                                        'arm -> takeoff -> navigate -> hold. Set false to disable.'),
        *gz_env,
        gz_sim,
        bridge,
        ignition_spawn_entity,
        robot_state_publisher,
        sim_stereo_camera_node,

        gz_auto_play,
        delayed_control_actions,
        delayed_actions,
        delayed_nav2_actions,
        delayed_nav2_lifecycle,
    ])