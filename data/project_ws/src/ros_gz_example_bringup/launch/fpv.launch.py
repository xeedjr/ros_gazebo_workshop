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

# FPV quadcopter bringup.
#
# Replaces the diff_drive ground robot with the FPV drone:
#   - model : ros_gz_example_description/models/fpv (xacro: quad body + 4 motors
#             + t265 stereo camera + IMU + altimeter)
#   - world : ros_gz_example_gazebo/worlds/fpv_aruco/fpv_aruco.sdf
#             (1000 unique ArUco-style textured cubes, no collisions,
#              for RTAB-Map odometry/SLAM testing)
#   - bridge: ros_gz_example_bringup/config/ros_gz_fpv_bridge.yaml (SLAM + control)
#   - control: joy -> rc_joy_tx12_node (/rc_input) -> velocity_control_node
#              (/rc_input_corrected) -> fpv_controll (motor speeds)
# The RTAB-Map stereo SLAM pipeline is carried over unchanged from
# diff_drive.launch.py: the FPV publishes the same camera_left/
# camera_right + imu Gazebo topics the diff_drive bot did.
# Nav2 and the stereo disparity node are currently DISABLED (commented
# out) — see the marked blocks below.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction

def generate_launch_description():
    # Configure ROS nodes for launch

    if 'IS_DEBUGGER' in os.environ:
        is_debugger = True
    else:
        is_debugger = False

    if 'IS_SIM' in os.environ:
        is_sim = True
    else:
        is_sim = False

    is_sim = True

    # Setup project paths
    pkg_project_bringup = get_package_share_directory('ros_gz_example_bringup')
    pkg_project_gazebo = get_package_share_directory('ros_gz_example_gazebo')
    pkg_project_description = get_package_share_directory('ros_gz_example_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Load the FPV description (xacro -> URDF) from the "description" package.
    xacro_file = os.path.join(pkg_project_description, 'models', 'fpv', 'model.urdf.xacro')
    robot_description_config = Command(['xacro ', xacro_file])

    if (is_sim == True):
        use_sim_time = True

        # Setup to launch the simulator and Gazebo world
        gz_sim = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': PathJoinSubstitution([
                pkg_project_gazebo,
                'worlds',
                'fpv_aruco',
                'fpv_aruco.sdf'
            ])}.items(),
        )

        # Bridge ROS topics and Gazebo messages (SLAM cameras/IMU + FPV control).
        bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{
                'config_file': os.path.join(pkg_project_bringup, 'config', 'ros_gz_fpv_bridge.yaml'),
                'qos_overrides./tf_static.publisher.durability': 'transient_local',
            }],
            output='screen'
        )

        # Spawn the FPV drone into the world (start a few metres up).
        ignition_spawn_entity = Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=['-string', robot_description_config,
                    '-name', 'fpv',
                    '-allow_renaming', 'true',
                    '-x', '-2.0',
                    '-y', '0',
                    '-z', '3.0'],
        )

        # ---- FPV RC / attitude control stack ----
        # Manual (default): joystick -> rc_joy_tx12 (/rc_input) ->
        #   velocity_control_node (/rc_input_corrected) -> fpv_controll (motor
        #   speeds). velocity_control_node adds velocity/position HOLD (switchB)
        #   on top of the manual pass-through, using the EKF body-frame velocity
        #   /fpv/body_velocity for stabilisation.
        # Autonomous (autonomous:=true): fpv_nav2_bridge reads Nav2 /cmd_vel_nav
        #   and publishes /rc_input_corrected directly (the RC nodes are skipped
        #   so there is a single publisher on that channel).
        joy = Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            condition=UnlessCondition(LaunchConfiguration('autonomous')),
        )

        rc_joy_node = Node(
            package='rc_receiver',
            executable='rc_joy_tx12_node',
            name='rc_joy_tx12_node',
            condition=UnlessCondition(LaunchConfiguration('autonomous')),
        )

        # GUI stand-in for the HW joystick: publishes Joy on /joy (TX12 layout).
        # Disable with virtual_joy:=false when flying from the real stick.
        virtual_joy_node = Node(
            package='rc_receiver',
            executable='rc_virtual_joy_node',
            name='rc_virtual_joy_node',
            condition=IfCondition(LaunchConfiguration('virtual_joy')),
        )

        # Velocity + position hold controller: /rc_input (+ optional /fpv/cmd_vel)
        # -> /rc_input_corrected. MANUAL (switchB off) = RC pass-through; HOLD
        # (switchB on) = relative velocity/position hold using the EKF
        # body-frame velocity (/fpv/body_velocity) for stabilisation.
        velocity_control_node = Node(
            package='fpv_velocity_control',
            executable='velocity_control',
            name='velocity_control_node',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=UnlessCondition(LaunchConfiguration('autonomous')),
        )

        fpv_nav2_bridge = Node(
            package='fpv_nav2_bridge',
            executable='fpv_nav2_bridge',
            name='fpv_nav2_bridge',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('autonomous')),
        )

        fpv_controll = Node(
            package='fpv_controll',
            executable='controll',
            name='fpv_control_node',
            parameters=[{'use_sim_time': use_sim_time}],
        )

        sim_stereo_camera_node = Node(
            package='stereo_camera_package',
            executable='sim_stereo_camera_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        )

    else:
        use_sim_time = False

        usb_camera = Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            output='both',
            arguments=['--ros-args', '--params-file', os.path.join(pkg_project_bringup, 'config', 'camera.yaml')],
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


    # Nav2 is DISABLED (navigation is not used in the current setup).
    # Re-enable by restoring this block plus delayed_nav2_actions /
    # delayed_nav2_lifecycle below and their entries in LaunchDescription.
    # if (is_sim == True):
    #     nav2_config_file = 'nav2_params_sim.yaml'
    # else:
    #     nav2_config_file = 'nav2_params_rpi.yaml'
    # nav2 = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
    #     launch_arguments={'params_file': os.path.join(pkg_project_bringup, 'config', nav2_config_file),
    #                      "map": '',
    #                      'use_sim_time': str(use_sim_time),
    #                      'slam': 'False',
    #                      'use_localization': 'False',
    #                      'use_composition': 'False',
    #                      }.items(),
    # )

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

    # ---- Body-frame velocity stack (forward/right velocity in the air, no GPS) ----
    # Same topic chain in sim (Gazebo IMU/camera/altimeter) and on the real
    # drone (BNO080 + stereo camera + barometer):
    #   IMU -> Madgwick (/imu/data) -> imu_ekf_prep_node (/imu/data_ekf, with
    #   real covariance) -> EKF (fuses IMU + RTAB-Map stereo VO /odom +
    #   altimeter /altimeter_odom) -> /odometry/filtered ->
    #   body_velocity_node -> /fpv/body_velocity
    # (base_link frame: x=forward, y=left (right = -y), z=up).
    # The altimeter is the vertical POSITION authority (the VO z drifts);
    # the VO keeps providing the velocity rates.

    # The Gazebo IMU bridge / Madgwick can publish zero covariance, which
    # robot_localization treats as a "perfect" measurement. This node stamps
    # conservative variances before the EKF.
    imu_ekf_prep_node = Node(
        package='fpv_body_velocity',
        executable='imu_ekf_prep_node',
        name='imu_ekf_prep_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 3D EKF: Madgwick IMU (attitude/rates/acceleration) + RTAB-Map stereo-VO
    # odometry (position + world-frame velocity). publish_tf is off in the
    # config: RTAB-Map already owns the odom -> base_link TF.
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_node',
        output='screen',
        parameters=[os.path.join(pkg_project_bringup, 'config', 'ekf_fpv.yaml'),
                    {'use_sim_time': use_sim_time}],
    )

    # Rotates the fused world-frame velocity into the body frame.
    body_velocity_node = Node(
        package='fpv_body_velocity',
        executable='body_velocity_node',
        name='body_velocity_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Converts /altimeter (ros_gz_interfaces/Altimeter) into a
    # nav_msgs/Odometry (/altimeter_odom) with an offset latched to the EKF
    # frame, so the EKF can use it as the vertical position reference.
    altimeter_ekf_node = Node(
        package='fpv_body_velocity',
        executable='altimeter_ekf_node',
        name='altimeter_ekf_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    stereo_camera_node = Node(
        package='stereo_camera_package',
        executable='stereo_camera_node',
        output='both',
        parameters=[{'use_sim_time': use_sim_time}],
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

    # Disparity node is DISABLED: nothing subscribes to /stereo/disparity
    # (rtabmap stereo_odometry computes disparity internally from the
    # rectified images), so it was pure CPU cost. Re-enable if a disparity
    # consumer is added.
    # stereo_image_proc2 = Node(
    #     package='stereo_image_proc',
    #     executable='disparity_node',
    #     name='disparity_node',
    #     namespace='stereo',
    #     remappings=[
    #         ('left/image_rect', '/stereo/stereo_camera/left/image_rect'),
    #         ('left/camera_info', '/stereo/stereo_camera/left/camera_info'),
    #         ('right/image_rect', '/stereo/stereo_camera/right/image_rect'),
    #         ('right/camera_info', '/stereo/stereo_camera/right/camera_info')
    #     ],
    #     parameters=[
    #         {'queue_size': 5},
    #         {'approximate_sync': False},
    #         {'use_system_default_qos': True}
    #     ]
    # )

    ## ros2 run rtabmap_odom stereo_odometry --params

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


    if (is_debugger == False):
        if (is_sim == True):
            # RTAB-Map pipeline (and RC control) start first so the map frame
            # (map -> odom -> base_link) is established before Nav2 activates
            # (Nav2 is currently disabled; kept for when it is re-enabled).
            # The drone control nodes run at a shorter delay so the pilot can
            # take the sticks before the full SLAM stack is up.
            delayed_control_actions = TimerAction(
                period=10.0,
                actions=[
                    # manual RC input chain (skipped when autonomous:=true)
                    joy,
                    virtual_joy_node,
                    rc_joy_node,
                    velocity_control_node,
                    # autonomous nav -> control bridge (only when autonomous:=true)
                    fpv_nav2_bridge,
                    # attitude/motor controller (always on)
                    fpv_controll,
                    madgwick_filter,
                    # covariance stamping for the EKF (needs /imu/data above)
                    imu_ekf_prep_node,
                ]
            )

            delayed_actions = TimerAction(
                period=30.0,
                actions=[
                    # RTAB-Map pipeline
                    image_proc_rect_left_node,
                    image_proc_rect_right_node,
                    rtabmap_odom_node,
                    rtabmap_slam_node,
                    rtabmap_viz_node,

                    # VO + IMU + altimeter fusion (needs /odom, /imu/data_ekf,
                    # /altimeter) and the body-frame velocity output
                    # /fpv/body_velocity
                    ekf_node,
                    altimeter_ekf_node,
                    body_velocity_node,

                    rviz,
                ]
            )

            # Nav2 is DISABLED (see the commented nav2 include above).
            # Nav2 starts later so its costmaps can find the map frame in TF when
            # the lifecycle manager activates them.
            # delayed_nav2_actions = TimerAction(
            #     period=60.0,
            #     actions=[nav2]
            # )

            # # Nav2 lifecycle transitions (configure + activate) are driven
            # # explicitly as a safety net.
            # nav2_lifecycle_script = os.path.join(
            #     pkg_project_bringup, 'launch', 'activate_nav2_lifecycle.sh')
            # delayed_nav2_lifecycle = TimerAction(
            #     period=70.0,
            #     actions=[
            #         ExecuteProcess(
            #             cmd=['bash', nav2_lifecycle_script],
            #             output='screen',
            #         )
            #     ]
            # )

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

            return LaunchDescription([
                DeclareLaunchArgument('rviz', default_value='true',
                                    description='Open RViz.'),
                DeclareLaunchArgument('auto_play', default_value='true',
                                    description='Automatically resume/play the simulator on startup.'),
                DeclareLaunchArgument('autonomous', default_value='false',
                                     description='true: drive the drone from Nav2 /cmd_vel_nav (fpv_nav2_bridge); '
                                                 'false (default): manual RC via joystick + velocity_control_node '
                                                 '(MANUAL pass-through / HOLD velocity+position).'),
                DeclareLaunchArgument('virtual_joy', default_value='true',
                                     description='Open the GUI virtual joystick (rc_virtual_joy_node) that publishes '
                                                'Joy on /joy. Set false when using the real HW stick.'),
                gz_sim,
                bridge,
                ignition_spawn_entity,
                robot_state_publisher,
                sim_stereo_camera_node,

                gz_auto_play,
                delayed_control_actions,
                delayed_actions,
            ])
        else:
            # Real IMU driver (CircuitPython BNO08X) -> /bno080/imu
            bno080_node = Node(
                package='bno080',
                executable='bno080_node',
                name='bno080_node',
                output='screen',
            )

            delayed_actions = TimerAction(
                period=5.0,
                actions=[
                    image_proc_rect_left_node,
                    image_proc_rect_right_node,
                    # stereo_image_proc2,  # disabled (see above)
                ]
            )

            return LaunchDescription([
                DeclareLaunchArgument('rviz', default_value='true',
                                    description='Open RViz.'),
                robot_state_publisher,

                stereo_camera_node,

                # Body-frame velocity stack (no GPS), same as the sim branch:
                # BNO080 -> Madgwick -> covariance prep -> EKF (+ RTAB-Map VO)
                # -> /fpv/body_velocity
                bno080_node,
                madgwick_filter,
                imu_ekf_prep_node,

                delayed_actions,

                rtabmap_odom_node,
                rtabmap_slam_node,
                rtabmap_viz_node,

                # Vertical position reference; idles without a baro driver
                # publishing /altimeter (the EKF then runs on IMU + VO rates)
                ekf_node,
                altimeter_ekf_node,
                body_velocity_node,

                rviz,
            ])
    else:
        return LaunchDescription([
                DeclareLaunchArgument('rviz', default_value='true',
                                    description='Open RViz.'),
                # debuging tools
                rviz
            ])
