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

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch_ros.actions import Node, SetParameter, SetRemap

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

    # Load the SDF file from "description" package
    # sdf_file  =  os.path.join(pkg_project_description, 'models', 'diff_drive_urdf', 'model.urdf.xacro')
    # with open(sdf_file, 'r') as infp:
    #     robot_desc = infp.read()

    xacro_file = os.path.join(pkg_project_description, 'models', 'diff_drive_urdf', 'model.urdf.xacro')
    # robot_description_config = xacro.process_file(xacro_file).toxml()
    robot_description_config = Command(['xacro ', xacro_file, ' sim_mode:=', str(is_sim)])

    if (is_sim == True):
        use_sim_time = True

        # Setup to launch the simulator and Gazebo world
        gz_sim = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': PathJoinSubstitution([
                pkg_project_gazebo,
                'worlds',
                'diff_drive.sdf'
            ])}.items(),
        )
    
        # Bridge ROS topics and Gazebo messages for establishing communication
        bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{
                'config_file': os.path.join(pkg_project_bringup, 'config', 'ros_gz_example_bridge.yaml'),
                'qos_overrides./tf_static.publisher.durability': 'transient_local',
            }],
            remappings=[
                ('/diff_drive/cmd_vel', '/cmd_vel_nav'),
            ],
            output='screen'
        )

        # image_bridge = Node(
        #     package='ros_gz_image',
        #     executable='image_bridge',
        #     arguments=[
        #         '/camera_left',
        #         '/camera_right'
        #     ],
        #     output='screen'
        # )

        ignition_spawn_entity = Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=['-string', robot_description_config,
                    '-name', 'diff_drive',
                    '-allow_renaming', 'true',
                    '-x', '-1',
                    '-y', '0',
                    '-z', '0.0'],

            )

        sim_stereo_camera_node = Node(
            package='stereo_camera_package',
            executable='sim_stereo_camera_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        )

    else:
        use_sim_time = False

        # Visualize in RViz
        usb_camera = Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            output='both',
            arguments=['--ros-args', '--params-file', os.path.join(pkg_project_bringup, 'config', 'camera.yaml')],
        )
        # usb_camera = IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('usb_cam'), 'launch', 'camera.launch.py')),
        #     launch_arguments={'params_file': os.path.join(pkg_project_bringup, 'config', 'camera.yaml')
        #                 }.items(),
        # )

        robot_controllers = os.path.join(pkg_project_bringup, 'config', 'diff_drive_controller_velocity.yaml')
        control_node = Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[robot_controllers],
            output="both",
            remappings=[
                ("~/robot_description", "/robot_description"),
            ],
            arguments=['--ros-args', '--log-level', 'info']
        )

        bno080_node = Node(
            package='bno080',
            executable='bno080_node',
            name='bno080_node',
            output='both',
            )
            
        compress_node = Node(
            package='camera_process2',
            executable='compress_node',
            name='compress_node',
            output='both',
            )

        rplidar = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('rplidar_ros'), 'launch', 'rplidar_a1_launch.py')),
            launch_arguments={'serial_port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_209c999d04e6ed11a087dca80b2af5ab-if00-port0',
                                'serial_baudrate': '460800',
                                'frame_id': 'lidar_link'
                          }.items(),
        )


    # Takes the description and joint angles as inputs and publishes the 3D poses of the robot links
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[{'use_sim_time': use_sim_time}, {'robot_description': robot_description_config}],
    )

    # Visualize in RViz
    rviz = Node(
       package='rviz2',
       executable='rviz2',
       arguments=['-d', os.path.join(pkg_project_bringup, 'config', 'diff_drive.rviz')],
       parameters=[{'use_sim_time': use_sim_time}],
       condition=IfCondition(LaunchConfiguration('rviz'))
    )


    if (is_sim == True):
        nav2_config_file = 'nav2_params_sim.yaml'
    else:
        nav2_config_file = 'nav2_params_rpi.yaml'
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={'params_file': os.path.join(pkg_project_bringup, 'config', nav2_config_file),
                        # No static map: the global costmap consumes the occupancy grid
                        # that RTAB-Map publishes on /map.
                        "map": '',
                        'use_sim_time': str(use_sim_time),
                        'slam': 'False',
                        # Disable Nav2's AMCL (which would subscribe to the simulated
                        # /scan topic) and the static map_server. RTAB-Map provides
                        # localization via its map -> odom -> base_link TF tree and /odom.
                        'use_localization': 'False',
                        'use_composition': 'False',
                        }.items(),
    )
    # joy = Node(
    #     package='joy',
    #     executable='joy_node',
    #     parameters=[os.path.join(pkg_project_bringup, 'config', 'joy-params.yaml')],
    #     output='screen'
    # )

    # joy_teleop = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('teleop_twist_joy'), 'launch', 'teleop-launch.py')),
    #     launch_arguments={'config_filepath': os.path.join(pkg_project_bringup, 'config', 'ps3.config.yaml'),
    #                         "joy_vel": '/diff_drive_base_controller/cmd_vel_unstamped'}.items(),
    # )



    # joy = Node(
    #     package='teleop_twist_joy',
    #     executable='teleop_twist_joy_node',
    #     parameters=[os.path.join(pkg_project_bringup, 'config', 'ps3.config.yaml')],
    #     output='screen'
    # )

    my_node = Node(
        package='my_package',
        executable='my_node',
        output='both',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    map_process_node = Node(
        package='map_process',
        executable='my_node',
        output='both',
    )

    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_base_controller"],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    joint_broad_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # imu_broad_spawner = Node(
    #     package="controller_manager",
    #     executable="spawner",
    #     arguments=["imu_sensor_broadcaster"],
    #     parameters=[{'use_sim_time': use_sim_time}],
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

    robot_localization_odom = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_odom',
        output='both',
        parameters=[os.path.join(pkg_project_bringup, 'config', 'ekf.yaml'),
                    {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', 'odometry/local')]    
    )

    robot_localization_map = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_map',
        output='both',
        parameters=[os.path.join(pkg_project_bringup, 'config', 'ekf.yaml'),
                    {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', 'odometry/global')]  
    )

    # slam = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
    #     launch_arguments={
    #         'slam_params_file': os.path.join(pkg_project_bringup, 'config', 'mapper_params_online_async.yaml'),
    #         'use_sim_time': str(use_sim_time)        
    #     }.items(),
    # )

    bno080_calibration_node = Node(
        package='bno080',
        executable='calibration_node',
        name='calibration_node',
        output='both',
        )

    foxglove_bridge = IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(
                                            get_package_share_directory('foxglove_bridge'),
                                            'launch',
                                            'foxglove_bridge_launch.xml'
                                        )),
                                        launch_arguments={
                                            'port': '8769'  # replace 8766 with your desired port
                                        }.items()
        )


    # # Launch image_proc node for image processing
    # image_proc_node = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(get_package_share_directory('image_proc'), 'launch', 'image_proc.launch.py')
    #     )
    # )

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

    stereo_image_proc2 = Node(   
        package='stereo_image_proc',
        executable='disparity_node',
        name='disparity_node',
        namespace='stereo',
        remappings=[
            ('left/image_rect', '/stereo/stereo_camera/left/image_rect'),
            ('left/camera_info', '/stereo/stereo_camera/left/camera_info'),
            ('right/image_rect', '/stereo/stereo_camera/right/image_rect'),
            ('right/camera_info', '/stereo/stereo_camera/right/camera_info')
        ],
        parameters=[
            {'queue_size': 5},
            {'approximate_sync': False},
            {'use_system_default_qos': True}
        ]
    )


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
             #'Vis/FeatureType': "8",
             # GPU feature detection (requires the CUDA-enabled rtabmap build;
             # falls back to CPU automatically if no GPU/OpenCV-CUDA is present).
             # rtabmap_ros declares ORB/Gpu as a string, so pass 'true' (a bool
             # aborts the node with InvalidParameterTypeException).
              'ORB/Gpu': 'true',
              'publish_tf':True}]

    parameters_slam=[{
          'frame_id':'base_link',
          # Publish the map -> odom transform so the TF tree is map -> odom -> base_link.
          # This is the frame Nav2's global costmap (global_frame: map) needs.
          'odom_frame_id':'odom',
          'subscribe_stereo':True,
          'subscribe_odom_info':True,
          'wait_imu_to_init':False,
          'use_sim_time':use_sim_time,
           'always_check_imu_tf': False,
            'Grid/MaxObstacleHeight': "0.35",
            # Finer grid/octomap resolution (default 0.05). The octomap is built as
            # RtabmapColorOcTree(Grid/CellSize), so 0.05 made the floor a 5cm-thick
            # block whose top (z=+0.025) rose above the robot base (z=0), making the
            # robot look sunk into the ground. 0.02 -> ~2cm floor block, robot sits
            # visibly on top. Also sets the 2D occupancy grid / Nav2 costmap res.
            'Grid/CellSize': "0.02",
             # GPU feature detection for loop-closure BOW features
             # (requires the CUDA-enabled rtabmap build; falls back to CPU
             # automatically if no GPU/OpenCV-CUDA is present).
             # rtabmap_ros declares ORB/Gpu as a string, so pass 'true' (a bool
             # aborts the node with InvalidParameterTypeException).
             'ORB/Gpu': 'true',

             # ---- Loop closure tuning ----
             # Evidence from the 2026-11-29 run (~90 min, ~1700 nodes):
             # ZERO accepted loop closures - the map twist is accumulated
             # VO drift, because CORRECT loop corrections were rejected:
             #  - "Ignoring local loop closure ... transform is too large
             #    (1.01-1.31m > 1.00m)": the default
             #    RGBD/ProximityPathFilteringRadius=1.0 gate rejected good
             #    revisits by millimeters.
             #  - 36x "Rejecting all added loop closures ... OptimizeMaxError":
             #    odometry claims ~3cm stddev while real drift at revisited
             #    places is 10cm-1.3m, so the optimizer over-trusts odometry
             #    links and refuses even correct loop corrections.
             #
             # Fix: let correct local loops through and make the stereo
             # odometry covariance more honest so loop links can compete in
             # graph optimization. The OptimizeMaxError validation (default
             # 3.0) is kept - in that run it correctly rejected the truly
             # wrong loops (1.2m / 21deg inconsistencies).

             # 1) Local-space loop gate: allow up to 2m of correction
             #    (log showed correct loops at 1.01-1.31m). Still only truly
             #    local matches qualify (search range RGBD/LocalRadius=10m).
             'RGBD/ProximityPathFilteringRadius': '2.0',

             # 2) Odometry covariance honesty: the stereo default 4 makes the
             #    VO covariance very tight (~3cm claimed). Sim stereo depth is
             #    clean, so use the "accurate depth" value 2 -> larger, more
             #    honest covariance, and loop links can win over odometry
             #    links in graph optimization.
             'Vis/PnPVarianceMedianRatio': '2',

             # 3) If two consecutive loops fail validation on the same old
             #    accepted loop, remove that old link and re-optimize
             #    (un-twists the map mid-run if a bad loop slipped through;
             #    the -d db is in-memory, so there is no stale file to delete).
             'RGBD/OptimizeMaxErrorRepairRadius': '5.0',

             # 4) More BOW retrieval candidates so the true node is more
             #    likely to be in the hypothesis set (threshold unchanged).
             'Rtabmap/MaxRetrieved': '5',

             # Optional fallback if false loops persist: use BRISK (more
             # distinctive than GFTT/ORB in repetitive scenes; CPU-only, so
             # ORB/Gpu no longer applies - fine in sim).
             # 'Kp/DetectorStrategy': '7',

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
            # Start the RTAB-Map pipeline (and controllers) first so the map frame
            # (map -> odom -> base_link) is established before Nav2 activates.
            delayed_actions = TimerAction(
                period=30.0,
                actions=[
                    diff_drive_spawner,
                    joint_broad_spawner,
                    madgwick_filter,
                    # robot_localization_odom,
                    # robot_localization_map,

                    # custom node
                    my_node,
                    # map_process_node,

                    # RTAB-Map pipeline
                    image_proc_rect_left_node,
                    image_proc_rect_right_node,
                    stereo_image_proc2,
                    rtabmap_odom_node,
                    rtabmap_slam_node,
                    rtabmap_viz_node,

                    rviz,
                    # foxglove_bridge
                ]
            )

            # Nav2 starts later so its costmaps can find the map frame in TF when
            # the lifecycle manager activates them.
            delayed_nav2_actions = TimerAction(
                period=60.0,
                actions=[nav2]
            )

            # Nav2 lifecycle transitions (configure + activate) are driven
            # explicitly as a safety net: nav2's navigation_launch.py also runs
            # the lifecycle_manager (autostart), but it activates nodes in a
            # hardcoded order with bt_navigator before behavior_server, which
            # fails ("Action server spin not available"). The script waits for
            # the nodes, then configures/activates them with behavior_server
            # active before bt_navigator (so the Spin/BackUp/Wait action
            # servers exist when bt_navigator loads its behavior tree) and
            # retries bt_navigator activation.
            nav2_lifecycle_script = os.path.join(
                pkg_project_bringup, 'launch', 'activate_nav2_lifecycle.sh')
            delayed_nav2_lifecycle = TimerAction(
                period=70.0,
                actions=[
                    ExecuteProcess(
                        cmd=['bash', nav2_lifecycle_script],
                        output='screen',
                    )
                ]
            )

            # Automatically resume (play) the simulator on startup so it does not
            # stay paused waiting for a manual "play" click.
            #
            # The ROS bridge does not expose the sim's world-control service, so we
            # call it directly over gz-transport: /world/<name>/control with a
            # WorldControl(pause=False). The script discovers the world name and
            # retries until the service is up. Toggle with: auto_play:=false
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
                gz_sim,
                bridge,
                # # image_bridge,
                ignition_spawn_entity,
                robot_state_publisher,
                sim_stereo_camera_node,

                gz_auto_play,
                delayed_actions,
                delayed_nav2_actions,
                delayed_nav2_lifecycle,
                # image_proc_node
            ])
        else:
            delayed_actions = TimerAction(
                period=5.0,
                actions=[
                    image_proc_rect_left_node,
                    image_proc_rect_right_node,
                    stereo_image_proc2,
                ]
            )

            return LaunchDescription([
                DeclareLaunchArgument('rviz', default_value='true',
                                    description='Open RViz.'),
                robot_state_publisher,

                stereo_camera_node,
                
                delayed_actions,

                rtabmap_odom_node,
                rtabmap_slam_node,
                rtabmap_viz_node,

                rviz,
            ])
    else:
        return LaunchDescription([
                DeclareLaunchArgument('rviz', default_value='true',
                                    description='Open RViz.'),
                # debuging tools
                rviz
            ])