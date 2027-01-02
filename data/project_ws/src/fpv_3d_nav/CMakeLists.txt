cmake_minimum_required(VERSION 3.8)
project(fpv_3d_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Phase B: path_planner_3d node (OMPL 3-D planner over RTAB-Map's live OctoMap).
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ompl REQUIRED)
find_package(octomap REQUIRED)
# Failure-path markers (path_planner_3d -> fpv.rviz "Failed Paths" display).
find_package(visualization_msgs REQUIRED)

# Shared 3-D trajectory message + planning action (TRUE_3D_NAVIGATION_PLAN.md
# section 4.3). Consumed by fpv_ardupilot (executor + synthetic trajectory
# publisher) and by the path_planner_3d node below.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Trajectory3D.msg"
  "action/PlanPath.action"
  DEPENDENCIES std_msgs geometry_msgs
)

# path_planner_3d (Phase B, section 4.4): InformedRRTstar over the live OctoMap,
# serving the PlanPath action + publishing Trajectory3D on /traj3d/trajectory for
# the mavlink_cmd_node LOCAL_NED position executor.
add_executable(path_planner_3d src/path_planner_3d.cpp)
target_include_directories(path_planner_3d PRIVATE
  ${OMPL_INCLUDE_DIRS}
  ${OCTOMAP_INCLUDE_DIRS}
)
target_link_libraries(path_planner_3d
  ${OMPL_LIBRARIES}
  ${OCTOMAP_LIBRARIES}
)
ament_target_dependencies(path_planner_3d
  rclcpp
  rclcpp_action
  octomap_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
)
# Link this package's own generated interfaces (Trajectory3D / PlanPath).
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(path_planner_3d ${cpp_typesupport_target})

# local_planner_3d (GLOBAL_LOCAL_NAV_PLAN.md Phase 1): visibility-bounded local
# planner. Plans a short Trajectory3D ONLY inside the stereo-camera visibility
# region (frustum ∩ local_range sphere), re-planning on every OctoMap update;
# consumes the global path on /traj3d/path and publishes /traj3d/local_trajectory
# + /traj3d/local_status. Reuses the SAME collision model as path_planner_3d via
# collision_check.hpp (keep robot_radius / min_component_voxels / min_occupancy
# identical to path_planner_3d.yaml).
add_executable(local_planner_3d src/local_planner_3d.cpp)
target_include_directories(local_planner_3d PRIVATE
  ${OMPL_INCLUDE_DIRS}
  ${OCTOMAP_INCLUDE_DIRS}
)
target_link_libraries(local_planner_3d
  ${OMPL_LIBRARIES}
  ${OCTOMAP_LIBRARIES}
)
ament_target_dependencies(local_planner_3d
  rclcpp
  octomap_msgs
  nav_msgs
  sensor_msgs
  tf2
  tf2_ros
)
target_link_libraries(local_planner_3d ${cpp_typesupport_target})

# traj3d_audit (Phase B task B9): post-hoc collision audit of the latched
# /traj3d/trajectory against the final OctoMap; exit 0 clean / 1 collisions /
# 2 missing inputs. Shares the sphere model with the planner via
# collision_check.hpp.
add_executable(traj3d_audit src/traj3d_audit.cpp)
target_include_directories(traj3d_audit PRIVATE
  ${OCTOMAP_INCLUDE_DIRS}
)
target_link_libraries(traj3d_audit
  ${OCTOMAP_LIBRARIES}
)
ament_target_dependencies(traj3d_audit
  rclcpp
  octomap_msgs
)
target_link_libraries(traj3d_audit ${cpp_typesupport_target})

# octomap_filter_node: republishes RTAB-Map's OctoMap with small occupied
# clusters (stereo-noise blobs) removed -- the same solid-cluster criterion
# path_planner_3d uses for collision checks -- so the map displayed in RViz
# matches what the planner avoids. Consumed by the fpv.rviz Octomap displays.
add_executable(octomap_filter_node src/octomap_filter_node.cpp)
target_include_directories(octomap_filter_node PRIVATE
  ${OCTOMAP_INCLUDE_DIRS}
)
target_link_libraries(octomap_filter_node
  ${OCTOMAP_LIBRARIES}
)
ament_target_dependencies(octomap_filter_node
  rclcpp
  octomap_msgs
)

install(TARGETS path_planner_3d local_planner_3d traj3d_audit octomap_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()