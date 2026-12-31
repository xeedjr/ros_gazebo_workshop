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

# Phase B: path_planner_3d node (OMPL 3-D planner over RTAB-Map's live OctoMap).
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ompl REQUIRED)
find_package(octomap REQUIRED)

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
  tf2
  tf2_ros
)
# Link this package's own generated interfaces (Trajectory3D / PlanPath).
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(path_planner_3d ${cpp_typesupport_target})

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

install(TARGETS path_planner_3d traj3d_audit
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()