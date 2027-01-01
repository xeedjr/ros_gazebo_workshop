cmake_minimum_required(VERSION 3.8)
project(fpv_rviz_plugins)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

# Nav3DStatusPanel: dockable RViz side panel with the live 3-D nav stack
# status (/nav/status + node liveness). Built as a pluginlib library; the
# plugin description below is what RViz reads to offer it under
# "Panels > New Panel" (fpv.rviz adds it automatically).
add_library(${PROJECT_NAME} SHARED
  src/nav_status_panel.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE
  src
)
target_link_libraries(${PROJECT_NAME}
  Qt5::Widgets
)
ament_target_dependencies(${PROJECT_NAME}
  pluginlib
  rclcpp
  rviz_common
  std_msgs
)

pluginlib_export_plugin_description_file(rviz_common plugins/fpv_rviz_plugins.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY plugins
  DESTINATION share/${PROJECT_NAME}
)

ament_package()