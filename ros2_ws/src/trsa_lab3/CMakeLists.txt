cmake_minimum_required(VERSION 3.8)
project(trsa_lab3)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

set(deps
  rclcpp rclcpp_action behaviortree_cpp nav2_msgs geometry_msgs
  sensor_msgs nav_msgs std_msgs tf2 tf2_geometry_msgs)

# Shared library with all custom BT leaf nodes (reused by the runner)
add_library(${PROJECT_NAME}_bt_nodes SHARED
  trsa_lab3/mission_context.cpp
  trsa_lab3/register_nodes.cpp
  trsa_lab3/load_jobs.cpp
  trsa_lab3/reserve_slot.cpp
  trsa_lab3/navigate_to_pose.cpp
  trsa_lab3/verify_stopped.cpp
  trsa_lab3/set_lift.cpp
  trsa_lab3/verify_acquisition.cpp
  trsa_lab3/set_footprint.cpp
  trsa_lab3/mark_slot_occupied.cpp
  trsa_lab3/record_completion.cpp
)
target_include_directories(${PROJECT_NAME}_bt_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_bt_nodes ${deps})
target_link_libraries(${PROJECT_NAME}_bt_nodes yaml-cpp)

# Architecture B: runner that owns the factory, the tree and the Nav2 goal
add_executable(mission_runner trsa_lab3/mission_runner.cpp)
target_link_libraries(mission_runner ${PROJECT_NAME}_bt_nodes)
ament_target_dependencies(mission_runner ${deps})

install(TARGETS ${PROJECT_NAME}_bt_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS mission_runner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_bt_nodes)
ament_export_dependencies(${deps})
ament_package()