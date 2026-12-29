cmake_minimum_required(VERSION 3.8)
project(trayecto)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(trayecto_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# ── core library: the algorithm, without any ROS dependency ──────────────────
add_library(trayecto_core SHARED
  src/core/assignment.cpp
  src/core/cluster.cpp
  src/core/config.cpp
  src/core/evidence_grid.cpp
  src/core/filter.cpp
  src/core/frame.cpp
  src/core/motion_memory.cpp
  src/core/motion_model.cpp
  src/core/pose_guard.cpp
  src/core/tracker.cpp
)
target_include_directories(trayecto_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(trayecto_core PUBLIC Eigen3::Eigen)

# ── ROS 2 node, as a component and as an executable ──────────────────────────
add_library(trayecto_node_component SHARED
  src/node/conversions.cpp
  src/node/filter_node.cpp
  src/node/parameters.cpp
)
target_link_libraries(trayecto_node_component PUBLIC trayecto_core)
ament_target_dependencies(trayecto_node_component PUBLIC
  geometry_msgs
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  trayecto_msgs
  visualization_msgs
)
rclcpp_components_register_node(trayecto_node_component
  PLUGIN "trayecto::ros::FilterNode"
  EXECUTABLE trayecto_node
)

install(TARGETS trayecto_core trayecto_node_component
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core
    test/test_assignment.cpp
    test/test_evidence_grid.cpp
    test/test_filter.cpp
    test/test_motion.cpp
    test/test_pose_guard.cpp
  )
  target_link_libraries(test_core trayecto_core)
  ament_add_gtest(test_node test/test_node.cpp TIMEOUT 120)
  target_link_libraries(test_node trayecto_node_component)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Eigen3 geometry_msgs rclcpp rclcpp_components sensor_msgs std_msgs std_srvs tf2 tf2_ros
  trayecto_msgs visualization_msgs)
ament_package()
