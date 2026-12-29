cmake_minimum_required(VERSION 3.8)
project(trayecto_benchmark)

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
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(trayecto REQUIRED)
find_package(visualization_msgs REQUIRED)

# ── simulator, scenarios and metrics: no ROS dependency ──────────────────────
add_library(trayecto_benchmark_core STATIC
  src/evaluator.cpp
  src/scenarios.cpp
  src/simulator.cpp
)
target_include_directories(trayecto_benchmark_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(trayecto_benchmark_core PUBLIC trayecto::trayecto_core)

add_executable(trayecto_bench src/bench_main.cpp)
target_link_libraries(trayecto_bench trayecto_benchmark_core)

# ── simulated LiDAR and robot for the live demo ──────────────────────────────
add_executable(sim_node src/sim_node.cpp)
target_link_libraries(sim_node trayecto_benchmark_core)
ament_target_dependencies(sim_node
  geometry_msgs rclcpp sensor_msgs tf2_ros visualization_msgs)

install(TARGETS trayecto_bench sim_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/plot_results.py
  scripts/record_outputs.py
  scripts/run_experiments.py
  scripts/run_node2.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scenarios test/test_scenarios.cpp TIMEOUT 300)
  target_link_libraries(test_scenarios trayecto_benchmark_core)
endif()

ament_package()
