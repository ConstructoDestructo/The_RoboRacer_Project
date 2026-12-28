cmake_minimum_required(VERSION 3.8)
project(gap_fill)

# Build optimized unless told otherwise: the fill and the body checks run 50x a second.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# the node: src/gap_fill_node.cpp (+ the planner in include/gap_fill/gap_fill_core.hpp)
add_executable(gap_fill_node src/gap_fill_node.cpp)
target_include_directories(gap_fill_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(gap_fill_node PUBLIC cxx_std_17)
ament_target_dependencies(gap_fill_node
  rclcpp
  sensor_msgs
  ackermann_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
)

install(TARGETS gap_fill_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # Planner tests on made-up scans (no ROS needed): colcon test --packages-select gap_fill
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_include_directories(test_core PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_features(test_core PUBLIC cxx_std_17)
endif()

ament_package()
