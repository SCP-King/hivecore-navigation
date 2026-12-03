cmake_minimum_required(VERSION 3.8)
project(plan_env)

# Optimize production math/grid loops while preserving explicit Debug builds.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(plan_env src/grid_map.cpp src/raycast.cpp)
target_include_directories(plan_env PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(plan_env
  cv_bridge geometry_msgs message_filters nav_msgs pcl_conversions rclcpp
  sensor_msgs std_msgs tf2 tf2_ros visualization_msgs
)
target_link_libraries(plan_env Eigen3::Eigen ${PCL_LIBRARIES} ${OpenCV_LIBS} nlohmann_json::nlohmann_json)

install(TARGETS plan_env EXPORT export_plan_env
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_plan_env HAS_LIBRARY_TARGET)
ament_export_dependencies(
  cv_bridge Eigen3 geometry_msgs message_filters nav_msgs nlohmann_json pcl_conversions
  rclcpp sensor_msgs std_msgs tf2 tf2_ros visualization_msgs)
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_live_observations test/test_live_observations.cpp)
  target_link_libraries(test_live_observations plan_env)
  ament_target_dependencies(test_live_observations rclcpp)
  add_test(NAME test_live_observations COMMAND test_live_observations)
  set_tests_properties(test_live_observations PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=187;ROS_LOCALHOST_ONLY=1" TIMEOUT 20)
  add_executable(test_world_evidence test/test_world_evidence.cpp)
  target_include_directories(test_world_evidence PRIVATE include)
  add_test(NAME test_world_evidence COMMAND test_world_evidence)
  add_executable(test_reference_updates test/test_reference_updates.cpp)
  target_link_libraries(test_reference_updates plan_env)
  ament_target_dependencies(test_reference_updates rclcpp pcl_conversions)
  add_test(NAME test_reference_updates COMMAND test_reference_updates)
  set_tests_properties(test_reference_updates PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=187;ROS_LOCALHOST_ONLY=1" TIMEOUT 20)
  add_executable(test_environment_inflation test/test_environment_inflation.cpp)
  target_include_directories(test_environment_inflation PRIVATE include)
  add_test(NAME test_environment_inflation COMMAND test_environment_inflation)
  add_executable(test_static_inflation test/test_static_inflation.cpp)
  target_include_directories(test_static_inflation PRIVATE include)
  add_test(NAME test_static_inflation COMMAND test_static_inflation)
  add_executable(test_static_free_evidence test/test_static_free_evidence.cpp)
  target_include_directories(test_static_free_evidence PRIVATE include)
  add_test(NAME test_static_free_evidence COMMAND test_static_free_evidence)
  add_executable(test_grid_fusion test/test_grid_fusion.cpp)
  target_include_directories(test_grid_fusion PRIVATE include)
  target_compile_options(test_grid_fusion PRIVATE -UNDEBUG)
  add_test(NAME test_grid_fusion COMMAND test_grid_fusion)
endif()

ament_package()
