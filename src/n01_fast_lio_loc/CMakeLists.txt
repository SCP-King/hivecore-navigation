cmake_minimum_required(VERSION 3.16)
project(n01_fast_lio_loc VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)

add_library(n01_fast_lio_loc_core
  src/voxel_gaussian_map.cpp
  src/ray_checker.cpp
  src/bbs3d_global.cpp
  src/multi_hypothesis.cpp)
target_include_directories(n01_fast_lio_loc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
target_compile_options(n01_fast_lio_loc_core PRIVATE -O3 -Wall -Wextra -Wpedantic)
target_link_libraries(n01_fast_lio_loc_core PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX ${PCL_LIBRARIES})
target_compile_definitions(n01_fast_lio_loc_core PUBLIC ${PCL_DEFINITIONS})

add_executable(n01_fast_lio_loc_bench src/n01_fast_lio_loc_bench.cpp)
target_compile_options(n01_fast_lio_loc_bench PRIVATE -O3 -Wall -Wextra -Wpedantic)
target_link_libraries(n01_fast_lio_loc_bench PRIVATE n01_fast_lio_loc_core)

add_executable(n01_fast_lio_loc_node src/n01_fast_lio_loc_node.cpp)
target_compile_options(n01_fast_lio_loc_node PRIVATE -O3 -Wall -Wextra -Wpedantic)
target_link_libraries(n01_fast_lio_loc_node n01_fast_lio_loc_core)
ament_target_dependencies(n01_fast_lio_loc_node rclcpp sensor_msgs nav_msgs geometry_msgs
  std_msgs tf2 tf2_ros tf2_eigen)

install(TARGETS n01_fast_lio_loc_core n01_fast_lio_loc_bench n01_fast_lio_loc_node
  EXPORT n01_fast_lio_locTargets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(n01_fast_lio_locTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 OpenMP PCL rclcpp sensor_msgs nav_msgs geometry_msgs
  std_msgs tf2 tf2_ros tf2_eigen)
ament_package()
