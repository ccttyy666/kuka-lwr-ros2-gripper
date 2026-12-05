cmake_minimum_required(VERSION 3.8)
project(gripper_trajectory)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ==================== Dependencies ====================



set(dependencies
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  trajectory_msgs
  control_msgs
  std_srvs
  lwr_controllers
  message_filters
  kdl_parser
  orocos_kdl_vendor
  urdf
  ament_index_cpp
)

foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lwr_controllers REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(std_msgs REQUIRED)

# ==================== Include ====================

include_directories(include)
include_directories(${OpenCV_INCLUDE_DIRS})

# ==================== Executables ====================

add_executable(pose_init
  src/joint_trajectory/pose_init.cpp
)

add_executable(smooth_traj src/one_task/smooth_traj.cpp)

ament_target_dependencies(pose_init
  ${dependencies}
)

ament_target_dependencies(smooth_traj
  ament_index_cpp
  rclcpp
  geometry_msgs
  lwr_controllers
  std_msgs
  sensor_msgs
  urdf
  kdl_parser
  orocos_kdl_vendor
  orocos_kdl
)

target_include_directories(pose_init PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../ultrasound_trajectory/include
)


target_link_libraries(smooth_traj Eigen3::Eigen)

target_compile_features(smooth_traj PRIVATE cxx_std_17)
# ==================== Installation ====================

install(TARGETS
  pose_init
  DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY config
    DESTINATION share/${PROJECT_NAME}
)

install(TARGETS smooth_traj
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()