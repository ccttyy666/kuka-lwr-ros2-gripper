cmake_minimum_required(VERSION 3.8)
project(omega_teleop_gripper)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(lwr_controllers REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(urdf REQUIRED)

add_executable(omega_kuka_mapping src/omega_kuka_mapping.cpp)
ament_target_dependencies(omega_kuka_mapping rclcpp geometry_msgs sensor_msgs std_msgs lwr_controllers)
target_link_libraries(omega_kuka_mapping Eigen3::Eigen)

add_executable(teleop_planner src/teleop_planner.cpp)
ament_target_dependencies(teleop_planner rclcpp geometry_msgs sensor_msgs std_msgs lwr_controllers kdl_parser orocos_kdl_vendor orocos_kdl urdf)
target_link_libraries(teleop_planner Eigen3::Eigen)

install(TARGETS omega_kuka_mapping teleop_planner DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/pedal_reader.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# Install ROS 2 launch descriptions.
install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
