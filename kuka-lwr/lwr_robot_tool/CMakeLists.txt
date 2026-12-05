
cmake_minimum_required(VERSION 3.8)

project(lwr_robot_tool)

find_package(ament_cmake REQUIRED)

# Install robot descriptions, launch files and meshes
install(
    DIRECTORY
        urdf
        launch
        meshes
    DESTINATION share/${PROJECT_NAME}
)

# Register the Gazebo Fortress resource path automatically
# when the ROS 2 workspace environment is sourced.
ament_environment_hooks(
    "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gazebo_resource_path.dsv.in"
)

ament_package()

