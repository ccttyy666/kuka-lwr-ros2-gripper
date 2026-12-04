cmake_minimum_required(VERSION 3.8)
project(omega)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_kdl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(tf2_eigen REQUIRED)

# Force Dimension SDK
set(FORCE_DIMENSION_SDK
    "$ENV{HOME}/ForceDimension/sdk-3.17.7"
    CACHE PATH "Force Dimension SDK root directory"
)

set(FORCE_DIMENSION_LIB_DIR
    "${FORCE_DIMENSION_SDK}/lib/release/lin-x86_64-gcc"
)

# Create executable
add_executable(master
    src/omega_device.cpp
    src/main_master.cpp
)

# ROS2 dependencies
ament_target_dependencies(master
    rclcpp
    std_msgs
    sensor_msgs
    tf2_geometry_msgs
    tf2_kdl
    Eigen3
)

# Force Dimension SDK headers
target_include_directories(master PRIVATE
    "${FORCE_DIMENSION_SDK}/include"
)

# Link Force Dimension SDK libraries
target_link_libraries(master
    "${FORCE_DIMENSION_LIB_DIR}/libdrd.a"
    "${FORCE_DIMENSION_LIB_DIR}/libdhd.a"
    usb-1.0
    rt
    pthread
)

# Install executable
install(TARGETS
    master
    DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif()

ament_package()