cmake_minimum_required(VERSION 3.16)
project(a200_ros2_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# Reuse the existing C++ library WITHOUT rewriting its sources.
# The default path matches the robot setup from this conversation.
set(A200_DRIVER_SOURCE_DIR "$ENV{HOME}/husky_drivers" CACHE PATH
    "Path to standalone Husky A200 driver CMake project")
if(NOT EXISTS "${A200_DRIVER_SOURCE_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "A200_DRIVER_SOURCE_DIR is invalid: ${A200_DRIVER_SOURCE_DIR}")
endif()

# A static library linked into our ROS shared plugin must use -fPIC.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
add_subdirectory("${A200_DRIVER_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/a200_core")

add_library(a200_hardware SHARED
  src/a200_hardware_interface.cpp
)
target_include_directories(a200_hardware PRIVATE
  include
)
target_link_libraries(a200_hardware
  a200_driver
  hardware_interface::hardware_interface
)

pluginlib_export_plugin_description_file(hardware_interface a200_hardware_plugin.xml)

install(TARGETS a200_hardware
  LIBRARY DESTINATION lib
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME})

ament_package()
