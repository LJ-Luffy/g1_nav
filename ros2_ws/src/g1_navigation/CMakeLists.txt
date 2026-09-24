cmake_minimum_required(VERSION 3.8)
project(g1_navigation)
cmake_policy(SET CMP0074 NEW)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O1)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io registration)

add_executable(livox_cloud_converter src/livox_cloud_converter.cpp)
ament_target_dependencies(livox_cloud_converter rclcpp sensor_msgs livox_ros_driver2)

add_executable(gicp_localizer src/gicp_localizer.cpp)
ament_target_dependencies(gicp_localizer rclcpp sensor_msgs geometry_msgs tf2_ros pcl_conversions)
target_include_directories(gicp_localizer PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(gicp_localizer ${PCL_LIBRARIES})

install(TARGETS livox_cloud_converter gicp_localizer DESTINATION lib/${PROJECT_NAME})
ament_package()
