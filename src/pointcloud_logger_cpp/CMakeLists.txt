cmake_minimum_required(VERSION 3.8)
project(pointcloud_logger_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(pointcloud_logger
    src/pointcloud_logger.cpp
)

ament_target_dependencies(pointcloud_logger
    rclcpp
    sensor_msgs
)

install(TARGETS
    pointcloud_logger
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
