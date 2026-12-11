cmake_minimum_required(VERSION 3.16)
project(frame_bridge)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)

add_executable(frame_bridge src/frame_bridge.cpp)
ament_target_dependencies(frame_bridge rclcpp)
target_link_libraries(frame_bridge Threads::Threads)

install(TARGETS frame_bridge DESTINATION lib/${PROJECT_NAME})
ament_package()
