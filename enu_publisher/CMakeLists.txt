cmake_minimum_required(VERSION 3.5)
project(enu_publisher)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(px4_msgs REQUIRED)

add_executable(enu_publisher_node src/enu_publisher_node.cpp)

ament_target_dependencies(enu_publisher_node
  rclcpp 
  std_msgs
  px4_msgs
) 

install(TARGETS
  enu_publisher_node
  DESTINATION lib/${PROJECT_NAME}) 

ament_package()