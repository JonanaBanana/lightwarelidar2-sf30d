cmake_minimum_required(VERSION 3.8)
project(lightwarelidar2-sf30d)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(lwNx src/lwNx.cpp)
add_library(platformLinux src/linux/platformLinux.cpp)
add_library(serialPortLinux src/linux/lwSerialPortLinux.cpp)

include_directories(
  include/lightwarelidar2
  include/lightwarelidar2/linux
)

add_executable(sf30d src/sf30d.cpp)
ament_target_dependencies(sf30d rclcpp sensor_msgs)

target_link_libraries(sf30d
  lwNx
  platformLinux
  serialPortLinux
)

install(TARGETS
  sf30d
  DESTINATION lib/${PROJECT_NAME})
  
ament_package()
