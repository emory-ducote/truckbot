cmake_minimum_required(VERSION 3.5)
project(perception)

#Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()


if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(truckbot_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 3.3 REQUIRED)
find_package(OpenCV REQUIRED)


INCLUDE_DIRECTORIES(
  include
)

add_executable(corner_detector
  src/CornerDetectorMiddleware.cpp
  src/CornerDetector.cpp
)
target_link_libraries(corner_detector ${OpenCV_LIBS} Eigen3::Eigen)
ament_target_dependencies(corner_detector rclcpp truckbot_msgs sensor_msgs visualization_msgs OpenCV)

install(TARGETS
  corner_detector
  DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()