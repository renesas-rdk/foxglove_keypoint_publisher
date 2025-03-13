cmake_minimum_required(VERSION 3.8)
project(foxglove_keypoint_publisher)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(foxglove_msgs REQUIRED)

# Include directories
include_directories(include)

# Add executable
add_executable(foxglove_keypoint_node src/foxglove_keypoint_node.cpp)
ament_target_dependencies(foxglove_keypoint_node
  rclcpp
  vision_msgs
  geometry_msgs
  std_msgs
  foxglove_msgs
)

# Install executables
install(TARGETS
  foxglove_keypoint_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
