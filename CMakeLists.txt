cmake_minimum_required(VERSION 3.8)
project(foxglove_keypoint_publisher)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(foxglove_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# Include directories
include_directories(include)

# Add executables
add_executable(foxglove_keypoint_publisher_node src/foxglove_keypoint_publisher_node.cpp)
ament_target_dependencies(foxglove_keypoint_publisher_node
  rclcpp
  geometry_msgs
  std_msgs
  foxglove_msgs
)
target_link_libraries(foxglove_keypoint_publisher_node ${YAML_CPP_LIBRARIES})
target_include_directories(foxglove_keypoint_publisher_node PUBLIC ${YAML_CPP_INCLUDE_DIRS})

add_executable(fake_hand_landmark_publisher src/fake_hand_landmark_publisher.cpp)
ament_target_dependencies(fake_hand_landmark_publisher
  rclcpp
  geometry_msgs
  std_msgs
)

add_executable(fake_bbox_pose_publisher src/fake_bbox_pose_publisher.cpp)
ament_target_dependencies(fake_bbox_pose_publisher
  rclcpp
  geometry_msgs
)

add_executable(inference_timing_overlay_node src/inference_timing_overlay_node.cpp)
ament_target_dependencies(inference_timing_overlay_node
  rclcpp
  diagnostic_msgs
  foxglove_msgs
)

add_executable(image_annotations_renderer_node src/image_annotations_renderer_node.cpp)
target_compile_definitions(
  image_annotations_renderer_node PRIVATE FOXGLOVE_KEYPOINT_PUBLISHER_BUILD_STANDALONE=1)
ament_target_dependencies(image_annotations_renderer_node
  rclcpp
  sensor_msgs
  foxglove_msgs
)

add_library(image_annotations_renderer_component SHARED src/image_annotations_renderer_node.cpp)
ament_target_dependencies(image_annotations_renderer_component
  rclcpp
  rclcpp_components
  sensor_msgs
  foxglove_msgs
)
rclcpp_components_register_nodes(
  image_annotations_renderer_component
  "foxglove_keypoint_publisher::ImageAnnotationsRendererNode"
)

# Install executables
install(TARGETS
  foxglove_keypoint_publisher_node
  fake_hand_landmark_publisher
  fake_bbox_pose_publisher
  inference_timing_overlay_node
  image_annotations_renderer_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS image_annotations_renderer_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install config files
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
