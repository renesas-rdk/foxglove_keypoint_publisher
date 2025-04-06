# Foxglove Keypoint Publisher

A ROS2 package that publishes keypoint poses (landmarks or bounding boxes) as Foxglove image annotations for visualization purposes.

## Overview

This package provides a ROS2 node that:
- Subscribes to pose array messages containing keypoints (like hand landmarks or bounding boxes)
- Converts these poses to Foxglove image annotations for visualization
- Supports configurable visualization parameters through YAML files
- Includes test configurations for:
  - Hand landmarks
  - Bounding boxes
  - Body poses

## Features

- Configurable visualization parameters via YAML files
- Support for different keypoint types and configurations
- Real-time visualization of keypoints overlaid on images
- Compatible with Foxglove Studio for visualization

## Nodes

### FoxgloveKeypointPublisher

This node subscribes to PoseArray messages containing keypoint data and publishes ImageAnnotations for Foxglove Studio visualization.

#### Parameters

| Parameter Name | Data Type | Default | Description |
|----------------|-----------|---------|-------------|
| `config_file` | string | "" | Path to the YAML configuration file for keypoint visualization |

#### Subscriptions

| Topic | Type | Description |
|-------|------|-------------|
| `/keypoint_poses` | `geometry_msgs/msg/PoseArray` | Keypoint poses to visualize |

#### Publishers

| Topic | Type | Description |
|-------|------|-------------|
| `/keypoint_visualization` | `foxglove_msgs/msg/ImageAnnotations` | Visualization data for Foxglove Studio |

#### Configuration File Format

The YAML configuration file supports the following parameters:

```yaml
# Number of keypoints per object (e.g., 21 for hand landmarks)
num_keypoints: 21

# Connections between keypoints, specified as pairs of keypoint indices
connections:
  - [0, 1]
  - [1, 2]
  # ... more connections

# Color for connections as [r, g, b, a] or {r: value, g: value, b: value, a: value}
connection_color: [0.0, 0.0, 1.0, 1.0]

# Thickness of connection lines
connection_thickness: 1.0

# Default color for all keypoints
keypoint_color: [0.0, 1.0, 0.0, 1.0]

# Or specify individual keypoint colors
keypoint_colors:
  - id: 0
    color: [1.0, 0.0, 0.0, 1.0]
  - id: 1
    color: [0.0, 1.0, 0.0, 1.0]
  # ... more keypoint colors

# Thickness of keypoint markers
keypoint_thickness: 1.5

# Text annotation properties
text_font_size: 14.0
text_color: [1.0, 1.0, 0.0, 1.0]
text_background_color: [0.0, 0.0, 0.0, 0.7]
```

### FakeHandLandmarkPublisher

This node generates simulated hand landmark data for testing purposes.

#### Parameters

| Parameter Name | Data Type | Default | Description |
|----------------|-----------|---------|-------------|
| `publish_rate` | double | 10.0 | Publishing rate in Hz |
| `image_width` | int | 640 | Reference image width in pixels |
| `image_height` | int | 480 | Reference image height in pixels |

#### Publishers

| Topic | Type | Description |
|-------|------|-------------|
| `hand_landmarks` | `geometry_msgs/msg/PoseArray` | Simulated hand landmark poses |

## Usage

The package includes several launch files for different use cases:

### Hand Landmark Visualizer
```bash
ros2 launch foxglove_keypoint_publisher hand_landmark_visualizer.launch.py
```

This launch file sets up:
- A test image publisher
- A fake hand landmark publisher for testing
- The Foxglove keypoint publisher node for visualization

### Running with Custom Configuration

```bash
# Run with a custom configuration file
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node --ros-args -p config_file:=/path/to/custom_config.yaml

# Run the fake hand landmark publisher with custom parameters
ros2 run foxglove_keypoint_publisher fake_hand_landmark_publisher --ros-args -p publish_rate:=20.0 -p image_width:=1280 -p image_height:=720
```

### Remapping Topics

```bash
# Remap input topic to match output from another node
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node --ros-args --remap /keypoint_poses:=/hand_landmarks

# Remap output topic to desired foxglove visualization topic
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node --ros-args --remap /keypoint_visualization:=/foxglove/annotations
```

## Integration with Other Packages

### RZV Pose Estimation

The `rzv_pose_estimation` package provides hand landmark estimation that can be visualized using this package:

```bash
# Start the hand landmark estimation node
ros2 run rzv_pose_estimation hand_landmark_estimation_node

# Start the visualization node with appropriate remapping
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node --ros-args --remap /keypoint_poses:=/hand_landmarks
```

### RZV Object Detection

The `rzv_object_detection` package provides bounding box data that can be visualized:

```bash
# Start the object detection node
ros2 run rzv_object_detection object_detection_node

# Start the visualization node with bounding box configuration
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node --ros-args -p config_file:=$(ros2 pkg prefix foxglove_keypoint_publisher)/share/foxglove_keypoint_publisher/config/poses/bounding_box.yaml --remap /keypoint_poses:=/bounding_box
```

## Configuration

Configuration files are located in the `config/poses/` directory:
- `hand_landmarks.yaml`: Configuration for hand keypoint visualization
- `bounding_box.yaml`: Configuration for bounding box visualization
- `body_pose.yaml`: Configuration for body pose visualization

## Dependencies

- ROS2
- geometry_msgs
- foxglove_msgs
- YAML-cpp