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