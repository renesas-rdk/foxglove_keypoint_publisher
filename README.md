# Foxglove Keypoint Publisher

A ROS2 package that publishes keypoint poses (landmarks or bounding boxes) and inference timing data as Foxglove image annotations for real-time visualization in Foxglove Studio.

## Overview

This package provides two ROS2 nodes:

- **`foxglove_keypoint_publisher_node`** - Subscribes to pose array messages containing keypoints (hand landmarks, bounding boxes, body poses) and converts them to Foxglove image annotations with configurable colors, connections, and labels.
- **`inference_timing_overlay_node`** - Subscribes to inference timing diagnostics and overlays pre-process, inference, post-process, and total times as a text block directly on the Foxglove image panel.

## Nodes

### foxglove_keypoint_publisher_node

Subscribes to `PoseArray` messages containing keypoint data and publishes `ImageAnnotations` for Foxglove Studio visualization.

#### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `config_file` | string | `""` | Path to the YAML configuration file for keypoint visualization |

#### Subscriptions

| Topic | Type | Description |
|-------|------|-------------|
| `/keypoint_poses` | `geometry_msgs/msg/PoseArray` | Keypoint poses to visualize |

#### Publishers

| Topic | Type | Description |
|-------|------|-------------|
| `/keypoint_visualization` | `foxglove_msgs/msg/ImageAnnotations` | Keypoint annotation data for Foxglove Studio |

#### Configuration File Format

YAML configuration files are located in `config/poses/`. The following fields are supported:

```yaml
# Number of keypoints per object (e.g., 21 for hand landmarks, 5 for bounding boxes)
num_keypoints: 21

# Connections between keypoints, specified as [start_index, end_index] pairs
connections:
  - [0, 1]
  - [1, 2]
  # ...

# Color for all connection lines as [r, g, b, a] or {r, g, b, a} map
connection_color: [0.0, 0.0, 1.0, 1.0]

# Thickness of connection lines (pixels)
connection_thickness: 1.0

# Default color for all keypoints
keypoint_color: [0.0, 1.0, 0.0, 1.0]

# Or specify per-keypoint colors (overrides keypoint_color)
keypoint_colors:
  - id: 0
    color: [1.0, 0.0, 0.0, 1.0]
  - id: 1
    color: [0.0, 1.0, 0.0, 1.0]
  # ...

# Thickness of keypoint markers (pixels)
keypoint_thickness: 1.5

# Label text properties
text_font_size: 14.0
text_color: [1.0, 1.0, 0.0, 1.0]
text_background_color: [0.0, 0.0, 0.0, 0.7]
```

Predefined configurations:

| File | Description |
|------|-------------|
| `config/poses/hand_landmarks.yaml` | 21-keypoint hand landmark skeleton |
| `config/poses/bounding_box.yaml` | Oriented bounding box with label overlay |
| `config/poses/body_pose.yaml` | Full-body pose skeleton |

---

### inference_timing_overlay_node

Subscribes to a `diagnostic_msgs/msg/DiagnosticStatus` topic published by the detection node and renders a text overlay in Foxglove Studio showing the model name and per-stage timing.

The overlay block looks like this in the image panel:

```
YOLOv8 OBB Timing   <- yellow title
Pre:   X.XX ms
Infer: X.XX ms
Post:  X.XX ms
Total: X.XX ms
```

#### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `overlay_x` | double | `8.0` | X position of the text block in image pixels |
| `overlay_y` | double | `18.0` | Y position of the first line in image pixels |
| `line_spacing` | double | `14.0` | Vertical spacing between lines in pixels |
| `font_size` | double | `10.0` | Font size of the overlay text |
| `decimal_places` | int | `2` | Number of decimal places for time values |

#### Subscriptions

| Topic | Type | Description |
|-------|------|-------------|
| `/inference_timing` | `diagnostic_msgs/msg/DiagnosticStatus` | Inference timing diagnostics from the detection node |

#### Publishers

| Topic | Type | Description |
|-------|------|-------------|
| `/inference_timing_visualization` | `foxglove_msgs/msg/ImageAnnotations` | Timing text overlay for Foxglove Studio |

---

### fake_hand_landmark_publisher

Generates simulated hand landmark data for testing purposes.

#### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `publish_rate` | double | `10.0` | Publishing rate in Hz |
| `image_width` | int | `640` | Reference image width in pixels |
| `image_height` | int | `480` | Reference image height in pixels |

#### Publishers

| Topic | Type | Description |
|-------|------|-------------|
| `/hand_landmarks` | `geometry_msgs/msg/PoseArray` | Simulated hand landmark poses |

---

## Usage

### Hand landmark visualizer (test)

```bash
ros2 launch foxglove_keypoint_publisher hand_landmark_visualizer.launch.py
```

Sets up a test image publisher, the fake hand landmark publisher, and the keypoint visualization node.

### Running with a custom configuration

```bash
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node \
  --ros-args -p config_file:=/path/to/custom_config.yaml
```

### Running the inference timing overlay standalone

```bash
ros2 run foxglove_keypoint_publisher inference_timing_overlay_node \
  --ros-args \
  --remap /inference_timing:=/yolov8_soft_objects_detection/inference_timing \
  --remap /inference_timing_visualization:=/inference_timing_visualization
```

### Remapping topics

```bash
# Remap keypoint input to match another node's output
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node \
  --ros-args --remap /keypoint_poses:=/hand_landmarks

# Remap keypoint visualization output
ros2 run foxglove_keypoint_publisher foxglove_keypoint_publisher_node \
  --ros-args --remap /keypoint_visualization:=/foxglove/annotations
```

---

## Integration the inference_timing_overlay_node with other packages (take rzv_soft_objects_detection as example)

The `rzv_soft_objects_detection` package launches both nodes together via:

```bash
ros2 launch rzv_soft_objects_detection camera_soft_objects_detection_yolov8_obb.launch.py
```

This brings up:

| Node | Subscribed topic | Published topic |
|------|-----------------|-----------------|
| `foxglove_bbox_publisher_node` | `/yolov8_soft_objects_detection/bounding_box` | `/bbox_visualization` |
| `inference_timing_overlay_node` | `/yolov8_soft_objects_detection/inference_timing` | `/inference_timing_visualization` |

### Setting up the overlay in Foxglove Studio

1. Add an **Image** panel and set its topic to `/camera/camera/color/image_raw` (or your image topic).
2. In the panel settings under **Image annotations**, add:
   - `/bbox_visualization` — to display detected bounding boxes and labels.
   - `/inference_timing_visualization` — to display the timing overlay.
3. Both annotation streams will be composited over the live camera image.

---

## Dependencies

- ROS2
- `rclcpp`
- `geometry_msgs`
- `std_msgs`
- `diagnostic_msgs`
- `foxglove_msgs`
- `yaml-cpp`
