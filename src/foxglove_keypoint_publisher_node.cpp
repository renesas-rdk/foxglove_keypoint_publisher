// ********************************************************************************************************************
// Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
//
// Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
// display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
// purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
// SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
// WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
// NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
// INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
// OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
// be subject to different terms.
// ********************************************************************************************************************
#include <yaml-cpp/yaml.h>

#include <foxglove_msgs/msg/color.hpp>
#include <foxglove_msgs/msg/image_annotations.hpp>
#include <foxglove_msgs/msg/point2.hpp>
#include <foxglove_msgs/msg/points_annotation.hpp>
#include <fstream>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/header.hpp>

class FoxgloveKeypointPublisher : public rclcpp::Node
{
public:
  FoxgloveKeypointPublisher() : Node("foxglove_keypoint_publisher")
  {
    this->declare_parameter("config_file", "");
    std::string config_file = this->get_parameter("config_file").as_string();

    // Load configuration from file or use defaults
    if (!config_file.empty()) {
      try {
        load_config_from_file(config_file);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(
          this->get_logger(), "Failed to load config file: %s. Error: %s", config_file.c_str(),
          e.what());
        set_default_config();
      }
    } else {
      RCLCPP_WARN(this->get_logger(), "No config file specified, using default hand configuration");
      set_default_config();
    }

    // Create publisher for Foxglove image annotations
    visualization_pub_ =
      this->create_publisher<foxglove_msgs::msg::ImageAnnotations>("/keypoint_visualization", 10);

    // Subscribe to keypoint poses
    poses_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      "/keypoint_poses", 10,
      std::bind(&FoxgloveKeypointPublisher::landmark_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "FoxgloveKeypointPublisher initialized");
    RCLCPP_INFO(this->get_logger(), "Number of keypoints: %d", num_keypoints_);
    RCLCPP_INFO(this->get_logger(), "Number of connections: %zu", connections_.size());
    RCLCPP_INFO(
      this->get_logger(), "Number of keypoint colors defined: %zu", keypoint_colors_.size());
    RCLCPP_INFO(
      this->get_logger(), "Listening for keypoint poses on: %s", poses_sub_->get_topic_name());
    RCLCPP_INFO(
      this->get_logger(), "Publishing keypoint visualization on: %s",
      visualization_pub_->get_topic_name());
  }

private:
  void set_default_config()
  {
    // Set default number of keypoints for hand
    num_keypoints_ = 21;

    // Define default hand connections
    connections_ = {
      {0, 1},  {1, 2},   {2, 3},   {3, 4},    // Thumb
      {0, 5},  {5, 6},   {6, 7},   {7, 8},    // Index finger
      {0, 9},  {9, 10},  {10, 11}, {11, 12},  // Middle finger
      {0, 13}, {13, 14}, {14, 15}, {15, 16},  // Ring finger
      {0, 17}, {17, 18}, {18, 19}, {19, 20}   // Pinky
    };

    // Default connection color (blue)
    connection_color_.r = 0.0;
    connection_color_.g = 0.0;
    connection_color_.b = 1.0;
    connection_color_.a = 1.0;
    connection_thickness_ = 1.0;

    // Set default keypoint colors (green for all keypoints)
    keypoint_colors_.clear();
    foxglove_msgs::msg::Color default_color;
    default_color.r = 0.0;
    default_color.g = 1.0;
    default_color.b = 0.0;
    default_color.a = 1.0;

    for (int i = 0; i < num_keypoints_; i++) {
      keypoint_colors_.push_back(default_color);
    }

    keypoint_thickness_ = 1.5;
  }

  void load_config_from_file(const std::string & config_file)
  {
    RCLCPP_INFO(this->get_logger(), "Loading configuration from file: %s", config_file.c_str());

    config_ = YAML::LoadFile(config_file);

    // Clear existing configuration
    connections_.clear();
    keypoint_colors_.clear();

    // Read expected number of keypoints
    if (config_["num_keypoints"]) {
      num_keypoints_ = config_["num_keypoints"].as<int>();
    } else {
      num_keypoints_ = 21;  // Default to hand landmarks if not specified
      RCLCPP_WARN(
        this->get_logger(), "No 'num_keypoints' specified in config, defaulting to %d",
        num_keypoints_);
    }

    // Load connections from config
    if (config_["connections"]) {
      auto connection_nodes = config_["connections"];
      for (const auto & conn : connection_nodes) {
        if (conn.size() >= 2) {
          int start = conn[0].as<int>();
          int end = conn[1].as<int>();
          connections_.push_back({static_cast<size_t>(start), static_cast<size_t>(end)});
        }
      }
    } else {
      RCLCPP_WARN(this->get_logger(), "No connections defined in config file");
    }

    // Load connection color (single color for all connections)
    connection_color_.r = 0.0;  // Default blue
    connection_color_.g = 0.0;
    connection_color_.b = 1.0;
    connection_color_.a = 1.0;

    if (config_["connection_color"]) {
      load_color(config_["connection_color"], connection_color_);
    }

    if (config_["connection_thickness"]) {
      connection_thickness_ = config_["connection_thickness"].as<double>();
    } else {
      connection_thickness_ = 1.0;  // Default thickness
    }

    // Load keypoint colors - support either individual keypoint colors or a default color
    if (config_["keypoint_colors"]) {
      // Individual keypoint colors defined
      auto keypoint_color_nodes = config_["keypoint_colors"];

      // Pre-allocate with default green color
      foxglove_msgs::msg::Color default_color;
      default_color.r = 0.0;
      default_color.g = 1.0;
      default_color.b = 0.0;
      default_color.a = 1.0;

      keypoint_colors_.resize(num_keypoints_, default_color);

      // Override with specific colors from config
      for (const auto & kp_color : keypoint_color_nodes) {
        if (kp_color["id"] && kp_color["color"]) {
          int id = kp_color["id"].as<int>();
          if (id >= 0 && id < num_keypoints_) {
            load_color(kp_color["color"], keypoint_colors_[id]);
          }
        }
      }
    } else if (config_["keypoint_color"]) {
      // Default color for all keypoints
      foxglove_msgs::msg::Color default_color;
      default_color.r = 0.0;
      default_color.g = 1.0;
      default_color.b = 0.0;
      default_color.a = 1.0;

      load_color(config_["keypoint_color"], default_color);

      keypoint_colors_.resize(num_keypoints_, default_color);
      RCLCPP_INFO(this->get_logger(), "Using single color for all keypoints");
    } else {
      // No color specified, use default green for all keypoints
      foxglove_msgs::msg::Color default_color;
      default_color.r = 0.0;
      default_color.g = 1.0;
      default_color.b = 0.0;
      default_color.a = 1.0;
      keypoint_colors_.resize(num_keypoints_, default_color);
      RCLCPP_INFO(this->get_logger(), "No keypoint color specified, using default green");
    }

    // Load keypoint thickness
    if (config_["keypoint_thickness"]) {
      keypoint_thickness_ = config_["keypoint_thickness"].as<double>();
    } else {
      keypoint_thickness_ = 1.5;  // Default thickness
    }

    // Load text annotation properties if available
    if (config_["text_font_size"]) {
      text_font_size_ = config_["text_font_size"].as<double>();
    } else {
      text_font_size_ = 14.0;  // Default font size
    }

    // Load text color and background color
    text_color_.r = 1.0;  // Default yellow text
    text_color_.g = 1.0;
    text_color_.b = 0.0;
    text_color_.a = 1.0;

    text_bg_color_.r = 0.0;  // Default semi-transparent black background
    text_bg_color_.g = 0.0;
    text_bg_color_.b = 0.0;
    text_bg_color_.a = 0.7;

    if (config_["text_color"]) {
      load_color(config_["text_color"], text_color_);
    }

    if (config_["text_background_color"]) {
      load_color(config_["text_background_color"], text_bg_color_);
    }
  }

  // Helper method to load color from YAML node (supports both compact array format and object format)
  void load_color(const YAML::Node & color_node, foxglove_msgs::msg::Color & color)
  {
    // Check if the color is in compact array format [r, g, b, a]
    if (color_node.IsSequence() && color_node.size() >= 3) {
      color.r = color_node[0].as<double>();
      color.g = color_node[1].as<double>();
      color.b = color_node[2].as<double>();
      color.a = color_node.size() >= 4 ? color_node[3].as<double>() : 1.0;
    }
    // Traditional object format with r, g, b, a keys
    else if (color_node.IsMap()) {
      color.r = color_node["r"] ? color_node["r"].as<double>() : color.r;
      color.g = color_node["g"] ? color_node["g"].as<double>() : color.g;
      color.b = color_node["b"] ? color_node["b"].as<double>() : color.b;
      color.a = color_node["a"] ? color_node["a"].as<double>() : color.a;
    }
  }

  void landmark_callback(const geometry_msgs::msg::PoseArray::SharedPtr msg)
  {
    foxglove_msgs::msg::ImageAnnotations annotations;
    annotations.timestamp = msg->header.stamp;

    if (msg->poses.empty()) {
      RCLCPP_DEBUG(this->get_logger(), "Received empty landmarks message");
      visualization_pub_->publish(annotations);
      return;
    }

    // Determine how many distinct objects/hands we're dealing with
    size_t num_objects = 1;  // Default to single object

    // If the number of poses is a multiple of our expected keypoints per object,
    // this suggests we have multiple objects
    if (msg->poses.size() % static_cast<size_t>(num_keypoints_) == 0) {
      num_objects = msg->poses.size() / static_cast<size_t>(num_keypoints_);
      RCLCPP_DEBUG(
        this->get_logger(), "Detected %zu objects with %d keypoints each", num_objects,
        num_keypoints_);
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "Received %zu keypoints which isn't evenly divisible by the expected %d keypoints per "
        "object. "
        "This may cause incorrect visualizations.",
        msg->poses.size(), num_keypoints_);
    }

    // Extract keypoints from the poses, organizing by object
    std::vector<std::vector<foxglove_msgs::msg::Point2>> object_keypoints(num_objects);
    std::vector<std::string> object_labels(num_objects, "");
    std::vector<float> object_confidences(num_objects, 0.0f);
    std::vector<int> object_class_ids(num_objects, 0);

    // First, process each pose in the array and create individual point annotations
    for (size_t i = 0; i < msg->poses.size(); i++) {
      const auto & pose = msg->poses[i];
      size_t object_idx = i / static_cast<size_t>(num_keypoints_);
      size_t keypoint_idx = i % static_cast<size_t>(num_keypoints_);

      if (object_idx >= num_objects) {
        RCLCPP_ERROR(this->get_logger(), "Invalid object index calculated: %zu", object_idx);
        continue;
      }

      // Use the pose position as the keypoint location
      foxglove_msgs::msg::Point2 point;
      point.x = pose.position.x;
      point.y = pose.position.y;

      // Add to our keypoints collection for connections, organizing by object
      object_keypoints[object_idx].push_back(point);

      // Extract metadata from the poses for each object
      if (keypoint_idx == 0) {
        // First point contains class_id and confidence
        object_class_ids[object_idx] = static_cast<int>(pose.orientation.x);
        object_confidences[object_idx] = static_cast<float>(pose.orientation.y);
      }

      // Collect class name characters from various points
      if (keypoint_idx >= 1 && keypoint_idx <= 4) {
        std::string name_part = "";

        if (keypoint_idx == 1) {
          // Extract characters 0-3 from second point
          if (pose.orientation.x != 0) name_part += static_cast<char>(pose.orientation.x);
          if (pose.orientation.y != 0) name_part += static_cast<char>(pose.orientation.y);
          if (pose.orientation.z != 0) name_part += static_cast<char>(pose.orientation.z);
        } else if (keypoint_idx == 2) {
          // Extract characters 4-7 from third point
          if (pose.orientation.w != 1.0) name_part += static_cast<char>(pose.orientation.w);
          if (pose.orientation.x != 0) name_part += static_cast<char>(pose.orientation.x);
          if (pose.orientation.y != 0) name_part += static_cast<char>(pose.orientation.y);
          if (pose.orientation.z != 0) name_part += static_cast<char>(pose.orientation.z);
        } else if (keypoint_idx == 3) {
          // Extract characters 8-11 from fourth point
          if (pose.orientation.w != 1.0) name_part += static_cast<char>(pose.orientation.w);
          if (pose.orientation.x != 0) name_part += static_cast<char>(pose.orientation.x);
          if (pose.orientation.y != 0) name_part += static_cast<char>(pose.orientation.y);
          if (pose.orientation.z != 0) name_part += static_cast<char>(pose.orientation.z);
        } else if (keypoint_idx == 4) {
          // Extract characters 12-15 from fifth point
          if (pose.orientation.w != 1.0) name_part += static_cast<char>(pose.orientation.w);
          if (pose.orientation.x != 0) name_part += static_cast<char>(pose.orientation.x);
          if (pose.orientation.y != 0) name_part += static_cast<char>(pose.orientation.y);
          if (pose.orientation.z != 0) name_part += static_cast<char>(pose.orientation.z);
        }

        object_labels[object_idx] += name_part;
      }

      // Create individual point annotation for this keypoint
      foxglove_msgs::msg::PointsAnnotation point_annotation;
      point_annotation.points.push_back(point);

      // Set color based on keypoint index
      if (keypoint_idx < keypoint_colors_.size()) {
        point_annotation.outline_color = keypoint_colors_[keypoint_idx];
        point_annotation.fill_color = keypoint_colors_[keypoint_idx];
      } else {
        // Default color if we don't have a specific one
        foxglove_msgs::msg::Color default_color;
        default_color.r = 0.0;
        default_color.g = 1.0;
        default_color.b = 0.0;
        default_color.a = 1.0;
        point_annotation.outline_color = default_color;
        point_annotation.fill_color = default_color;
      }

      point_annotation.thickness = keypoint_thickness_;
      point_annotation.type = foxglove_msgs::msg::PointsAnnotation::POINTS;

      // Add this point annotation to the message
      annotations.points.push_back(point_annotation);
    }

    // Now process connections and labels for each object
    for (size_t object_idx = 0; object_idx < num_objects; object_idx++) {
      const auto & keypoints = object_keypoints[object_idx];

      // Process each connection pair and create individual line annotations
      for (const auto & connection : connections_) {
        if (connection.first < keypoints.size() && connection.second < keypoints.size()) {
          // Create a dedicated PointsAnnotation for each line segment
          foxglove_msgs::msg::PointsAnnotation line_annotation;
          line_annotation.outline_color = connection_color_;
          line_annotation.thickness = connection_thickness_;
          line_annotation.type = foxglove_msgs::msg::PointsAnnotation::LINE_STRIP;

          // Add the two points of this connection
          line_annotation.points.push_back(keypoints[connection.first]);
          line_annotation.points.push_back(keypoints[connection.second]);

          // Add this line to the annotations
          annotations.points.push_back(line_annotation);
        }
      }

      // Create formatted label with class name and confidence
      std::string label = object_labels[object_idx];
      float confidence = object_confidences[object_idx];
      int class_id = object_class_ids[object_idx];

      // Format the display text
      std::string display_text;
      if (!label.empty()) {
        display_text = label;
        if (class_id > 0) {
          display_text += " #" + std::to_string(class_id);
        }
        if (confidence > 0) {
          char conf_str[16];
          snprintf(conf_str, sizeof(conf_str), "%.2f", confidence);
          display_text += " (" + std::string(conf_str) + ")";
        }
      } else if (class_id > 0) {
        display_text = "#" + std::to_string(class_id);
        if (confidence > 0) {
          char conf_str[16];
          snprintf(conf_str, sizeof(conf_str), "%.2f", confidence);
          display_text += " (" + std::string(conf_str) + ")";
        }
      }

      if (!display_text.empty() && !keypoints.empty()) {
        // Create text annotation for label
        foxglove_msgs::msg::TextAnnotation text_annotation;

        // Position label at the top-left corner (keypoint 4)
        size_t label_point_idx = 4;  // Top-left corner for bounding box
        if (label_point_idx < keypoints.size()) {
          // For text annotation in Foxglove, the position specifies the bottom-left corner of the text
          // So we don't need to move Y position down (which would move text below the bounding box)
          text_annotation.position = keypoints[label_point_idx];

          // No Y offset needed since we want text to start at the top-left corner
          // The text will naturally extend upward from this point due to how text is rendered

          text_annotation.text = display_text;

          // Set text color from configuration
          text_annotation.text_color = text_color_;

          // Set background color from configuration
          text_annotation.background_color = text_bg_color_;

          // Set font size based on config
          text_annotation.font_size = text_font_size_;

          // Add text to annotations
          annotations.texts.push_back(text_annotation);
        }
      }
    }

    // Publish the annotations
    visualization_pub_->publish(annotations);
  }

  rclcpp::Publisher<foxglove_msgs::msg::ImageAnnotations>::SharedPtr visualization_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr poses_sub_;

  // Configuration variables
  int num_keypoints_;
  std::vector<std::pair<size_t, size_t>> connections_;
  std::vector<foxglove_msgs::msg::Color> keypoint_colors_;
  foxglove_msgs::msg::Color connection_color_;
  double keypoint_thickness_;
  double connection_thickness_;
  YAML::Node config_;
  double text_font_size_ = 14.0;

  // Additional member variables for text styling
  foxglove_msgs::msg::Color text_color_;
  foxglove_msgs::msg::Color text_bg_color_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FoxgloveKeypointPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
