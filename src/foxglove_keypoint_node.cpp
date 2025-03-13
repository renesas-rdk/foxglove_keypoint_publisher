#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <foxglove_msgs/msg/image_annotations.hpp>
#include <foxglove_msgs/msg/point_list.hpp>
#include <foxglove_msgs/msg/line_list.hpp>
#include <std_msgs/msg/color_rgba.hpp>

class FoxgloveKeypointPublisher : public rclcpp::Node {
public:
  FoxgloveKeypointPublisher() : Node("foxglove_keypoint_publisher") {
    // Declare parameters
    this->declare_parameter("image_topic", "/hand_image/image_raw");
    this->declare_parameter("annotation_topic", "/hand_annotations");
    this->declare_parameter("landmark_topic", "/rzv_pose_estimation/hand_landmarks");
    this->declare_parameter("image_width", 238);
    this->declare_parameter("image_height", 358);

    // Get parameters
    image_topic_ = this->get_parameter("image_topic").as_string();
    annotation_topic_ = this->get_parameter("annotation_topic").as_string();
    landmark_topic_ = this->get_parameter("landmark_topic").as_string();
    image_width_ = this->get_parameter("image_width").as_int();
    image_height_ = this->get_parameter("image_height").as_int();

    // Create publisher for Foxglove image annotations
    annotation_pub_ = this->create_publisher<foxglove_msgs::msg::ImageAnnotations>(
      annotation_topic_, 10);

    // Subscribe to hand landmark detections
    landmark_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
      landmark_topic_, 10,
      std::bind(&FoxgloveKeypointPublisher::landmarkCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "FoxgloveKeypointPublisher initialized");
    RCLCPP_INFO(this->get_logger(), "Listening for landmarks on: %s", landmark_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Publishing annotations on: %s", annotation_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Reference image topic: %s", image_topic_.c_str());
  }

private:
  void landmarkCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
    if (msg->detections.empty()) {
      RCLCPP_DEBUG(this->get_logger(), "Received empty landmarks message");
      return;
    }

    RCLCPP_DEBUG(this->get_logger(), "Received landmarks with %zu detections", msg->detections.size());

    // Create annotation message
    foxglove_msgs::msg::ImageAnnotations annotations;
    annotations.header = msg->header;
    annotations.image_topic = image_topic_;

    // Create point list for keypoints
    foxglove_msgs::msg::PointList point_list;
    point_list.type = foxglove_msgs::msg::PointList::CIRCLE;

    // Green points
    point_list.outline_color.r = 0.0;
    point_list.outline_color.g = 1.0;
    point_list.outline_color.b = 0.0;
    point_list.outline_color.a = 1.0;

    // Fill with same color
    point_list.fill_color = point_list.outline_color;
    point_list.thickness = 2.0;
    point_list.radius = 3.0;

    // Define hand connections for lines
    // 0 = wrist, 1-4 = thumb, 5-8 = index, 9-12 = middle, 13-16 = ring, 17-20 = pinky
    const std::vector<std::pair<int, int>> connections = {
        {0, 1}, {1, 2}, {2, 3}, {3, 4},           // Thumb
        {0, 5}, {5, 6}, {6, 7}, {7, 8},           // Index finger
        {0, 9}, {9, 10}, {10, 11}, {11, 12},      // Middle finger
        {0, 13}, {13, 14}, {14, 15}, {15, 16},    // Ring finger
        {0, 17}, {17, 18}, {18, 19}, {19, 20}     // Pinky
    };

    // Line list for connections between keypoints
    foxglove_msgs::msg::LineList line_list;

    // Blue lines
    line_list.color.r = 0.0;
    line_list.color.g = 0.0;
    line_list.color.b = 1.0;
    line_list.color.a = 1.0;

    line_list.thickness = 2.0;

    // Process each detection (typically just one hand)
    for (const auto& detection : msg->detections) {
        std::vector<geometry_msgs::msg::Point> keypoints;

        // Store all keypoints for this detection
        for (const auto& keypoint : detection.keypoints) {
            geometry_msgs::msg::Point point;
            point.x = keypoint.position.x;
            point.y = keypoint.position.y;
            point.z = 0.0;  // 2D visualization

            keypoints.push_back(point);
            point_list.points.push_back(point);
        }

        // Create lines between connected keypoints
        for (const auto& connection : connections) {
            if (connection.first < keypoints.size() && connection.second < keypoints.size()) {
                line_list.points.push_back(keypoints[connection.first]);
                line_list.points.push_back(keypoints[connection.second]);
            }
        }
    }

    // Add visualizations to the annotations message
    annotations.point_lists.push_back(point_list);
    annotations.line_lists.push_back(line_list);

    // Publish the annotations
    annotation_pub_->publish(annotations);
    RCLCPP_DEBUG(this->get_logger(), "Published annotations with %zu points and %zu line segments",
                point_list.points.size(), line_list.points.size() / 2);
  }

  std::string image_topic_;
  std::string annotation_topic_;
  std::string landmark_topic_;
  int image_width_;
  int image_height_;

  rclcpp::Publisher<foxglove_msgs::msg::ImageAnnotations>::SharedPtr annotation_pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr landmark_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FoxgloveKeypointPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
