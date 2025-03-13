#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <foxglove_msgs/msg/image_annotations.hpp>
#include <foxglove_msgs/msg/circle_annotation.hpp>
#include <foxglove_msgs/msg/points_annotation.hpp>
#include <foxglove_msgs/msg/color.hpp>
#include <foxglove_msgs/msg/point2.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/header.hpp>

class FoxgloveKeypointPublisher : public rclcpp::Node
{
public:
  FoxgloveKeypointPublisher() : Node("foxglove_keypoint_publisher")
  {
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
    annotation_pub_ = this->create_publisher<foxglove_msgs::msg::ImageAnnotations>(annotation_topic_, 10);

    // Subscribe to hand landmark detections
    landmark_sub_ = this->create_subscription<vision_msgs::msg::Detection2DArray>(
        landmark_topic_, 10, std::bind(&FoxgloveKeypointPublisher::landmarkCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "FoxgloveKeypointPublisher initialized");
    RCLCPP_INFO(this->get_logger(), "Listening for landmarks on: %s", landmark_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Publishing annotations on: %s", annotation_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Reference image topic: %s", image_topic_.c_str());
  }

private:
  void landmarkCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
  {
    if (msg->detections.empty())
    {
      RCLCPP_DEBUG(this->get_logger(), "Received empty landmarks message");
      return;
    }

    // Create annotation message
    foxglove_msgs::msg::ImageAnnotations annotations;

    // Define hand connections for lines
    // 0 = wrist, 1-4 = thumb, 5-8 = index finger, 9-12 = middle finger, 13-16 = ring finger, 17-20 = pinky
    const std::vector<std::pair<size_t, size_t>> connections = {
      { 0, 1 },  { 1, 2 },   { 2, 3 },   { 3, 4 },    // Thumb
      { 0, 5 },  { 5, 6 },   { 6, 7 },   { 7, 8 },    // Index finger
      { 0, 9 },  { 9, 10 },  { 10, 11 }, { 11, 12 },  // Middle finger
      { 0, 13 }, { 13, 14 }, { 14, 15 }, { 15, 16 },  // Ring finger
      { 0, 17 }, { 17, 18 }, { 18, 19 }, { 19, 20 }   // Pinky
    };

    // Process each detection (typically just one hand for a single hand detector)
    for (const auto& detection : msg->detections)
    {
      // Create a points annotation for all keypoints
      foxglove_msgs::msg::PointsAnnotation points_annotation;

      // Set points annotation properties using foxglove_msgs::msg::Color
      foxglove_msgs::msg::Color green_color;
      green_color.r = 0.0;
      green_color.g = 1.0;
      green_color.b = 0.0;
      green_color.a = 1.0;

      points_annotation.outline_color = green_color;
      points_annotation.fill_color = green_color;
      points_annotation.thickness = 1.5;
      points_annotation.type = foxglove_msgs::msg::PointsAnnotation::POINTS;

      // Extract keypoints from the results field, which contains the hand landmarks
      std::vector<foxglove_msgs::msg::Point2> keypoints;

      // Process each result in the detection (should contain landmarks)
      for (const auto& result : detection.results)
      {
        // Use the pose position as the keypoint location
        foxglove_msgs::msg::Point2 point;
        point.x = result.pose.pose.position.x;
        point.y = result.pose.pose.position.y;

        // Add to our keypoints collection for connections
        keypoints.push_back(point);

        // Add to the points annotation for display
        points_annotation.points.push_back(point);
      }

      // Add the points annotation to the message if we have points
      if (!points_annotation.points.empty())
      {
        annotations.points.push_back(points_annotation);
      }

      // Now create connections between landmarks (lines)
      // We'll add these as additional points annotations
      if (keypoints.size() >= 21)
      {  // Enough keypoints for a complete hand
        // Create line annotations for each connection
        foxglove_msgs::msg::Color blue_color;
        blue_color.r = 0.0;
        blue_color.g = 0.0;
        blue_color.b = 1.0;
        blue_color.a = 1.0;

        // Process each connection pair and create individual line annotations
        for (const auto& connection : connections)
        {
          if (connection.first < keypoints.size() && connection.second < keypoints.size())
          {
            // Create a dedicated PointsAnnotation for each line segment
            foxglove_msgs::msg::PointsAnnotation line_annotation;
            line_annotation.outline_color = blue_color;
            line_annotation.thickness = 1.0;
            line_annotation.type = foxglove_msgs::msg::PointsAnnotation::LINE_STRIP;

            // Add the two points of this connection
            line_annotation.points.push_back(keypoints[connection.first]);
            line_annotation.points.push_back(keypoints[connection.second]);

            // Add this line to the annotations
            annotations.points.push_back(line_annotation);
          }
        }
      }
    }

    // Publish the annotations
    annotation_pub_->publish(annotations);
  }

  std::string image_topic_;
  std::string annotation_topic_;
  std::string landmark_topic_;
  int image_width_;
  int image_height_;

  rclcpp::Publisher<foxglove_msgs::msg::ImageAnnotations>::SharedPtr annotation_pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr landmark_sub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FoxgloveKeypointPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
