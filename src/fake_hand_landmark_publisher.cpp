// ********************************************************************************************************************
// Copyright [2025] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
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
#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

class FakeHandLandmarkPublisher : public rclcpp::Node
{
public:
  FakeHandLandmarkPublisher() : Node("fake_hand_landmark_publisher"), frame_count_(0)
  {
    // Declare parameters
    this->declare_parameter("publish_rate", 10.0);  // Hz
    this->declare_parameter("image_width", 640);    // pixels
    this->declare_parameter("image_height", 480);   // pixels

    // Get parameters
    double publish_rate = this->get_parameter("publish_rate").as_double();
    image_width_ = static_cast<int>(this->get_parameter("image_width").as_int());
    image_height_ = static_cast<int>(this->get_parameter("image_height").as_int());

    // Create publisher for hand landmarks
    landmark_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("hand_landmarks", 10);

    // Create timer for publishing
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / publish_rate)),
      std::bind(&FakeHandLandmarkPublisher::publish_fake_landmarks, this));

    RCLCPP_INFO(this->get_logger(), "FakeHandLandmarkPublisher initialized");
    RCLCPP_INFO(this->get_logger(), "Publishing to topic: %s", landmark_pub_->get_topic_name());
    RCLCPP_INFO(this->get_logger(), "Publishing rate: %.2f Hz", publish_rate);
    RCLCPP_INFO(this->get_logger(), "Image dimensions: %d x %d", image_width_, image_height_);
  }

private:
  void publish_fake_landmarks()
  {
    // Create the pose array message
    auto pose_array = std::make_unique<geometry_msgs::msg::PoseArray>();
    pose_array->header.stamp = this->now();
    pose_array->header.frame_id = "camera_frame";

    // Generate hand landmark coordinates
    std::vector<std::pair<float, float>> landmarks = create_hand_landmarks();

    // Add each landmark as a pose
    for (const auto & landmark : landmarks) {
      geometry_msgs::msg::Pose pose;
      pose.position.x = landmark.first;
      pose.position.y = landmark.second;
      pose.position.z = 0.0;
      pose.orientation.w = 1.0;  // Identity quaternion
      pose.orientation.x = 0.0;
      pose.orientation.y = 0.0;
      pose.orientation.z = 0.0;

      pose_array->poses.push_back(pose);
    }

    // Publish the pose array
    landmark_pub_->publish(std::move(pose_array));

    frame_count_++;
  }

  std::vector<std::pair<float, float>> create_hand_landmarks()
  {
    std::vector<std::pair<float, float>> landmarks;
    landmarks.reserve(21);  // Pre-allocate for 21 landmarks

    // Time-based animation to make the hand move significantly
    double time = frame_count_ * 0.03;  // Adjusted speed

    // Increase wave amplitude for more visible motion
    double wave_x = 30.0 * std::sin(time);
    double wave_y = 20.0 * std::cos(time * 0.7);

    // Add slight rotation effect
    double rotation = 0.2 * std::sin(time * 0.5);  // Subtle rotation angle in radians

    // Center of the hand in the image
    float center_x = static_cast<float>(image_width_ / 2.0 + wave_x);
    float center_y = static_cast<float>(image_height_ / 2.0 + wave_y);

    // Create a base set of landmarks for the hand
    std::vector<std::pair<float, float>> base_landmarks = {
      // Wrist
      {0.0f, 70.0f},

      // Thumb (landmarks 1-4)
      {-40.0f, 50.0f},
      {-45.0f, 30.0f},
      {-50.0f, 10.0f},
      {-55.0f, -10.0f},

      // Index finger (landmarks 5-8)
      {-20.0f, 30.0f},
      {-20.0f, 0.0f},
      {-20.0f, -30.0f},
      {-20.0f, -60.0f},

      // Middle finger (landmarks 9-12)
      {0.0f, 30.0f},
      {0.0f, 0.0f},
      {0.0f, -30.0f},
      {0.0f, -70.0f},

      // Ring finger (landmarks 13-16)
      {20.0f, 30.0f},
      {20.0f, 0.0f},
      {20.0f, -30.0f},
      {20.0f, -60.0f},

      // Pinky (landmarks 17-20)
      {40.0f, 40.0f},
      {40.0f, 10.0f},
      {40.0f, -20.0f},
      {40.0f, -50.0f}};

    // Add finger movement - make fingers curl slightly
    double finger_curl = 15.0 * std::sin(time * 1.2);

    // Apply transformations to each landmark
    for (size_t i = 0; i < base_landmarks.size(); i++) {
      const auto & base = base_landmarks[i];

      // Apply rotation
      float x_rot = static_cast<float>(base.first * std::cos(rotation) - base.second * std::sin(rotation));
      float y_rot = static_cast<float>(base.first * std::sin(rotation) + base.second * std::cos(rotation));

      // Apply finger curl to fingertips (landmarks 4, 8, 12, 16, 20)
      if (i == 4 || i == 8 || i == 12 || i == 16 || i == 20) {
        // Move fingertips in a curling motion
        x_rot += static_cast<float>(finger_curl * (base.second < 0 ? -1 : 1));
        y_rot += static_cast<float>(finger_curl * 0.5);
      }

      // Add to center position
      landmarks.push_back({center_x + x_rot, center_y + y_rot});
    }

    return landmarks;
  }

  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr landmark_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int image_width_;
  int image_height_;
  int frame_count_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FakeHandLandmarkPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
