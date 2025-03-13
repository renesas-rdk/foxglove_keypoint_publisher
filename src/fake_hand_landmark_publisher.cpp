#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>
#include <std_msgs/msg/header.hpp>
#include <cmath>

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
    image_width_ = this->get_parameter("image_width").as_int();
    image_height_ = this->get_parameter("image_height").as_int();

    // Create publisher for hand landmarks
    landmark_pub_ = this->create_publisher<vision_msgs::msg::Detection2DArray>("hand_landmarks", 10);

    // Create timer for publishing
    timer_ = this->create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / publish_rate)),
                                     std::bind(&FakeHandLandmarkPublisher::publish_fake_landmarks, this));

    RCLCPP_INFO(this->get_logger(), "FakeHandLandmarkPublisher initialized");
    RCLCPP_INFO(this->get_logger(), "Publishing to topic: %s", landmark_pub_->get_topic_name());
    RCLCPP_INFO(this->get_logger(), "Publishing rate: %.2f Hz", publish_rate);
    RCLCPP_INFO(this->get_logger(), "Image dimensions: %d x %d", image_width_, image_height_);
  }

private:
  void publish_fake_landmarks()
  {
    // Create the detection array message
    auto detection_array = std::make_unique<vision_msgs::msg::Detection2DArray>();
    detection_array->header.stamp = this->now();
    detection_array->header.frame_id = "camera_frame";

    // Create a hand detection
    vision_msgs::msg::Detection2D hand_detection;
    hand_detection.header = detection_array->header;
    hand_detection.id = "hand_detection";

    // Set bounding box center and size - centered in the image with some size
    hand_detection.bbox.center.position.x = image_width_ / 2.0;
    hand_detection.bbox.center.position.y = image_height_ / 2.0;
    hand_detection.bbox.center.theta = 0.0;
    hand_detection.bbox.size_x = image_width_ * 0.5;   // 50% of image width
    hand_detection.bbox.size_y = image_height_ * 0.5;  // 50% of image height

    // Generate hand landmark coordinates
    std::vector<std::pair<float, float>> landmarks = create_hand_landmarks();

    // Add each landmark as a result hypothesis
    for (size_t i = 0; i < landmarks.size(); ++i)
    {
      vision_msgs::msg::ObjectHypothesisWithPose landmark;
      landmark.hypothesis.class_id = "landmark_" + std::to_string(i);
      landmark.hypothesis.score = 0.9;
      landmark.pose.pose.position.x = landmarks[i].first;
      landmark.pose.pose.position.y = landmarks[i].second;
      landmark.pose.pose.position.z = 0.0;
      landmark.pose.pose.orientation.w = 1.0;  // Identity quaternion

      hand_detection.results.push_back(landmark);
    }

    // Add the detection to the array
    detection_array->detections.push_back(hand_detection);

    // Publish the detection array
    landmark_pub_->publish(std::move(detection_array));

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
    float center_x = image_width_ / 2.0 + wave_x;
    float center_y = image_height_ / 2.0 + wave_y;

    // Create a base set of landmarks for the hand
    std::vector<std::pair<float, float>> base_landmarks = {
        // Wrist
        { 0.0f, 70.0f },

        // Thumb (landmarks 1-4)
        { -40.0f, 50.0f },
        { -45.0f, 30.0f },
        { -50.0f, 10.0f },
        { -55.0f, -10.0f },

        // Index finger (landmarks 5-8)
        { -20.0f, 30.0f },
        { -20.0f, 0.0f },
        { -20.0f, -30.0f },
        { -20.0f, -60.0f },

        // Middle finger (landmarks 9-12)
        { 0.0f, 30.0f },
        { 0.0f, 0.0f },
        { 0.0f, -30.0f },
        { 0.0f, -70.0f },

        // Ring finger (landmarks 13-16)
        { 20.0f, 30.0f },
        { 20.0f, 0.0f },
        { 20.0f, -30.0f },
        { 20.0f, -60.0f },

        // Pinky (landmarks 17-20)
        { 40.0f, 40.0f },
        { 40.0f, 10.0f },
        { 40.0f, -20.0f },
        { 40.0f, -50.0f }
    };

    // Add finger movement - make fingers curl slightly
    double finger_curl = 15.0 * std::sin(time * 1.2);

    // Apply transformations to each landmark
    for (size_t i = 0; i < base_landmarks.size(); i++) {
        const auto& base = base_landmarks[i];

        // Apply rotation
        float x_rot = base.first * std::cos(rotation) - base.second * std::sin(rotation);
        float y_rot = base.first * std::sin(rotation) + base.second * std::cos(rotation);

        // Apply finger curl to fingertips (landmarks 4, 8, 12, 16, 20)
        if (i == 4 || i == 8 || i == 12 || i == 16 || i == 20) {
            // Move fingertips in a curling motion
            x_rot += finger_curl * (base.second < 0 ? -1 : 1);
            y_rot += finger_curl * 0.5;
        }

        // Add to center position
        landmarks.push_back({ center_x + x_rot, center_y + y_rot });
    }

    return landmarks;
  }

  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr landmark_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int image_width_;
  int image_height_;
  int frame_count_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FakeHandLandmarkPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
