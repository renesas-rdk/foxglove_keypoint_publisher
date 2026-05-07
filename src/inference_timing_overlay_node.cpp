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
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <foxglove_msgs/msg/image_annotations.hpp>
#include <foxglove_msgs/msg/text_annotation.hpp>
#include <iomanip>
#include <rclcpp/rclcpp.hpp>
#include <sstream>

// Keys are read dynamically from the DiagnosticStatus values array

class InferenceTimingOverlayNode : public rclcpp::Node
{
public:
  InferenceTimingOverlayNode() : Node("inference_timing_overlay")
  {
    // Position of the overlay text block (top-left anchor in image pixels)
    this->declare_parameter("overlay_x", 8.0);
    this->declare_parameter("overlay_y", 18.0);
    // Vertical spacing between lines (pixels)
    this->declare_parameter("line_spacing", 14.0);
    // Font size for the overlay text
    this->declare_parameter("font_size", 10.0);
    // Number of decimal places for the time values
    this->declare_parameter("decimal_places", 2);

    overlay_x_ = this->get_parameter("overlay_x").as_double();
    overlay_y_ = this->get_parameter("overlay_y").as_double();
    line_spacing_ = this->get_parameter("line_spacing").as_double();
    font_size_ = this->get_parameter("font_size").as_double();
    decimal_places_ = static_cast<int>(this->get_parameter("decimal_places").as_int());

    // Publisher: foxglove ImageAnnotations on a remappable topic
    annotation_pub_ = this->create_publisher<foxglove_msgs::msg::ImageAnnotations>(
      "/inference_timing_visualization", 10);

    // Subscriber: DiagnosticStatus carrying pre/infer/post times
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
    qos.best_effort();          // Only keep latest message
    qos.durability_volatile();  // Or use best_effort() for more aggressive dropping

    timing_sub_ = this->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
      "/inference_timing", qos,
      std::bind(&InferenceTimingOverlayNode::timing_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "InferenceTimingOverlayNode initialized");
    RCLCPP_INFO(this->get_logger(), "Subscribing to: %s", timing_sub_->get_topic_name());
    RCLCPP_INFO(this->get_logger(), "Publishing overlay to: %s", annotation_pub_->get_topic_name());
  }

private:
  foxglove_msgs::msg::TextAnnotation make_text(
    double row, const std::string & content, bool is_title)
  {
    foxglove_msgs::msg::TextAnnotation text;
    text.position.x = overlay_x_;
    text.position.y = overlay_y_ + row * line_spacing_;
    text.text = content;

    if (is_title) {
      text.text_color.r = 1.0;
      text.text_color.g = 0.9;
      text.text_color.b = 0.2;
      text.text_color.a = 1.0;
    } else {
      text.text_color.r = 1.0;
      text.text_color.g = 1.0;
      text.text_color.b = 1.0;
      text.text_color.a = 1.0;
    }

    text.background_color.r = 0.0;
    text.background_color.g = 0.0;
    text.background_color.b = 0.0;
    text.background_color.a = 0.6;

    text.font_size = font_size_;
    return text;
  }

  void timing_callback(const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg)
  {
    foxglove_msgs::msg::ImageAnnotations annotations;

    // Row 0: model title from msg->name
    annotations.texts.push_back(make_text(0.0, msg->name, true));

    float total_ms = 0.0f;
    double row = 1.0;

    for (const auto & kv : msg->values) {
      float value_ms = std::stof(kv.value);
      total_ms += value_ms;

      std::ostringstream oss;
      oss << kv.key << ": " << std::fixed << std::setprecision(decimal_places_) << value_ms;
      annotations.texts.push_back(make_text(row, oss.str(), false));
      row += 1.0;
    }

    // Total row
    {
      std::ostringstream oss;
      oss << "Total: " << std::fixed << std::setprecision(decimal_places_) << total_ms << " ms";
      annotations.texts.push_back(make_text(row, oss.str(), false));
    }

    annotation_pub_->publish(annotations);
  }

  rclcpp::Publisher<foxglove_msgs::msg::ImageAnnotations>::SharedPtr annotation_pub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr timing_sub_;

  double overlay_x_;
  double overlay_y_;
  double line_spacing_;
  double font_size_;
  int decimal_places_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<InferenceTimingOverlayNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
