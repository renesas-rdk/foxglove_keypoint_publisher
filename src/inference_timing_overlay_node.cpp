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

// Keys expected in the DiagnosticStatus values array (from encode_inference_timing_diagnostic)
static constexpr const char * KEY_PREPROCESS = "Preprocess Time (ms)";
static constexpr const char * KEY_INFERENCE = "Inference Time (ms)";
static constexpr const char * KEY_POSTPROCESS = "Postprocess Time (ms)";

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
    decimal_places_ = this->get_parameter("decimal_places").as_int();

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
  void timing_callback(const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg)
  {
    float preprocess_ms = 0.0f;
    float inference_ms = 0.0f;
    float postprocess_ms = 0.0f;

    for (const auto & kv : msg->values) {
      if (kv.key == KEY_PREPROCESS) {
        preprocess_ms = std::stof(kv.value);
      } else if (kv.key == KEY_INFERENCE) {
        inference_ms = std::stof(kv.value);
      } else if (kv.key == KEY_POSTPROCESS) {
        postprocess_ms = std::stof(kv.value);
      }
    }

    float total_ms = preprocess_ms + inference_ms + postprocess_ms;

    foxglove_msgs::msg::ImageAnnotations annotations;

    // Helper to build a text annotation at a given row offset
    auto make_text = [&](double row, const std::string & content, bool is_title) {
      foxglove_msgs::msg::TextAnnotation text;
      text.position.x = overlay_x_;
      text.position.y = overlay_y_ + row * line_spacing_;
      text.text = content;

      if (is_title) {
        // Yellow title
        text.text_color.r = 1.0;
        text.text_color.g = 0.9;
        text.text_color.b = 0.2;
        text.text_color.a = 1.0;
      } else {
        // White body text
        text.text_color.r = 1.0;
        text.text_color.g = 1.0;
        text.text_color.b = 1.0;
        text.text_color.a = 1.0;
      }

      // Semi-transparent dark background for readability
      text.background_color.r = 0.0;
      text.background_color.g = 0.0;
      text.background_color.b = 0.0;
      text.background_color.a = 0.6;

      text.font_size = font_size_;
      return text;
    };

    // Row 0: model title from msg->name
    annotations.texts.push_back(make_text(0.0, msg->name, true));

    // Rows 1-4: timing values
    struct Line
    {
      std::string label;
      float value_ms;
    };

    std::vector<Line> lines = {
      {"Pre:   ", preprocess_ms},
      {"Infer: ", inference_ms},
      {"Post:  ", postprocess_ms},
      {"Total: ", total_ms},
    };

    for (size_t i = 0; i < lines.size(); ++i) {
      std::ostringstream oss;
      oss << lines[i].label << std::fixed << std::setprecision(decimal_places_) << lines[i].value_ms
          << " ms";
      annotations.texts.push_back(make_text(static_cast<double>(i + 1), oss.str(), false));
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
