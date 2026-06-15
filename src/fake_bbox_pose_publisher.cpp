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

#include <algorithm>
#include <chrono>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class FakeBboxPosePublisher : public rclcpp::Node
{
public:
  FakeBboxPosePublisher() : Node("fake_bbox_pose_publisher")
  {
    publish_rate_ = declare_parameter<double>("publish_rate", 30.0);
    image_width_ = static_cast<int>(declare_parameter<int>("image_width", 640));
    image_height_ = static_cast<int>(declare_parameter<int>("image_height", 480));
    bbox_width_ = static_cast<int>(declare_parameter<int>("bbox_width", 100));
    bbox_height_ = static_cast<int>(declare_parameter<int>("bbox_height", 300));

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("bbox_poses", 10);
    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&FakeBboxPosePublisher::publish_bbox, this));
  }

private:
  void publish_bbox()
  {
    const double center_x = static_cast<double>(image_width_) * 0.5;
    const double center_y = static_cast<double>(image_height_) * 0.5;
    const double half_width = static_cast<double>(bbox_width_) * 0.5;
    const double half_height = static_cast<double>(bbox_height_) * 0.5;

    auto poses = std::make_unique<geometry_msgs::msg::PoseArray>();
    poses->header.stamp = now();
    poses->header.frame_id = "camera_frame";

    const double x1 = center_x - half_width;
    const double y1 = center_y - half_height;
    const double x2 = center_x + half_width;
    const double y2 = center_y + half_height;
    const std::vector<std::pair<double, double>> corners = {
      {x1, y1}, {x2, y1}, {x2, y2}, {x1, y2}, {x1, y1}, {x2, y1}, {x2, y2}, {x1, y2},
    };

    poses->poses.reserve(corners.size());
    for (std::size_t i = 0; i < corners.size(); ++i) {
      const auto & corner = corners[i];
      geometry_msgs::msg::Pose pose;
      pose.position.x = corner.first;
      pose.position.y = corner.second;
      pose.position.z = 0.0;
      pose.orientation.w = 1.0;
      if (i == 0) {
        pose.orientation.x = 1.0;
        pose.orientation.y = 0.99;
      } else if (i == 1) {
        pose.orientation.x = static_cast<double>('B');
        pose.orientation.y = static_cast<double>('O');
        pose.orientation.z = static_cast<double>('X');
      }
      poses->poses.push_back(pose);
    }

    pose_pub_->publish(std::move(poses));
  }

  double publish_rate_{30.0};
  int image_width_{640};
  int image_height_{480};
  int bbox_width_{100};
  int bbox_height_{300};
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FakeBboxPosePublisher>());
  rclcpp::shutdown();
  return 0;
}
