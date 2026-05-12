# *********************************************************************************************************************
# Copyright [2026] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
#
# The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
# and/or its licensors ("Renesas") and subject to statutory and contractual protections.
#
# Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
# display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
# purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
# SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
# WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
# NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
# INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
# OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
# be subject to different terms.
# *********************************************************************************************************************

import os

import cv2
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("foxglove_keypoint_publisher")
    test_image_path = os.path.join(pkg_dir, "config/test/hand.jpg")
    hand_config_path = os.path.join(pkg_dir, "config/poses/hand_landmarks.yaml")
    bbox_config_path = os.path.join(pkg_dir, "config/poses/bounding_box.yaml")

    image = cv2.imread(test_image_path)
    image_height, image_width, _ = image.shape

    image_topic = "/image_publisher/image_raw"
    rendered_image_topic = "/image_raw/rendered"
    keypoint_pose_topic = "/fake_hand_landmark_publisher/hand_landmarks"
    bbox_pose_topic = "/fake_bbox_pose_publisher/bbox_poses"
    keypoint_annotation_topic = "/keypoint_visualization"
    bbox_annotation_topic = "/bbox_visualization"

    image_publisher_node = Node(
        package="image_publisher",
        executable="image_publisher_node",
        name="image_publisher",
        parameters=[
            {
                "filename": test_image_path,
                "publish_rate": 30.0,
            }
        ],
        remappings=[
            ("/camera_info", "/image_publisher/camera_info"),
            ("/image_raw", image_topic),
        ],
    )

    fake_landmark_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="fake_hand_landmark_publisher",
        name="fake_hand_landmark_publisher",
        parameters=[
            {
                "publish_rate": 30.0,
                "image_width": image_width,
                "image_height": image_height,
            }
        ],
        remappings=[
            ("/hand_landmarks", keypoint_pose_topic),
        ],
        output="screen",
    )

    hand_keypoint_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="foxglove_keypoint_publisher_node",
        name="hand_keypoint_publisher",
        parameters=[
            {
                "config_file": hand_config_path,
            }
        ],
        remappings=[
            ("/keypoint_poses", keypoint_pose_topic),
            ("/keypoint_visualization", keypoint_annotation_topic),
        ],
        output="screen",
    )

    fake_bbox_pose_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="fake_bbox_pose_publisher",
        name="fake_bbox_pose_publisher",
        parameters=[
            {
                "publish_rate": 30.0,
                "image_width": image_width,
                "image_height": image_height,
                "bbox_width": 100,
                "bbox_height": 200,
            }
        ],
        remappings=[
            ("bbox_poses", bbox_pose_topic),
        ],
        output="screen",
    )

    bbox_keypoint_publisher_node = Node(
        package="foxglove_keypoint_publisher",
        executable="foxglove_keypoint_publisher_node",
        name="bbox_keypoint_publisher",
        parameters=[
            {
                "config_file": bbox_config_path,
            }
        ],
        remappings=[
            ("/keypoint_poses", bbox_pose_topic),
            ("/keypoint_visualization", bbox_annotation_topic),
        ],
        output="screen",
    )

    image_annotations_renderer_node = Node(
        package="foxglove_keypoint_publisher",
        executable="image_annotations_renderer_node",
        name="image_annotations_renderer",
        parameters=[
            {
                "image_topic": image_topic,
                "rendered_image_topic": rendered_image_topic,
                "annotation_topics": [bbox_annotation_topic, keypoint_annotation_topic],
                "max_annotation_age_ms": 250,
                "image_qos_reliability": "best_effort",
                "annotation_qos_reliability": "best_effort",
                "qos_depth": 1,
                "anti_aliasing": True,
                "render_text": True,
            }
        ],
        output="screen",
    )

    foxglove_bridge_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        parameters=[
            {
                "port": 8765,
                "capabilities": ["connectionGraph", "assets"],
                "best_effort_qos_topic_whitelist": [
                    ".*image_raw.*",
                    ".*bbox_visualization.*",
                    ".*keypoint_visualization.*",
                ],
                "min_qos_depth": 1,
                "max_qos_depth": 1,
            }
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            image_publisher_node,
            fake_landmark_publisher_node,
            hand_keypoint_publisher_node,
            fake_bbox_pose_publisher_node,
            bbox_keypoint_publisher_node,
            image_annotations_renderer_node,
            foxglove_bridge_node,
        ]
    )
