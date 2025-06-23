# *********************************************************************************************************************
# Copyright [2025] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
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
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import cv2

def generate_launch_description():
    # Get test image path
    pkg_dir = get_package_share_directory('foxglove_keypoint_publisher')
    test_image_path = os.path.join(pkg_dir, 'config/test/hand.jpg')

    # Get pose config path
    hand_config_path = os.path.join(pkg_dir, 'config/poses/hand_landmarks.yaml')

    # Get image size
    image = cv2.imread(test_image_path)
    image_height, image_width, _ = image.shape

    # Create image publisher node
    image_publisher_node = Node(
        package='image_publisher',
        executable='image_publisher_node',
        name='image_publisher',
        parameters=[{
            'filename': test_image_path,
            'publish_rate': 1.0
        }],
        remappings=[
            ('/camera_info', '/image_publisher/camera_info'),
            ('/image_raw', '/image_publisher/image_raw'),
        ]
    )

    # Create a fake hand landmark publisher
    fake_landmark_publisher = Node(
        package='foxglove_keypoint_publisher',
        executable='fake_hand_landmark_publisher',
        name='fake_hand_landmark_publisher',
        parameters=[{
            'publish_rate': 30.0,
            'image_width': image_width,
            'image_height': image_height
        }],
        remappings=[
            ('/hand_landmarks', '/fake_hand_landmark_publisher/hand_landmarks')
        ],
        output='screen'
    )

    # Add foxglove keypoint publisher node with only the config file
    foxglove_keypoint_publisher_node = Node(
        package='foxglove_keypoint_publisher',
        executable='foxglove_keypoint_publisher_node',
        name='foxglove_keypoint_publisher',
        parameters=[{
            'config_file': hand_config_path,
        }],
        remappings=[
            ('/keypoint_poses', '/fake_hand_landmark_publisher/hand_landmarks'),
            ('/keypoint_visualization', '/keypoint_visualization')
        ],
        output='screen'
    )

    # Create and return launch description
    return LaunchDescription([
        image_publisher_node,
        fake_landmark_publisher,
        foxglove_keypoint_publisher_node
    ])
