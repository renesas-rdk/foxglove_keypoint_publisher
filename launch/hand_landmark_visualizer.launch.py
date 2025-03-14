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
