"""Launch the depth -> point cloud + RANSAC node.
ros2 launch depth_pointcloud depth.launch.py \
    rgb_topic:=/camera depth_topic:=/depth_camera camera_info_topic:=/camera_info
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    rgb = LaunchConfiguration("rgb_topic")
    depth = LaunchConfiguration("depth_topic")
    cinfo = LaunchConfiguration("camera_info_topic")
    frame = LaunchConfiguration("frame_id")
    stride = LaunchConfiguration("pixel_stride")

    return LaunchDescription(
        [
            DeclareLaunchArgument("rgb_topic", default_value="/camera"),
            DeclareLaunchArgument("depth_topic", default_value="/depth_camera"),
            DeclareLaunchArgument("camera_info_topic", default_value="/camera_info"),
            DeclareLaunchArgument("frame_id", default_value="camera_link"),
            DeclareLaunchArgument("pixel_stride", default_value="4"),
            Node(
                package="depth_pointcloud",
                executable="pointcloud_node",
                name="depth_pointcloud",
                output="screen",
                parameters=[
                    {
                        "rgb_topic": rgb,
                        "depth_topic": depth,
                        "camera_info_topic": cinfo,
                        "frame_id": frame,
                        "pixel_stride": stride,
                    }
                ],
            ),
        ]
    )
