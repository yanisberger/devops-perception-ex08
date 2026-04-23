"""Launch the YOLO detector. Pass args e.g.:
ros2 launch yolo_detector yolo.launch.py image_topic:=/camera model_name:=yolov8n.pt
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    image_topic = LaunchConfiguration("image_topic")
    model_name = LaunchConfiguration("model_name")
    conf_thr = LaunchConfiguration("confidence_threshold")
    device = LaunchConfiguration("device")

    return LaunchDescription(
        [
            DeclareLaunchArgument("image_topic", default_value="/camera"),
            DeclareLaunchArgument("model_name", default_value="yolov8n.pt"),
            DeclareLaunchArgument("confidence_threshold", default_value="0.35"),
            DeclareLaunchArgument("device", default_value="cpu"),
            Node(
                package="yolo_detector",
                executable="yolo_node",
                name="yolo_detector",
                output="screen",
                parameters=[
                    {
                        "image_topic": image_topic,
                        "model_name": model_name,
                        "confidence_threshold": conf_thr,
                        "device": device,
                    }
                ],
            ),
        ]
    )
