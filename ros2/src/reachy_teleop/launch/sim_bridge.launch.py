"""Unity bridge plus the arm teleop: everything the Unity arena needs from ROS 2."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Listens on 0.0.0.0:10000 inside the container; compose maps it to the Mac.
        # Respawn: if a message for Unity arrives just as Unity disconnects, the endpoint can
        # trip over its own sender queue and die ('NoneType' object has no attribute 'put').
        # Tutorial 6's reach node talks to Unity often enough to make that happen.
        Node(package='ros_tcp_endpoint', executable='default_server_endpoint',
             parameters=[{'ROS_IP': '0.0.0.0', 'ROS_TCP_PORT': 10000}], output='screen',
             respawn=True, respawn_delay=1.0),
        Node(package='reachy_teleop', executable='arm_lift', output='screen'),
    ])
