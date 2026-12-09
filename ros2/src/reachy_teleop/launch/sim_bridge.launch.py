"""Unity bridge plus the arm teleop: everything the Unity arena needs from ROS 2."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Listens on 0.0.0.0:10000 inside the container; compose maps it to the Mac.
        Node(package='ros_tcp_endpoint', executable='default_server_endpoint',
             parameters=[{'ROS_IP': '0.0.0.0', 'ROS_TCP_PORT': 10000}], output='screen'),
        Node(package='reachy_teleop', executable='arm_lift', output='screen'),
    ])
