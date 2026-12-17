"""Eyes and arm together: find the red cube with the torso camera, then reach for it.

    ros2 launch reachy_arm reach.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # The camera half: RedCube looks at every frame and publishes what it finds on
        # /vision/red_cube (and draws it on /view/debug for Foxglove).
        Node(package='reachy_vision', executable='live', output='screen',
             parameters=[{'consumer': 'reachy_vision.consumers:RedCube'}]),
        # The arm half. On the sim's clock, like robot_state_publisher, so TF lines up.
        Node(package='reachy_arm', executable='reach', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
