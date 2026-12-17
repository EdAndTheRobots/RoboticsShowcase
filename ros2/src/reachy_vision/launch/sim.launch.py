"""Everything the Unity arena needs from ROS 2: the bridge, the arms, the cameras, and a window to watch through."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from reachy_vision.observation import STREAMS

URDF = '/robot/reachy2.urdf'     # mounted by compose.yaml


def generate_launch_description():
    bridge = os.path.join(get_package_share_directory('reachy_teleop'), 'launch', 'sim_bridge.launch.py')
    nodes = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(bridge)),
        Node(package='frame_bridge', executable='frame_bridge', output='screen',
             parameters=[{'image_topics': [image for image, _ in STREAMS.values()],
                          'info_topics': [info for _, info in STREAMS.values()]}]),
        Node(package='reachy_vision', executable='viewer', output='screen'),
        # Foxglove connects here. It may look at these topics and publish nothing. The raw images
        # stay off the list: one click on them would pull 80 MB a second into a browser.
        Node(package='foxglove_bridge', executable='foxglove_bridge', output='screen',
             parameters=[{'port': 8765,
                          'topic_whitelist': ['/view/.*', '/vision/.*', '/reach/.*', '/reachy/joint_states', '/reachy/joint_commands'],
                          'capabilities': ['connectionGraph'],
                          'sysinfo': False}]),
    ]
    if os.path.exists(URDF):
        # URDF + joint angles -> where every camera is, on /tf.
        with open(URDF) as f:
            nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                              # On the sim's clock: it starts over each run, and this node must notice
                              parameters=[{'robot_description': f.read(), 'use_sim_time': True}],
                              remappings=[('joint_states', '/reachy/joint_states')]))
    return LaunchDescription(nodes)
