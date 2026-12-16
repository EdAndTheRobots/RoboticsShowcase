"""Turns the raw camera topics into light ones for Foxglove: /view/left, right, color and depth.

Started by sim.launch.py. It costs nothing until somebody opens one of those topics.
"""
import struct

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image

from .observation import STREAMS, image_to_array
from .view import Throttle, to_view

# Only ever the newest frame. Reliable, because a raw image crosses ROS 2 in dozens of pieces, and
# best effort throws the whole picture away when one goes missing.
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)


class Viewer(Node):
    def __init__(self):
        super().__init__('viewer')
        self.fps = self.declare_parameter('fps', 10.0).value
        self.shrink = self.declare_parameter('shrink', 2).value
        self.quality = self.declare_parameter('quality', 80).value
        self.outputs = {name: self.create_publisher(CompressedImage, f'/view/{name}', 1) for name in STREAMS}
        self.inputs = {}
        self.create_timer(0.5, self.follow_the_audience)
        self.get_logger().info(f'Ready: /view/{{{",".join(STREAMS)}}} at up to {self.fps:g} fps, when watched')

    def follow_the_audience(self):
        for name, output in self.outputs.items():
            watched = output.get_subscription_count() > 0
            if watched and name not in self.inputs:
                throttle = Throttle(self.fps)
                # raw: skipped frames are dropped without being unpacked
                self.inputs[name] = self.create_subscription(
                    Image, STREAMS[name][0], lambda raw, n=name, t=throttle: self.on_image(n, t, raw),
                    LATEST, raw=True)
                self.get_logger().info(f'Someone is watching /view/{name}')
            elif not watched and name in self.inputs:
                self.destroy_subscription(self.inputs.pop(name))
                self.get_logger().info(f'Nobody is watching /view/{name} any more')

    def on_image(self, name, throttle, raw):
        # A serialised Image starts with 4 bytes of preamble, then its timestamp.
        sec, nanosec = struct.unpack_from('<iI', raw, 4)
        if throttle(sec * 1_000_000_000 + nanosec):
            msg = deserialize_message(raw, Image)
            self.outputs[name].publish(to_view(image_to_array(msg), msg.header, self.shrink, self.quality))


def main():
    rclpy.init()
    node = Viewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
