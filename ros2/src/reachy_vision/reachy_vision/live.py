"""Feeds Reachy 2's cameras to a consumer as they happen.

    ros2 run reachy_vision live --ros-args -p consumer:=reachy_vision.consumers:Report
"""
import queue
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, Image, JointState

from .assembler import IMAGE_TOPICS, INFO_TOPICS, Assembler
from .consumers import load_consumer
from .observation import JOINTS_TOPIC


class Live(Node):
    def __init__(self):
        super().__init__('reachy_vision')
        spec = self.declare_parameter('consumer', 'reachy_vision.consumers:Report').value
        self.consumer = load_consumer(spec)
        self.assembler = Assembler()
        self.skipped = 0
        # The consumer gets its own thread and a tiny queue: a slow model sees fewer frames,
        # always fresh ones, and never holds up the robot.
        self.inbox = queue.Queue(maxsize=2)

        qos = QoSProfile(depth=10)
        for topic in IMAGE_TOPICS:
            self.create_subscription(Image, topic, lambda m, t=topic: self.on_message(t, m), qos)
        for topic in INFO_TOPICS:
            self.create_subscription(CameraInfo, topic, lambda m, t=topic: self.on_message(t, m), qos)
        self.create_subscription(JointState, JOINTS_TOPIC, lambda m: self.on_message(JOINTS_TOPIC, m), 50)
        threading.Thread(target=self.consume, daemon=True).start()
        self.get_logger().info(f'Waiting for camera frames, feeding {spec}')

    def on_message(self, topic, msg):
        for obs in self.assembler.add(topic, msg):
            try:
                self.inbox.put_nowait(obs)
            except queue.Full:
                self.skipped += 1

    def consume(self):
        while True:
            obs = self.inbox.get()
            try:
                self.consumer(obs)
            except Exception as e:      # one bad frame mustn't end the run
                self.get_logger().error(f'consumer failed on frame {obs.stamp_ns}: {e!r}')


def main():
    rclpy.init()
    node = Live()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if hasattr(node.consumer, 'finish'):
            print(node.consumer.finish())
        print(f'{node.skipped} skipped because the consumer was busy, '
              f'{node.assembler.incomplete} incomplete')
        node.destroy_node()
        rclpy.try_shutdown()
