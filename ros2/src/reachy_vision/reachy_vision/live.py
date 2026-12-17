"""Feeds Reachy 2's cameras to a consumer as they happen.

    ros2 run reachy_vision live --ros-args -p consumer:=reachy_vision.consumers:Report

If the consumer can draw, what it drew is on /view/debug. If it finds things, each one
is a geometry_msgs/PointStamped on /vision/<name>, in the torso camera's frame.
"""
import queue
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.time import Time
from geometry_msgs.msg import Point, PointStamped
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
from std_msgs.msg import Header

from .assembler import IMAGE_TOPICS, INFO_TOPICS, Assembler
from .consumers import load_consumer
from .observation import JOINTS_TOPIC
from .view import Throttle, to_view


class Live(Node):
    def __init__(self):
        super().__init__('reachy_vision')
        spec = self.declare_parameter('consumer', 'reachy_vision.consumers:Report').value
        self.consumer = load_consumer(spec)
        self.assembler = Assembler()
        self.skipped = self.seen = self.reported = 0
        self.debug = self.create_publisher(CompressedImage, '/view/debug', 1) if hasattr(self.consumer, 'draw') else None
        self.found = {}         # target name -> its publisher, made the first time it's seen
        self.throttle = Throttle(self.declare_parameter('debug_fps', 10.0).value)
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
        self.create_timer(3.0, self.say_how_it_is_going)
        self.told_at = time.monotonic()
        self.get_logger().info(f'Waiting for camera frames, feeding {spec}')
        if self.debug:
            self.get_logger().info('Open /view/debug in Foxglove to see what it sees')

    def say_how_it_is_going(self):
        now = time.monotonic()
        new, self.reported = self.seen - self.reported, self.seen
        if new:
            self.get_logger().info(f'{self.seen} frames looked at, {new / (now - self.told_at):.0f} a second')
        else:
            self.get_logger().info('No camera frames arriving. Is Unity in Play mode, or a recording playing?')
        self.told_at = now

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
                self.seen += 1
                if hasattr(self.consumer, 'targets'):
                    self.publish_targets(obs)
                if self.debug and self.debug.get_subscription_count() and self.throttle(obs.stamp_ns):
                    header = Header(stamp=Time(nanoseconds=obs.stamp_ns).to_msg(),
                                    frame_id=obs.calibration['color'].frame_id)
                    self.debug.publish(to_view(self.consumer.draw(obs), header))
            except Exception as e:      # one bad frame mustn't end the run
                self.get_logger().error(f'consumer failed on frame {obs.stamp_ns}: {e!r}')


    def publish_targets(self, obs):
        header = Header(stamp=Time(nanoseconds=obs.stamp_ns).to_msg(), frame_id=obs.calibration['color'].frame_id)
        for name, (x, y, z) in self.consumer.targets().items():
            if name not in self.found:
                self.found[name] = self.create_publisher(PointStamped, f'/vision/{name}', 10)
                self.get_logger().info(f'Found {name}: publishing it on /vision/{name}')
            self.found[name].publish(PointStamped(header=header, point=Point(x=float(x), y=float(y), z=float(z))))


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
