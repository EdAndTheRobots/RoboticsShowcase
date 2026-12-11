"""Feeds a recording to a consumer: same Observations as live, every frame, as fast as it can take them.

    ros2 run reachy_vision replay /recordings/my_bag [module:Consumer]
"""
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from .assembler import ALL_TOPICS, Assembler
from .observation import JOINTS_TOPIC
from .consumers import load_consumer


def messages(bag, topics=ALL_TOPICS):
    """Yields (topic, message, raw bytes) in recorded order."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        yield topic, deserialize_message(data, types[topic]), data


def observations(bag, assembler=None):
    assembler = assembler or Assembler(max_pending=None, joints_kept=None)
    # Joints first: an image's matching joint reading may have been recorded just after it.
    for topic, msg, _ in messages(bag, [JOINTS_TOPIC]):
        assembler.add(topic, msg)
    for topic, msg, _ in messages(bag, [t for t in ALL_TOPICS if t != JOINTS_TOPIC]):
        yield from assembler.add(topic, msg)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    consumer = load_consumer(sys.argv[2] if len(sys.argv) > 2 else 'reachy_vision.consumers:Report')
    for obs in observations(sys.argv[1]):
        consumer(obs)
    if hasattr(consumer, 'finish'):
        print(consumer.finish())
