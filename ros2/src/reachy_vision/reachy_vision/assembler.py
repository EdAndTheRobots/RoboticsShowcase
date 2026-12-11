"""Turns separate ROS messages into complete Observations.

The sim stamps every image from one firing of the cameras identically, so matching is an
exact comparison: no "close enough" windows that could quietly pair the wrong frames.
"""
from collections import OrderedDict, deque

from .observation import JOINTS_TOPIC, STREAMS, Calibration, Observation, image_to_array, stamp_to_ns

IMAGE_TOPICS = {image: name for name, (image, _) in STREAMS.items()}
INFO_TOPICS = {info: name for name, (_, info) in STREAMS.items()}
ALL_TOPICS = [*IMAGE_TOPICS, *INFO_TOPICS, JOINTS_TOPIC]


class Assembler:
    def __init__(self, max_pending=30, joints_kept=100):
        # Live, old half-finished sets are thrown out to keep up. None: wait for ever, which is
        # right for a recording, where one camera's frames can sit well behind another's.
        self.max_pending = max_pending
        self.pending = OrderedDict()            # stamp -> {stream: array}
        self.calibration = {}
        self.joints = deque(maxlen=joints_kept)         # (stamp, {name: position})
        self.incomplete = 0                     # frame sets given up on

    def add(self, topic, msg):
        """Feed one message in. Returns the Observations it completed, usually none or one."""
        if topic in INFO_TOPICS:
            name = INFO_TOPICS[topic]
            if name not in self.calibration:
                self.calibration[name] = Calibration.from_msg(msg)
                return self._drain()
        elif topic == JOINTS_TOPIC:
            self.joints.append((stamp_to_ns(msg.header.stamp), dict(zip(msg.name, msg.position))))
        elif topic in IMAGE_TOPICS:
            stamp = stamp_to_ns(msg.header.stamp)
            self.pending.setdefault(stamp, {})[IMAGE_TOPICS[topic]] = image_to_array(msg)
            return self._drain()
        return []

    def _drain(self):
        done = []
        if len(self.calibration) == len(STREAMS):
            for stamp in [s for s, p in self.pending.items() if len(p) == len(STREAMS)]:
                # Anything older than a complete set is never going to be completed.
                while next(iter(self.pending)) != stamp:
                    self.pending.popitem(last=False)
                    self.incomplete += 1
                done.append(self._finish(stamp, self.pending.pop(stamp)))
        while self.max_pending is not None and len(self.pending) > self.max_pending:
            self.pending.popitem(last=False)
            self.incomplete += 1
        return done

    def _finish(self, stamp, images):
        joint_stamp, joints = stamp, {}
        for s, j in self.joints:                # the last reading from at or before the images
            if s <= stamp:
                joint_stamp, joints = s, j
        return Observation(stamp_ns=stamp, calibration=dict(self.calibration), joints=joints,
                           joints_age_ns=stamp - joint_stamp, **images)
