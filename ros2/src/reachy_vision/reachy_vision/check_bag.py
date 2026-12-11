"""Is this recording fit to evaluate a robot with? Exits 1 if not.

    ros2 run reachy_vision check_bag /recordings/my_bag

Also prints a fingerprint of every pixel and timestamp, so an evaluation can prove which data
it was run on. One changed pixel changes it: to compare two runs, use `compare`.
"""
import hashlib
import sys

import numpy as np

from .assembler import IMAGE_TOPICS, INFO_TOPICS
from .observation import ENCODINGS, stamp_to_ns
from .replay import messages


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    images = {name: {} for name in IMAGE_TOPICS.values()}     # stream -> {stamp: digest}
    infos = {name: set() for name in INFO_TOPICS.values()}
    problems, total = [], 0

    for topic, msg, raw in messages(sys.argv[1], [*IMAGE_TOPICS, *INFO_TOPICS]):
        stamp = stamp_to_ns(msg.header.stamp)
        if topic in INFO_TOPICS:
            infos[INFO_TOPICS[topic]].add(stamp)
            continue
        name = IMAGE_TOPICS[topic]
        total += len(raw)
        dtype, channels = ENCODINGS[msg.encoding]
        if len(msg.data) != msg.height * msg.width * channels * np.dtype(dtype).itemsize:
            problems.append(f'{name}: {len(msg.data)} bytes is the wrong size for {msg.width}x{msg.height} {msg.encoding}')
        if stamp in images[name]:
            problems.append(f'{name}: two images stamped {stamp}')
        images[name][stamp] = hashlib.sha256(msg.data).digest()

    complete = sorted(set.intersection(*(set(s) for s in images.values())))
    every = set.union(*(set(s) for s in images.values()))
    for name, seen in images.items():
        # Recording starts and stops mid-frame, so a ragged first and last set is normal.
        inside = [s for s in every if complete and complete[0] <= s <= complete[-1]]
        missing = len([s for s in inside if s not in seen])
        no_info = len([s for s in seen if s in complete and s not in infos[name]])
        print(f'{name:6s} {len(seen):6d} images, {missing} missing, {no_info} without calibration')
        if missing or no_info:
            problems.append(f'{name}: {missing} missing images, {no_info} without calibration')

    if len(complete) < 2:
        problems.append('fewer than two complete frame sets')
    else:
        gaps = np.diff(complete) / 1e6
        period = np.median(gaps)
        dropped = int(np.sum(np.rint(gaps / period) - 1))
        print(f'{len(complete)} complete sets over {(complete[-1] - complete[0]) / 1e9:.2f} s: '
              f'{1e9 * (len(complete) - 1) / (complete[-1] - complete[0]):.2f} fps, '
              f'gaps {gaps.min():.0f} to {gaps.max():.0f} ms, {dropped} dropped, {total / 1e9:.2f} GB of images')
        if dropped:
            problems.append(f'{dropped} frame sets dropped')
        h = hashlib.sha256()
        for s in complete:
            h.update(str(s).encode())
            for name in sorted(images):
                h.update(images[name][s])
        print(f'fingerprint {h.hexdigest()[:16]}')

    for p in problems:
        print('PROBLEM', p)
    print('NOT FIT FOR EVALUATION' if problems else 'OK')
    sys.exit(1 if problems else 0)
