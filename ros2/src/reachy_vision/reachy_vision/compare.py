"""How alike are two recordings of the same lockstep run? Exits 1 if timestamps or sets differ.

    ros2 run reachy_vision compare /recordings/run_a /recordings/run_b

Expect identical, or nearly: GPUs don't promise to break a tie between two surfaces the same
way twice, so a pixel or three on the line where walls meet may change.
"""
import sys
from itertools import zip_longest

import numpy as np

from .observation import STREAMS
from .replay import observations


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    sets = total = different = 0
    worst = 0
    for a, b in zip_longest(observations(sys.argv[1]), observations(sys.argv[2])):
        if a is None or b is None:
            sys.exit(f'DIFFERENT: one recording ends after {sets} frame sets, the other goes on')
        if a.stamp_ns != b.stamp_ns:
            sys.exit(f'DIFFERENT: frame set {sets} is stamped {a.stamp_ns} in one, {b.stamp_ns} in the other')
        sets += 1
        for name in STREAMS:
            x, y = getattr(a, name), getattr(b, name)
            total += x.shape[0] * x.shape[1]
            if not np.array_equal(x, y):
                gap = np.abs(x.astype(np.int32) - y).reshape(*x.shape[:2], -1).max(axis=2)
                different += np.count_nonzero(gap)
                worst = max(worst, int(gap.max()))
    print(f'{sets} frame sets, same timestamps, {different} of {total:,} pixels differ'
          + (f' (by {worst} at most)' if different else ''))
