"""Things that look at Observations. A consumer is any class with

    __call__(self, obs)   one Observation
    finish(self)          optional: called at the end, returns a summary string

Name yours on the command line and it gets fed, live or from a recording:

    ros2 run reachy_vision live   --ros-args -p consumer:=my_package.my_module:MyModel
    ros2 run reachy_vision replay /recordings/my_bag my_package.my_module:MyModel
"""
import importlib

import numpy as np


def load_consumer(spec):
    module, _, name = spec.partition(':')
    return getattr(importlib.import_module(module), name)()


class Report:
    """The default: prints a line a second of simulated time, so you can see it's alive."""

    def __init__(self):
        self.count, self.next_print, self.first, self.last = 0, 0, None, None

    def __call__(self, obs):
        self.count += 1
        self.first = self.first or obs.stamp_ns
        self.last = obs.stamp_ns
        if obs.stamp_ns < self.next_print:
            return
        self.next_print = obs.stamp_ns + 1_000_000_000
        valid = np.count_nonzero(obs.depth) / obs.depth.size
        print(f'frame {self.count:5d}  t={obs.stamp_ns / 1e9:.3f}  '
              f'left {obs.left.shape} mean {obs.left.mean():5.1f}  color {obs.color.shape}  '
              f'depth {valid:4.0%} valid, median {np.nanmedian(obs.depth_m):.2f} m  '
              f'joints {len(obs.joints)} ({obs.joints_age_ns / 1e6:.0f} ms older)', flush=True)

    def finish(self):
        seconds = ((self.last or 0) - (self.first or 0)) / 1e9
        rate = (self.count - 1) / seconds if seconds > 0 else 0
        return f'{self.count} observations over {seconds:.1f} s ({rate:.1f} per second)'


class RedCube:
    """The smallest useful evaluation: where is the red cube, according to the torso camera?

    Colour finds it, depth measures it, calibration turns both into metres. Wrong answers
    here mean a wrong camera, so it doubles as an end-to-end check.
    """

    def __init__(self):
        self.positions = []

    def __call__(self, obs):
        r, g, b = (obs.color[:, :, i].astype(int) for i in range(3))
        red = (r > 90) & (r > 2 * g) & (r > 2 * b) & (obs.depth > 0)
        if np.count_nonzero(red) < 50:
            return
        vs, us = np.nonzero(red)
        points = [obs.point_at(u, v) for u, v in zip(us[::20], vs[::20])]
        self.positions.append(np.median(points, axis=0))

    def finish(self):
        if not self.positions:
            return 'never saw the red cube'
        p = np.array(self.positions)
        x, y, z = np.median(p, axis=0)
        jitter = p.std(axis=0).max() * 1000
        return (f'red cube seen in {len(p)} frames at x={x:+.3f} y={y:+.3f} z={z:.3f} m '
                f'in the torso camera frame, jitter {jitter:.1f} mm')
