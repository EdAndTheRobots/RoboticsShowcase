"""Things that look at Observations. A consumer is any class with

    __call__(self, obs)   one Observation
    finish(self)          optional: called at the end, returns a summary string
    draw(self, obs)       optional: an RGB picture of what it made of that Observation.
                          Live only, and only while someone is watching /view/debug
    targets(self)         optional: {name: (x, y, z)} found in the latest Observation, in metres
                          in the torso camera's optical frame. Live publishes each one as a
                          geometry_msgs/PointStamped on /vision/<name>, for robot code to act on

Name yours on the command line and it gets fed, live or from a recording:

    ros2 run reachy_vision live   --ros-args -p consumer:=my_package.my_module:MyModel
    ros2 run reachy_vision replay /recordings/my_bag my_package.my_module:MyModel
"""
import importlib

import numpy as np
from PIL import Image, ImageDraw, ImageFont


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

    Depth only sees the near faces, so the middle of the red pixels lies on the cube's skin,
    not at its centre. Knowing how big the cube is, we push that point half a cube further
    along the line of sight: the centre is what a hand has to reach for.
    """

    def __init__(self, size=0.05):
        self.size = size        # edge length in metres
        self.positions = []     # estimated centres, one per frame it was seen in
        self.found = None       # in the latest frame: (box in pixels, centre in metres)

    def __call__(self, obs):
        self.found = None
        r, g, b = (obs.color[:, :, i].astype(int) for i in range(3))
        red = (r > 90) & (r > 2 * g) & (r > 2 * b) & (obs.depth > 0)
        if np.count_nonzero(red) < 50:
            return
        vs, us = np.nonzero(red)
        points = [obs.point_at(u, v) for u, v in zip(us[::20], vs[::20])]
        skin = np.median(points, axis=0)
        centre = skin + skin / np.linalg.norm(skin) * self.size / 2
        self.positions.append(centre)
        # Percentiles, so that one stray red pixel can't stretch the box across the picture.
        (left, right), (top, bottom) = (np.percentile(a, (1, 99)) for a in (us, vs))
        self.found = (left, top, right, bottom), centre

    def targets(self):
        return {} if self.found is None else {'red_cube': self.found[1]}

    def draw(self, obs):
        picture = Image.fromarray(obs.color)        # a copy: the Observation stays untouched
        pen, font = ImageDraw.Draw(picture), ImageFont.load_default(size=32)
        if self.found is None:
            pen.text((24, 20), 'no red cube', fill='white', font=font, stroke_width=3, stroke_fill='black')
        else:
            (left, top, right, bottom), (x, y, z) = self.found
            pen.rectangle((left - 8, top - 8, right + 8, bottom + 8), outline=(0, 255, 120), width=5)
            label = f'red cube  x={x:+.2f} y={y:+.2f} z={z:.2f} m'
            # Keep the label in the picture, even for a cube near its edge.
            at = (min(left - 8, picture.width - pen.textlength(label, font=font) - 8), max(top - 54, 8))
            pen.text(at, label, fill=(0, 255, 120), font=font, stroke_width=3, stroke_fill='black')
        return np.asarray(picture)

    def finish(self):
        if not self.positions:
            return 'never saw the red cube'
        p = np.array(self.positions)
        x, y, z = np.median(p, axis=0)
        jitter = p.std(axis=0).max() * 1000
        return (f'red cube seen in {len(p)} frames, centre at x={x:+.3f} y={y:+.3f} z={z:.3f} m '
                f'in the torso camera frame, jitter {jitter:.1f} mm')
