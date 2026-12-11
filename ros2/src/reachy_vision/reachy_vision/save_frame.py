"""Saves one Observation from a recording as pictures, to look at.

    ros2 run reachy_vision save_frame /recordings/my_bag /recordings/pictures [frame number]
"""
import os
import sys

import numpy as np
from PIL import Image

from .observation import rectify
from .replay import observations


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    bag, out = sys.argv[1:3]
    number = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    obs = next((o for i, o in enumerate(observations(bag)) if i == number), None)
    if obs is None:
        sys.exit(f'{bag} has no frame {number}')
    os.makedirs(out, exist_ok=True)

    def save(name, array):
        Image.fromarray(array).save(os.path.join(out, name + '.png'))

    for eye in ('left', 'right'):
        raw = getattr(obs, eye)
        save(eye, raw)
        save(eye + '_rectified', rectify(raw, obs.calibration[eye]))
    save('color', obs.color)
    near, far = 0.3, 2.5
    grey = np.clip((far - obs.depth_m) / (far - near), 0.1, 1) * 255
    save('depth', np.nan_to_num(grey).astype(np.uint8))
    np.savez_compressed(os.path.join(out, 'observation.npz'), left=obs.left, right=obs.right,
                        color=obs.color, depth=obs.depth, stamp_ns=obs.stamp_ns)
    print(f'saved frame {number} (t={obs.stamp_ns / 1e9:.3f}) to {out}')
