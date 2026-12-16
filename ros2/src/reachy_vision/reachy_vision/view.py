"""Pictures for people. Small JPEGs, a few a second, made only while someone is watching.

Code gets the raw images. Eyes don't need them: at the default settings a camera shrinks from
about 80 MB a second to well under 1 MB. Nothing here is recorded or evaluated.
"""
import io

import numpy as np
from PIL import Image
from sensor_msgs.msg import CompressedImage

NEAR, FAR = 0.3, 2.5        # metres covered by the depth colours


def _depth_colours():
    """One RGB colour for every possible millimetre value: yellow is near, violet is far."""
    stops = np.array([[253, 231, 37], [94, 201, 98], [33, 145, 140], [59, 82, 139], [68, 1, 84]])
    t = np.clip((np.arange(65536) / 1000 - NEAR) / (FAR - NEAR), 0, 1) * (len(stops) - 1)
    table = np.stack([np.interp(t, range(len(stops)), stops[:, c]) for c in range(3)], axis=1)
    table[0] = 0            # 0 mm means "no reading", shown black
    return table.astype(np.uint8)


DEPTH_COLOURS = _depth_colours()


class Throttle:
    """Lets through one frame per 1/fps of camera time.

    It looks at the time slot a frame falls in, so as long as no frames go missing, every
    camera picks the same instants.
    """

    def __init__(self, fps):
        self.period, self.slot = int(1e9 / fps), None

    def __call__(self, stamp_ns):
        slot = stamp_ns // self.period
        if slot == self.slot:
            return False
        self.slot = slot        # "different", not "later": a replayed recording goes back in time
        return True


def to_view(array, header, shrink=2, quality=80):
    """Image array (RGB, or depth in millimetres) -> a small JPEG message."""
    if array.ndim == 2:
        # Colour after shrinking: averaging two depths would invent a surface between them.
        picture = Image.fromarray(DEPTH_COLOURS[array[::shrink, ::shrink]])
    else:
        picture = Image.fromarray(array).reduce(shrink)
    out = io.BytesIO()
    picture.save(out, 'JPEG', quality=quality)
    return CompressedImage(header=header, format='jpeg', data=out.getvalue())
