"""What Reachy 2 saw at one instant, as numpy arrays.

This file is the contract between the robot and any ML or evaluation code. Whether the
pixels came from Unity, a recording or (one day) the real robot, they arrive as an
Observation. It imports no ROS, so it can be tested and used anywhere.
"""
from dataclasses import dataclass, field

import numpy as np

# Our name for each stream -> (image topic, calibration topic), as on the real Reachy 2.
STREAMS = {
    'left': ('/teleop_camera/left_image/image_raw', '/teleop_camera/left_image/image_raw/camera_info'),
    'right': ('/teleop_camera/right_image/image_raw', '/teleop_camera/right_image/image_raw/camera_info'),
    'color': ('/camera/color/image_raw', '/camera/color/camera_info'),
    'depth': ('/camera/depth/image_raw', '/camera/depth/camera_info'),
}
JOINTS_TOPIC = '/reachy/joint_states'


@dataclass(frozen=True)
class Calibration:
    frame_id: str
    width: int
    height: int
    model: str          # 'equidistant' (fisheye) or 'rational_polynomial'
    d: np.ndarray       # distortion coefficients
    k: np.ndarray       # 3x3 intrinsics
    p: np.ndarray       # 3x4 projection of the rectified image

    @classmethod
    def from_msg(cls, m):
        return cls(m.header.frame_id, m.width, m.height, m.distortion_model,
                   np.array(m.d), np.array(m.k).reshape(3, 3), np.array(m.p).reshape(3, 4))


@dataclass
class Observation:
    stamp_ns: int
    left: np.ndarray            # head, left eye   (720, 960, 3) uint8 RGB, raw fisheye
    right: np.ndarray           # head, right eye  (720, 960, 3) uint8 RGB, raw fisheye
    color: np.ndarray           # torso            (720, 1280, 3) uint8 RGB
    depth: np.ndarray           # torso            (720, 1280) uint16 millimetres, 0 = no reading
    calibration: dict = field(default_factory=dict)     # stream name -> Calibration
    joints: dict = field(default_factory=dict)          # joint name -> radians
    joints_age_ns: int = 0      # how much older than the images the joint reading is

    @property
    def depth_m(self):
        """Depth in metres, with NaN wherever the camera had no reading."""
        d = self.depth.astype(np.float32) / 1000
        d[self.depth == 0] = np.nan
        return d

    def point_at(self, u, v):
        """3D position (metres) of a torso-camera pixel, in the camera's optical frame."""
        z = self.depth[v, u] / 1000
        if z == 0:
            return None
        x, y = undistort_pixel(self.calibration['color'], u, v)
        return np.array([x * z, y * z, z])


ENCODINGS = {'rgb8': (np.uint8, 3), '16UC1': (np.dtype('<u2'), 1)}


def image_to_array(msg):
    """sensor_msgs/Image -> array that shares the message's memory. No copy, no conversion."""
    dtype, channels = ENCODINGS[msg.encoding]
    a = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width, channels)
    return a[:, :, 0] if channels == 1 else a


def stamp_to_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


# ---------------------------------------------------------------- lens maths

def _distort(cal, x, y):
    """Ideal pinhole coordinates -> where the real lens puts them."""
    d = cal.d
    if cal.model == 'equidistant':
        r = np.hypot(x, y)
        t = np.arctan(r)
        td = t * (1 + d[0] * t**2 + d[1] * t**4 + d[2] * t**6 + d[3] * t**8)
        s = np.where(r > 1e-9, td / np.maximum(r, 1e-9), 1.0)
        return x * s, y * s
    r2 = x * x + y * y
    radial = (1 + d[0] * r2 + d[1] * r2**2 + d[4] * r2**3) / (1 + d[5] * r2 + d[6] * r2**2 + d[7] * r2**3)
    return (x * radial + 2 * d[2] * x * y + d[3] * (r2 + 2 * x * x),
            y * radial + d[2] * (r2 + 2 * y * y) + 2 * d[3] * x * y)


def undistort_pixel(cal, u, v):
    """Torso-camera pixel -> direction (x/z, y/z) in the optical frame."""
    if cal.model == 'equidistant':
        raise ValueError('rectify() fisheye images first')
    xd, yd = (u - cal.k[0, 2]) / cal.k[0, 0], (v - cal.k[1, 2]) / cal.k[1, 1]
    x, y = xd, yd
    for _ in range(20):
        px, py = _distort(cal, x, y)
        x, y = x + xd - px, y + yd - py
    return x, y


def rectify(image, cal):
    """Flatten a raw image so straight lines are straight and the two eyes' rows line up."""
    v, u = np.mgrid[0:cal.height, 0:cal.width]
    x, y = _distort(cal, (u - cal.p[0, 2]) / cal.p[0, 0], (v - cal.p[1, 2]) / cal.p[1, 1])
    su = np.rint(x * cal.k[0, 0] + cal.k[0, 2]).astype(int)
    sv = np.rint(y * cal.k[1, 1] + cal.k[1, 2]).astype(int)
    ok = (su >= 0) & (su < cal.width) & (sv >= 0) & (sv < cal.height)
    out = np.zeros_like(image)
    out[ok] = image[sv[ok], su[ok]]
    return out
