from types import SimpleNamespace as NS

import numpy as np

from reachy_vision.assembler import Assembler
from reachy_vision.consumers import RedCube
from reachy_vision.observation import JOINTS_TOPIC, STREAMS, Calibration, Observation, _distort, image_to_array, rectify, undistort_pixel
from reachy_vision.view import DEPTH_COLOURS, Throttle


def stamp(ns):
    return NS(sec=ns // 10**9, nanosec=ns % 10**9)


def image(ns, encoding='rgb8', w=4, h=2):
    size = w * h * (3 if encoding == 'rgb8' else 2)
    return NS(header=NS(stamp=stamp(ns)), width=w, height=h, encoding=encoding, data=bytes(range(size)))


def info(ns=0):
    return NS(header=NS(stamp=stamp(ns), frame_id='cam'), width=4, height=2, distortion_model='equidistant',
              d=[0.0] * 4, k=[1.0, 0, 0, 0, 1, 0, 0, 0, 1], p=[1.0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0])


def feed(a, ns, skip=()):
    out = []
    for name, (topic, _) in STREAMS.items():
        if name not in skip:
            out += a.add(topic, image(ns, '16UC1' if name == 'depth' else 'rgb8'))
    return out


def ready():
    a = Assembler()
    for _, topic in STREAMS.values():
        a.add(topic, info())
    return a


def test_pixels_are_not_touched():
    a = image_to_array(image(0))
    assert a.shape == (2, 4, 3) and a.ravel().tolist() == list(range(24))
    d = image_to_array(image(0, '16UC1'))
    assert d.shape == (2, 4) and d[0, 0] == 0x0100      # little-endian


def test_one_observation_per_stamp():
    a = ready()
    a.add(JOINTS_TOPIC, NS(header=NS(stamp=stamp(90)), name=['j'], position=[1.5]))
    a.add(JOINTS_TOPIC, NS(header=NS(stamp=stamp(110)), name=['j'], position=[9.9]))
    (obs,) = feed(a, 100)
    assert obs.stamp_ns == 100 and obs.joints == {'j': 1.5} and obs.joints_age_ns == 10


def test_incomplete_sets_are_dropped_and_counted():
    a = ready()
    assert feed(a, 100, skip=('depth',)) == []
    assert [o.stamp_ns for o in feed(a, 200)] == [200]
    assert a.incomplete == 1


def test_frames_wait_for_calibration():
    a = Assembler()
    assert feed(a, 100) == []
    out = []
    for _, topic in STREAMS.values():
        out += a.add(topic, info())
    assert [o.stamp_ns for o in out] == [100]


TORSO = Calibration('t', 1280, 720, 'rational_polynomial',
                    np.array([6.7e-3, -5.04e-2, 3.9e-4, 6.9e-5, 3.37e-2, 0, 0, 0]),
                    np.array([[692.07, 0, 637.1], [0, 691.9, 358.0], [0, 0, 1]]), np.eye(3, 4))


def test_undistort_reverses_distort():
    x, y = undistort_pixel(TORSO, 100, 650)
    xd, yd = _distort(TORSO, x, y)
    assert abs(xd * 692.07 + 637.1 - 100) < 1e-3 and abs(yd * 691.9 + 358.0 - 650) < 1e-3


def test_rectify_keeps_the_centre_put():
    cal = Calibration('l', 101, 101, 'equidistant', np.zeros(4),
                      np.array([[40.0, 0, 50], [0, 40, 50], [0, 0, 1]]),
                      np.array([[40.0, 0, 50, 0], [0, 40, 50, 0], [0, 0, 1, 0]]))
    img = np.zeros((101, 101, 3), np.uint8)
    img[50, 50] = 255
    assert rectify(img, cal)[50, 50, 0] == 255


def test_a_recording_waits_for_a_camera_that_lags_behind():
    a = Assembler(max_pending=None)
    for _, topic in STREAMS.values():
        a.add(topic, info())
    for ns in range(1, 101):
        feed(a, ns, skip=('depth',))
    done = []
    for ns in range(1, 101):
        done += a.add(STREAMS['depth'][0], image(ns, '16UC1'))
    assert [o.stamp_ns for o in done] == list(range(1, 101)) and a.incomplete == 0


def test_throttle_picks_the_same_instants_for_every_camera():
    frames = [i * 33_333_333 for i in range(30)]
    a, b = Throttle(10), Throttle(10)
    picked = [s for s in frames if a(s)]
    assert picked == [s for s in frames if b(s)] and len(picked) == 10
    assert a(0)             # a recording starting over


def test_depth_view_shows_gaps_as_black():
    assert DEPTH_COLOURS[0].tolist() == [0, 0, 0]
    assert DEPTH_COLOURS[300].tolist() == [253, 231, 37] and DEPTH_COLOURS[2500].tolist() == [68, 1, 84]


def test_red_cube_is_found_and_drawn_without_touching_the_observation():
    color = np.full((720, 1280, 3), 100, np.uint8)
    color[300:400, 500:600] = (200, 20, 20)
    obs = Observation(0, None, None, color, np.full((720, 1280), 850, np.uint16), {'color': TORSO})
    cube = RedCube(size=0.06)
    assert cube.targets() == {}
    cube(obs)
    box, centre = cube.found
    assert np.allclose(box, (500, 300, 600, 400), atol=2)
    # The skin is 0.85 m deep; the centre sits half a cube (3 cm) further along the line of sight.
    skin = centre / np.linalg.norm(centre) * (np.linalg.norm(centre) - 0.03)
    assert abs(skin[2] - 0.85) < 1e-6 and np.allclose(cube.targets()['red_cube'], centre)
    before = color.copy()
    assert (cube.draw(obs) != color).any() and (color == before).all()
