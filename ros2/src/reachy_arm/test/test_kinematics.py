import os

import numpy as np
import pytest

from reachy_arm.ik import solve_from_many
from reachy_arm.kinematics import Chain
from reachy_arm.reach_plan import Unreachable, arm_joints, grasp_frame, plan_reach, rest_posture, start_postures

URDF = os.environ.get('REACHY_URDF', '/robot/reachy2.urdf')
pytestmark = pytest.mark.skipif(not os.path.exists(URDF), reason='needs the Reachy 2 URDF')


@pytest.fixture(scope='module')
def right():
    with open(URDF) as f:
        return Chain(f.read(), 'base_link', 'r_arm_tip')


def test_chain_is_the_arm_plus_the_torso_lift(right):
    assert right.names == ['tripod_joint', *arm_joints('right')]


def test_hanging_arm_hand_is_below_the_shoulder(right):
    tip = right.fk(np.zeros(8))[:3, 3]
    # 28 cm upper arm, 28 cm forearm, 10 cm to the tip, hanging from a 1 m high shoulder
    assert tip[2] == pytest.approx(0.996 - 0.66, abs=0.03) and tip[1] == pytest.approx(-0.37, abs=0.03)


def test_jacobian_matches_finite_differences(right):
    q = np.random.default_rng(1).uniform(-0.6, 0.6, 8)
    jac, e = right.jacobian(q), 1e-6
    for i in range(8):
        dq = np.zeros(8)
        dq[i] = e
        assert np.allclose((right.fk(q + dq)[:3, 3] - right.fk(q)[:3, 3]) / e, jac[:3, i], atol=1e-5)


def test_ik_finds_poses_the_arm_has_been_in(right):
    rng = np.random.default_rng(2)
    for _ in range(30):
        # Anywhere comfortably inside the joint limits (poses jammed against three stops at once
        # are a different, much harder test)
        q = np.r_[0, rng.uniform(np.maximum(right.lower[1:] + 0.15, -1), np.minimum(right.upper[1:] - 0.15, 1))]
        # From a straight arm IK can get stuck against the elbow's stop; a few starts fix that.
        starts = [np.r_[0, a] for a in [rest_posture('right'), *start_postures('right')]]
        s = solve_from_many(right, right.fk(q), np.zeros(8), starts=starts, active=arm_joints('right'))
        assert s.ok(), (q, s)


def test_reach_ends_on_the_cube_with_level_fingers(right):
    cube = np.array([0.48, -0.2, 0.70])
    plan = plan_reach(right, np.zeros(8), 'right', cube, stop_short=0)
    tip = right.fk(plan.at(plan.duration))
    assert np.linalg.norm(tip[:3, 3] - cube) < 0.005
    assert abs(tip[2, 1]) < 0.1                     # the fingers close sideways, not up and down
    assert np.allclose(plan.at(0), np.zeros(8))     # and it starts where the arm is
    back = plan.reversed()
    assert back.duration == pytest.approx(plan.duration) and np.allclose(back.at(back.duration), np.zeros(8))
    # Backing out, the first move is straight back along the way in.
    first = right.fk(back.at(1.0))[:3, 3] - tip[:3, 3]
    assert np.dot(first / np.linalg.norm(first), tip[:3, 2]) > 0.95


def test_out_of_reach_says_so(right):
    with pytest.raises(Unreachable):
        plan_reach(right, np.zeros(8), 'right', np.array([0.9, -0.3, 0.5]))


def test_left_arm_mirrors_the_right():
    with open(URDF) as f:
        left = Chain(f.read(), 'base_link', 'l_arm_tip')
    plan = plan_reach(left, np.zeros(8), 'left', np.array([0.48, 0.2, 0.70]), stop_short=0.01)
    # 1 cm short of the cube, along the way in
    assert np.linalg.norm(left.fk(plan.at(plan.duration))[:3, 3] - [0.48, 0.2, 0.70]) == pytest.approx(0.01, abs=0.003)


def test_grasp_frame_points_fingers_along_the_approach():
    a = np.array([1.0, 0, -1]) / np.sqrt(2)
    t = grasp_frame(np.zeros(3), a)
    assert np.allclose(-t[:3, 2], a) and abs(t[2, 1]) < 1e-9 and np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3))
