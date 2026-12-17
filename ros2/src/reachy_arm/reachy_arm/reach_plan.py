"""Plans a reach for something at a known position: where the hand should end up, the
straight-in approach to it, and a smooth joint trajectory that gets there.

No ROS here either; reach.py feeds it numbers and plays back the answer.
"""
from dataclasses import dataclass

import numpy as np

from .ik import solve_from_many

ARM_JOINTS = ['shoulder_pitch', 'shoulder_roll', 'elbow_yaw', 'elbow_pitch', 'wrist_roll', 'wrist_pitch', 'wrist_yaw']
# A relaxed right arm: upper arm a little forward, elbow bent, wrist straight. The left arm
# is its mirror image, so the joints that turn about a sideways-pointing axis change sign.
RIGHT_REST = np.array([-0.5, -0.2, 0.0, -1.3, 0.0, 0.0, 0.0])
RIGHT_STARTS = [np.array([-1.0, -0.3, 0.5, -1.6, 0.0, 0.0, 0.0]),
                np.array([-0.3, -0.6, -0.5, -1.0, 0.0, 0.0, 0.0]),
                np.array([-0.5, -0.8, 0.9, -1.6, 0.4, 0.6, 1.3])]
MIRROR = np.array([1, -1, -1, 1, -1, 1, -1])


def arm_joints(side):
    return [f'{side[0]}_{j}' for j in ARM_JOINTS]


def rest_posture(side):
    return RIGHT_REST * (MIRROR if side == 'left' else 1)


def start_postures(side):
    return [s * (MIRROR if side == 'left' else 1) for s in RIGHT_STARTS]


def approach_direction(tilt, heading):
    """Unit vector the fingers point along: `heading` radians left of straight ahead,
    `tilt` radians below horizontal."""
    return np.array([np.cos(tilt) * np.cos(heading), np.cos(tilt) * np.sin(heading), -np.sin(tilt)])


def grasp_frame(centre, approach, flip=False):
    """Pose of Reachy's arm tip frame (r_arm_tip / l_arm_tip) with the fingers pointing
    along `approach` and closing horizontally, around `centre`.

    The tip frame's z axis points back into the palm, so it is minus the approach.
    The fingers open and close along the tip's y axis: keep it level, so they pinch the
    cube's sides rather than its top and bottom. Either way round is a valid grasp.
    """
    side = np.cross([0.0, 0.0, 1.0], approach)
    side /= np.linalg.norm(side)
    if flip:
        side = -side
    z = -approach
    x = np.cross(side, z)
    t = np.eye(4)
    t[:3, :3] = np.column_stack([x, side, z])
    t[:3, 3] = centre
    return t


def min_jerk(s):
    """0 -> 1 with zero speed and acceleration at both ends: how people move their arms."""
    s = np.clip(s, 0.0, 1.0)
    return s**3 * (10 - 15 * s + 6 * s * s)


@dataclass
class Plan:
    names: list             # joint names, in the order of each waypoint
    waypoints: list         # joint vectors: [now, pre-grasp, ... approach ..., at the cube]
    durations: list         # seconds from each waypoint to the next
    straight: tuple         # (first, last + 1): the legs that make up the straight-line approach

    def at(self, t):
        """Joint targets `t` seconds after the start."""
        a, b = self.straight
        for i, d in enumerate(self.durations):
            if t < d:
                if not a <= i < b:      # free move: each leg eases in and out on its own
                    return self.waypoints[i] + (self.waypoints[i + 1] - self.waypoints[i]) * min_jerk(t / d)
                # The approach is one straight line split into short legs: ease over the whole of it.
                done = sum(self.durations[a:i]) + t
                s = min_jerk(done / sum(self.durations[a:b])) * (b - a)
                k = min(int(s), b - a - 1)
                return self.waypoints[a + k] + (self.waypoints[a + k + 1] - self.waypoints[a + k]) * (s - k)
            t -= d
        return self.waypoints[-1]

    @property
    def duration(self):
        return sum(self.durations)

    def reversed(self):
        """The same moves backwards: straight out of the hand's way first, then back to the start.
        (Heading straight for the start instead would drag the fingers through the cube.)"""
        n = len(self.durations)
        return Plan(self.names, self.waypoints[::-1], self.durations[::-1], (n - self.straight[1], n - self.straight[0]))


class Unreachable(Exception):
    pass


def plan_reach(chain, q_now, side, centre, tilt=0.35, standoff=0.12, stop_short=0.01,
               joint_speed=0.6, approach_speed=0.06, step=0.01):
    """Joint trajectory taking `side`'s arm from q_now (every moving joint of `chain`) to
    `standoff` metres short of `centre`, then straight in until the tip is `stop_short`
    metres from it. Stopping a little short leaves room for the camera being slightly out:
    better to end a centimetre in front of the cube than to shove it along the table.

    Raises Unreachable, saying why, if there's no way to do it within the joint limits.
    """
    active = arm_joints(side)
    idx = [chain.names.index(n) for n in active]

    def full(arm):                              # arm posture -> whole chain, keeping the rest of q_now
        q = np.array(q_now, dtype=float)
        q[idx] = arm
        return q

    rest, starts = full(rest_posture(side)), [full(s) for s in start_postures(side)]
    shoulder = chain.frames(q_now)[0][idx[0]][:3, 3]
    heading = np.arctan2(centre[1] - shoulder[1], centre[0] - shoulder[0])
    approach = approach_direction(tilt, heading)
    centre = np.asarray(centre) - stop_short * approach      # from here on, where the tip stops

    best = None
    for flip in (False, True):
        pre = grasp_frame(centre - standoff * approach, approach, flip)
        s = solve_from_many(chain, pre, q_now, starts=[rest, *starts], active=active, rest=rest)
        if s.ok() and (best is None or abs(s.q[idx[-1]]) < abs(best[1].q[idx[-1]])):
            best = flip, s                      # prefer the one that twists the wrist less
    if best is None:
        raise Unreachable(f'no arm posture puts the hand {standoff * 100:.0f} cm short of '
                          f'({centre[0]:.2f}, {centre[1]:.2f}, {centre[2]:.2f}) with the {side} arm')
    flip, s = best

    # Straight in, a centimetre at a time, each step starting from the last answer so the
    # arm keeps the same shape all the way (no sudden flip to another solution).
    waypoints, q = [q_now, s.q], s.q
    n = max(1, int(np.ceil(standoff / step)))
    for k in range(1, n + 1):
        target = grasp_frame(centre - standoff * (1 - k / n) * approach, approach, flip)
        sol = solve_from_many(chain, target, q, active=active, rest=None)
        if not sol.ok():
            raise Unreachable(f'the {side} hand can get close but not all the way in: '
                              f'stuck {(1 - (k - 1) / n) * standoff * 100:.0f} cm short')
        waypoints.append(q := sol.q)

    free = max(1.5, np.abs(waypoints[1] - waypoints[0])[idx].max() / joint_speed)
    # The straight-line legs share one ease-in-out, which peaks at 1.875x the average speed.
    legs = [standoff / n / approach_speed] * n
    names = list(chain.names)
    return Plan(names, waypoints, [free, *legs], straight=(1, 1 + n))
