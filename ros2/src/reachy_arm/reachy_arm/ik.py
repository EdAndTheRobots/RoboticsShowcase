"""Inverse kinematics: which joint angles put the hand where we want it?

Damped least squares, the textbook numerical method. Each step asks the Jacobian how the
hand would move if each joint turned a little, then turns the joints to close part of the
gap. "Damped" keeps the steps sane near awkward poses (an arm stretched straight, say),
where the plain inverse would ask for enormous ones.

A 7-joint arm has one joint more than a hand pose needs, so whatever is left over is spent
on looking natural: the null-space term pulls towards a relaxed posture without moving
the hand.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class Solution:
    q: np.ndarray               # every moving joint of the chain, radians (or metres)
    position_error: float       # metres
    angle_error: float          # radians
    iterations: int

    def ok(self, position_tolerance=0.005, angle_tolerance=0.1):
        return self.position_error < position_tolerance and self.angle_error < angle_tolerance


def rotation_error(current, target):
    """Small rotation (axis times angle, base frame) that turns `current` towards `target`."""
    return 0.5 * sum(np.cross(current[:, i], target[:, i]) for i in range(3))


def angle_between(current, target):
    c = (np.trace(current.T @ target) - 1) / 2
    return float(np.arccos(np.clip(c, -1, 1)))


def solve(chain, target, q_start, active=None, rest=None, orientation_weight=0.3,
          damping=0.05, rest_gain=0.1, max_step=0.15, iterations=300):
    """Joint values that bring chain's tip to `target` (4x4, base frame).

    active: which of chain.names may move (default: all). The rest keep q_start's values.
    rest: preferred posture, same length as q_start, used only with spare freedom.
    orientation_weight: metres of position error worth one radian of orientation error.
        0 means "only the position matters".
    """
    q = np.array(q_start, dtype=float)
    mask = np.ones(len(q), bool) if active is None else np.array([n in active for n in chain.names])
    weights = np.array([1, 1, 1] + [orientation_weight] * 3)
    for i in range(iterations):
        tip = chain.fk(q)
        error = np.concatenate([target[:3, 3] - tip[:3, 3], rotation_error(tip[:3, :3], target[:3, :3])])
        position_error = np.linalg.norm(error[:3])
        angle_error = angle_between(tip[:3, :3], target[:3, :3]) if orientation_weight else 0.0
        if position_error < 2e-4 and angle_error < 2e-3:
            break
        jac = chain.jacobian(q)[:, mask] * weights[:, None]
        e = error * weights
        jjt = jac @ jac.T + damping**2 * np.eye(6)
        dq = jac.T @ np.linalg.solve(jjt, e)
        if rest is not None:
            pinv = jac.T @ np.linalg.solve(jjt, np.eye(6))
            dq += (np.eye(mask.sum()) - pinv @ jac) @ (rest_gain * (np.asarray(rest)[mask] - q[mask]))
        biggest = np.abs(dq).max()
        if biggest > max_step:
            dq *= max_step / biggest
        q[mask] = np.clip(q[mask] + dq, chain.lower[mask], chain.upper[mask])
    tip = chain.fk(q)
    return Solution(q, float(np.linalg.norm(target[:3, 3] - tip[:3, 3])),
                    angle_between(tip[:3, :3], target[:3, :3]) if orientation_weight else 0.0, i + 1)


def solve_from_many(chain, target, q_start, starts=(), **kwargs):
    """Try q_start first, then each extra start, and keep the best answer.

    Numerical IK only finds the solution nearest where it starts, and joint limits can
    trap it; a few different starting postures make a dead end much less likely.
    """
    best = None
    for start in [q_start, *starts]:
        s = solve(chain, target, start, **kwargs)
        if s.ok():
            return s
        if best is None or (s.position_error + 0.1 * s.angle_error) < (best.position_error + 0.1 * best.angle_error):
            best = s
    return best
