"""Small numpy IK for a serial revolute arm, built from joint frames read at runtime."""

from __future__ import annotations

import numpy as np


def quat_to_matrix(q):
    """CoppeliaSim quaternion order is x, y, z, w."""
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _rot(axis, angle):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def _rot_error(current, target):
    return 0.5 * sum(np.cross(current[:, i], target[:, i]) for i in range(3))


class Arm:
    def __init__(self, points, axes, tcp_pos, tcp_rot, q_ref, lower, upper):
        """All frames are world frames measured while the joints are at q_ref."""
        self.points = np.asarray(points, float)
        self.axes = np.asarray(axes, float)
        self.tcp_pos = np.asarray(tcp_pos, float)
        self.tcp_rot = np.asarray(tcp_rot, float)
        self.q_ref = np.asarray(q_ref, float)
        self.lower = np.asarray(lower, float)
        self.upper = np.asarray(upper, float)

    def chain(self, q):
        """Return TCP position, TCP rotation, joint points and joint axes at q."""
        R, t = np.eye(3), np.zeros(3)
        points, axes = [], []
        for p, a, dq in zip(self.points, self.axes, np.asarray(q) - self.q_ref):
            points.append(R @ p + t)
            axes.append(R @ a)
            step = _rot(a, dq)
            t = R @ (p - step @ p) + t
            R = R @ step
        return R @ self.tcp_pos + t, R @ self.tcp_rot, np.array(points), np.array(axes)

    def _solve_from(self, pos, rot, seed, iterations=150):
        q = np.array(seed, float)
        for _ in range(iterations):
            p, R, points, axes = self.chain(q)
            error = np.concatenate([pos - p, _rot_error(R, rot)])
            aligned = np.trace(R.T @ rot) > 2.99  # rejects 180 degree false solutions
            if np.linalg.norm(error) < 5e-4 and aligned:
                return q
            J = np.vstack([np.cross(axes, p - points).T, axes.T])
            dq = J.T @ np.linalg.solve(J @ J.T + 0.01 * np.eye(6), error)
            q = np.clip(q + np.clip(dq, -0.25, 0.25), self.lower, self.upper)
        return None

    def solve(self, pos, rot, seed, min_z, random_seeds=40):
        """IK closest to `seed` whose elbow and wrist stay above min_z."""
        rng = np.random.default_rng(0)
        seeds = [np.array(seed, float)]
        seeds += list(rng.uniform(-np.pi, np.pi, (random_seeds, len(self.q_ref))))
        best = None
        for index, start in enumerate(seeds):
            q = self._solve_from(np.asarray(pos, float), rot, np.clip(start, self.lower, self.upper))
            if q is None or self.chain(q)[2][2:, 2].min() < min_z:
                continue
            if index == 0 and np.abs(q - seed).max() < 0.5:
                return q  # continuous with the previous pose
            if best is None or np.linalg.norm(q - seed) < np.linalg.norm(best - seed):
                best = q
        if best is None:
            raise RuntimeError(f"No IK solution for position {np.round(pos, 3).tolist()}")
        return best
