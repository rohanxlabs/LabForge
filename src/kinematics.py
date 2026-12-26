"""Small numpy IK for a serial revolute arm, built from joint frames read at runtime."""

from __future__ import annotations

import numpy as np


def quat_to_matrix(q):
    """CoppeliaSim quaternion order is x, y, z, w."""
    q = np.asarray(q, float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError("Quaternion must contain four finite values in x, y, z, w order")
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        raise ValueError("Quaternion norm must be greater than zero")
    x, y, z, w = q / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rotation_error_degrees(current, target):
    current = np.asarray(current, float)
    target = np.asarray(target, float)
    if current.shape != (3, 3) or target.shape != (3, 3):
        raise ValueError("Rotation comparison requires two 3x3 matrices")
    if not np.isfinite(current).all() or not np.isfinite(target).all():
        raise ValueError("Rotation comparison matrices must be finite")
    relative = current.T @ target
    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(cosine)))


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
        self.validate()

    def validate(self):
        count = self.q_ref.size
        if count == 0:
            raise ValueError("Arm must contain at least one joint")
        if self.points.shape != (count, 3):
            raise ValueError(f"Arm joint points must have shape ({count}, 3)")
        if self.axes.shape != (count, 3):
            raise ValueError(f"Arm joint axes must have shape ({count}, 3)")
        if self.tcp_pos.shape != (3,) or self.tcp_rot.shape != (3, 3):
            raise ValueError("Arm TCP position/rotation must have shapes (3,) and (3, 3)")
        if self.lower.shape != (count,) or self.upper.shape != (count,):
            raise ValueError(f"Arm joint limit arrays must have shape ({count},)")
        if self.q_ref.shape != (count,):
            raise ValueError(f"Arm reference joint configuration must have shape ({count},)")
        for label, values in (("joint points", self.points), ("joint axes", self.axes),
                              ("TCP position", self.tcp_pos), ("TCP rotation", self.tcp_rot),
                              ("joint reference", self.q_ref), ("lower limits", self.lower),
                              ("upper limits", self.upper)):
            if not np.isfinite(values).all():
                raise ValueError(f"Arm {label} contain a non-finite value")
        axis_norms = np.linalg.norm(self.axes, axis=1)
        if np.any(axis_norms < 1e-12):
            raise ValueError("Arm joint axes must have non-zero length")
        if not np.allclose(axis_norms, 1.0, rtol=0, atol=1e-5):
            raise ValueError("Arm joint axes must be normalized")
        if not np.allclose(self.tcp_rot.T @ self.tcp_rot, np.eye(3), rtol=0, atol=1e-5):
            raise ValueError("Arm TCP rotation must be orthonormal")
        if not np.isclose(np.linalg.det(self.tcp_rot), 1.0, rtol=0, atol=1e-5):
            raise ValueError("Arm TCP rotation must have determinant +1")
        if np.any(self.lower >= self.upper):
            raise ValueError("Every arm lower joint limit must be below its upper limit")
        if np.any(self.q_ref < self.lower) or np.any(self.q_ref > self.upper):
            raise ValueError("Arm reference joint configuration is outside its limits")

    def chain(self, q):
        """Return TCP position, TCP rotation, joint points and joint axes at q."""
        q = np.asarray(q, float)
        if q.shape != self.q_ref.shape or not np.isfinite(q).all():
            raise ValueError(f"Joint configuration must contain {self.q_ref.size} finite values")
        R, t = np.eye(3), np.zeros(3)
        points, axes = [], []
        for p, a, dq in zip(self.points, self.axes, q - self.q_ref):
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

    def solve(self, pos, rot, seed, min_z, random_seeds=40, max_branch_jump=0.5):
        """IK closest to `seed` whose elbow and wrist stay above min_z."""
        pos = np.asarray(pos, float)
        rot = np.asarray(rot, float)
        seed = np.asarray(seed, float)
        if pos.shape != (3,) or not np.isfinite(pos).all():
            raise ValueError("IK target position must contain three finite values")
        if rot.shape != (3, 3) or not np.isfinite(rot).all():
            raise ValueError("IK target rotation must be a finite 3x3 matrix")
        if seed.shape != self.q_ref.shape or not np.isfinite(seed).all():
            raise ValueError(f"IK seed must contain {self.q_ref.size} finite joint values")
        if not np.isfinite(min_z):
            raise ValueError("IK minimum Z must be finite")
        if (max_branch_jump is not None
                and (not np.isfinite(max_branch_jump) or max_branch_jump <= 0)):
            raise ValueError("IK maximum branch jump must be finite and positive")
        rng = np.random.default_rng(0)
        seeds = [np.array(seed, float)]
        seeds += list(rng.uniform(-np.pi, np.pi, (random_seeds, len(self.q_ref))))
        best = None
        closest_rejected = None
        for index, start in enumerate(seeds):
            q = self._solve_from(np.asarray(pos, float), rot, np.clip(start, self.lower, self.upper))
            if q is None or self.chain(q)[2][2:, 2].min() < min_z:
                continue
            delta = q - seed
            max_delta = float(np.max(np.abs(delta)))
            if max_branch_jump is not None and max_delta > max_branch_jump:
                if closest_rejected is None or np.linalg.norm(delta) < closest_rejected[0]:
                    closest_rejected = (float(np.linalg.norm(delta)), q.copy(), delta.copy())
                continue
            if index == 0:
                return q  # continuous with the previous pose
            if best is None or np.linalg.norm(q - seed) < np.linalg.norm(best - seed):
                best = q
        if best is None:
            if closest_rejected is not None:
                _distance, rejected_q, rejected_delta = closest_rejected
                raise RuntimeError(
                    f"No continuous IK solution within {max_branch_jump:g} rad per-joint "
                    f"branch limit at position {np.round(pos, 3).tolist()}; closest rejected "
                    f"candidate max delta {np.max(np.abs(rejected_delta)):.6g} rad, "
                    f"seed={seed.tolist()}, candidate={rejected_q.tolist()}, "
                    f"delta={rejected_delta.tolist()}"
                )
            raise RuntimeError(f"No IK solution for position {np.round(pos, 3).tolist()}")
        return best
