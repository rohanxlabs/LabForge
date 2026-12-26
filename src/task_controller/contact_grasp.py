"""Contact-only grasp evidence using CoppeliaSim dynamics contact reports."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


GRASP_ORIENTATION_TOLERANCE_DEGREES = 5.0


class ContactGraspError(RuntimeError):
    """Contact evidence is missing, invalid, or unavailable."""


def _handle(value):
    return int(getattr(value, "handle", value))


def _pair_handles(pair):
    if not isinstance(pair, (list, tuple)) or len(pair) != 2:
        raise ContactGraspError(f"Malformed dynamics collision pair: {pair!r}")
    try:
        return {_handle(pair[0]), _handle(pair[1])}
    except (TypeError, ValueError) as exc:
        raise ContactGraspError(f"Malformed dynamics collision pair: {pair!r}") from exc


def _shape_contact_pairs(shape):
    try:
        pairs, _points, _forces, _normals = shape.dynamics.getContacts()
    except Exception as exc:
        raise ContactGraspError(f"Dynamics contact query failed: {exc}") from exc
    if not isinstance(pairs, (list, tuple)):
        raise ContactGraspError("Dynamics contact query returned malformed collision pairs")
    return tuple(_pair_handles(pair) for pair in pairs)


@dataclass(frozen=True)
class ContactEvidence:
    tube_dynamic: bool
    tube_respondable: bool
    tube_parent_handle: int | None
    gripper_handle: int
    left_contact: bool
    right_contact: bool
    finger_surfaces_ready: bool

    @property
    def bilateral_contact(self):
        return self.left_contact and self.right_contact


def read_contact_evidence(tube, gripper, left_finger, right_finger):
    """Read physics contact pairs and shape properties; never changes the scene."""
    try:
        dynamics = tube.dynamics
        parent = tube.parent
        parent_handle = None if parent is None else _handle(parent)
        tube_handle = _handle(tube)
        contact_pairs = _shape_contact_pairs(tube)
        finger_surfaces_ready = all(
            bool(finger.collidable) and bool(finger.dynamics.respondable)
            for finger in (left_finger, right_finger)
        )
        return ContactEvidence(
            tube_dynamic=bool(dynamics.dynamic),
            tube_respondable=bool(dynamics.respondable),
            tube_parent_handle=parent_handle,
            gripper_handle=_handle(gripper),
            left_contact=any(
                tube_handle in pair and _handle(left_finger) in pair
                for pair in contact_pairs
            ),
            right_contact=any(
                tube_handle in pair and _handle(right_finger) in pair
                for pair in contact_pairs
            ),
            finger_surfaces_ready=finger_surfaces_ready,
        )
    except ContactGraspError:
        raise
    except Exception as exc:
        raise ContactGraspError(f"Could not read grasp evidence: {exc}") from exc


def verify_contact_grasp(evidence: ContactEvidence):
    """Require a dynamic/respondable tube, bilateral contact, and no attachment shortcut."""
    if not evidence.tube_dynamic:
        raise ContactGraspError("Tube is not dynamically simulated")
    if not evidence.tube_respondable:
        raise ContactGraspError("Tube is not respondable to physical contact")
    if not evidence.finger_surfaces_ready:
        raise ContactGraspError(
            "Both configured finger contact shapes must be collidable and respondable"
        )
    if evidence.tube_parent_handle is not None:
        raise ContactGraspError(
            "Tube has a parent; parenting or attachment is not a physical grasp"
        )
    if not evidence.left_contact or not evidence.right_contact:
        missing = []
        if not evidence.left_contact:
            missing.append("left")
        if not evidence.right_contact:
            missing.append("right")
        raise ContactGraspError("Bilateral finger contact is missing: " + ", ".join(missing))
    return evidence


def verify_grasp_pose(
    reference_relative_pose,
    current_relative_pose,
    tolerance_mm=3.0,
    orientation_tolerance_degrees=GRASP_ORIENTATION_TOLERANCE_DEGREES,
):
    """Reject tube/TCP drift over the supplied limits (3 mm and 5 degrees by default)."""
    reference = _pose_vector(reference_relative_pose, "reference")
    current = _pose_vector(current_relative_pose, "current")
    translation_limit = _positive_tolerance(tolerance_mm, "translation tolerance")
    orientation_limit = _positive_tolerance(
        orientation_tolerance_degrees, "orientation tolerance"
    )

    translation_drift_mm = float(np.linalg.norm(current[:3] - reference[:3]) * 1000.0)
    reference_quaternion = _unit_quaternion(reference[3:], "reference")
    current_quaternion = _unit_quaternion(current[3:], "current")
    quaternion_dot = abs(float(np.dot(reference_quaternion, current_quaternion)))
    rotation_drift_degrees = math.degrees(
        2.0 * math.acos(min(1.0, quaternion_dot))
    )
    if translation_drift_mm > translation_limit:
        raise ContactGraspError(
            f"Grasp pose translation drift {translation_drift_mm:.3f} mm exceeds "
            f"{translation_limit:.3f} mm"
        )
    if rotation_drift_degrees > orientation_limit:
        raise ContactGraspError(
            f"Grasp pose rotation drift {rotation_drift_degrees:.3f} degrees exceeds "
            f"{orientation_limit:.3f} degrees"
        )
    return {
        "translation_drift_mm": translation_drift_mm,
        "rotation_drift_degrees": rotation_drift_degrees,
    }


def _pose_vector(value, label):
    try:
        pose = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ContactGraspError(f"{label.capitalize()} grasp pose is invalid") from exc
    if pose.shape != (7,) or not np.isfinite(pose).all():
        raise ContactGraspError(
            f"{label.capitalize()} grasp pose must contain seven finite values"
        )
    return pose


def _unit_quaternion(value, label):
    norm = float(np.linalg.norm(value))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ContactGraspError(f"{label.capitalize()} grasp-pose quaternion has zero norm")
    return value / norm


def _positive_tolerance(value, label):
    try:
        tolerance = float(value)
    except (TypeError, ValueError) as exc:
        raise ContactGraspError(f"{label.capitalize()} must be a positive finite number") from exc
    if not math.isfinite(tolerance) or tolerance <= 0.0:
        raise ContactGraspError(f"{label.capitalize()} must be a positive finite number")
    return tolerance


def verify_released(evidence: ContactEvidence):
    """Require both finger contacts to end while the tube remains an independent body."""
    if not evidence.tube_dynamic or not evidence.tube_respondable:
        raise ContactGraspError("Released tube lost its dynamic/respondable state")
    if not evidence.finger_surfaces_ready:
        raise ContactGraspError(
            "Both configured finger contact shapes must remain collidable and respondable"
        )
    if evidence.tube_parent_handle is not None:
        raise ContactGraspError("Released tube still has a parent")
    if evidence.left_contact or evidence.right_contact:
        raise ContactGraspError("Finger contact remains after release")
    return evidence
