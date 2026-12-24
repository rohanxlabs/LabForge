"""Contact-only grasp evidence using CoppeliaSim dynamics contact reports."""

from __future__ import annotations

from dataclasses import dataclass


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


def _shape_contacts(shape, other_handle):
    try:
        pairs, _points, _forces, _normals = shape.dynamics.getContacts()
    except Exception as exc:
        raise ContactGraspError(f"Dynamics contact query failed: {exc}") from exc
    if not isinstance(pairs, (list, tuple)):
        raise ContactGraspError("Dynamics contact query returned malformed collision pairs")
    target = int(other_handle)
    return any(target in _pair_handles(pair) for pair in pairs)


@dataclass(frozen=True)
class ContactEvidence:
    tube_dynamic: bool
    tube_respondable: bool
    tube_parent_handle: int | None
    gripper_handle: int
    left_contact: bool
    right_contact: bool

    @property
    def bilateral_contact(self):
        return self.left_contact and self.right_contact


def read_contact_evidence(tube, gripper, left_finger, right_finger):
    """Read physics contact pairs and shape properties; never changes the scene."""
    try:
        dynamics = tube.dynamics
        parent = tube.parent
        parent_handle = None if parent is None else _handle(parent)
        return ContactEvidence(
            tube_dynamic=bool(dynamics.dynamic),
            tube_respondable=bool(dynamics.respondable),
            tube_parent_handle=parent_handle,
            gripper_handle=_handle(gripper),
            left_contact=_shape_contacts(left_finger, tube.handle),
            right_contact=_shape_contacts(right_finger, tube.handle),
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
    if evidence.tube_parent_handle == evidence.gripper_handle:
        raise ContactGraspError("Tube is parented to the gripper; attachment is not a grasp")
    if not evidence.left_contact or not evidence.right_contact:
        missing = []
        if not evidence.left_contact:
            missing.append("left")
        if not evidence.right_contact:
            missing.append("right")
        raise ContactGraspError("Bilateral finger contact is missing: " + ", ".join(missing))
    return evidence


def verify_released(evidence: ContactEvidence):
    """Require both finger contacts to end while the tube remains an independent body."""
    if not evidence.tube_dynamic or not evidence.tube_respondable:
        raise ContactGraspError("Released tube lost its dynamic/respondable state")
    if evidence.tube_parent_handle == evidence.gripper_handle:
        raise ContactGraspError("Released tube remains parented to the gripper")
    if evidence.left_contact or evidence.right_contact:
        raise ContactGraspError("Finger contact remains after release")
    return evidence
