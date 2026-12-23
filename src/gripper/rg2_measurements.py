"""Base-frame RG2 measurements for CoppeliaSim Remote API v2.

Visible finger mesh closest points define the current contact references. Hidden
touch-proxy frames are sampled separately for comparison.
"""

from __future__ import annotations

from datetime import datetime, timezone
from math import acos, degrees, isfinite, sqrt
from typing import Any


BASE_PATH = "/RG2"
LEFT_TOUCH_PATH = "/RG2/leftJoint/leftLink/leftJoint/leftLink/leftForceSensor/leftTouch"
RIGHT_TOUCH_PATH = "/RG2/rightJoint/rightLink/rightJoint/rightLink/rightForceSensor/rightTouch"
OPEN_JOINT_PATH = "/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint"
CENTER_JOINT_PATH = "/RG2/prismJoint/centerAuxMass/centerJoint"
LEFT_LINK_PATH = "/RG2/leftJoint/leftLink/leftJoint/leftLink/leftLink1_visible"
RIGHT_LINK_PATH = "/RG2/rightJoint/rightLink/rightJoint/rightLink/rightLink1_visible"
OPENING_AXIS_BASE = (1.0, 0.0, 0.0)


def _flatten(value: Any) -> list[float]:
    # CoppeliaSim Python client 4.11 returns sim.Pose objects from getPose().
    if hasattr(value, "getdata") and callable(value.getdata):
        value = value.getdata()
    if hasattr(value, "tolist"):
        value = value.tolist()
    if isinstance(value, (list, tuple)):
        flattened: list[float] = []
        for item in value:
            flattened.extend(_flatten(item))
        return flattened
    return [float(value)]


def _vec3(value: Any) -> list[float]:
    flattened = _flatten(value)
    if len(flattened) != 3:
        raise ValueError(f"Expected vector3, received {len(flattened)} values")
    return flattened


def _bounds2(value: Any) -> list[float]:
    """Read CoppeliaSim joint.bounds as finite [lower, upper] values."""
    flattened = _flatten(value)
    if len(flattened) != 2:
        raise ValueError(f"Expected joint bounds [lower, upper], received {len(flattened)} values")
    if not all(isfinite(bound) for bound in flattened):
        raise ValueError(f"Joint bounds must be finite, received {flattened}")
    lower, upper = flattened
    if lower >= upper:
        raise ValueError(f"Joint lower bound must be less than upper bound, received {flattened}")
    return flattened


def _pose(value: Any) -> list[float]:
    flattened = _flatten(value)
    if len(flattened) != 7:
        raise ValueError(f"Expected pose with 7 values, received {len(flattened)}")
    return flattened


def _quat_rotate(q: list[float], v: list[float]) -> list[float]:
    """Rotate vector by CoppeliaSim xyzw quaternion."""
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return [vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx)]


def _dot(a: list[float], b: list[float]) -> float:
    return sum(x * y for x, y in zip(a, b))


def _unit(v: list[float]) -> list[float]:
    n = sqrt(_dot(v, v))
    if n == 0:
        raise ValueError("Cannot normalize a zero vector")
    return [x / n for x in v]


def _orientation_difference_deg(q1: list[float], q2: list[float]) -> float:
    dot = abs(sum(a * b for a, b in zip(q1, q2)))
    return degrees(2.0 * acos(max(-1.0, min(1.0, dot))))


def _base_pose(obj: Any, base: Any) -> list[float]:
    # API signature verified against installed CoppeliaSim 4.11 sim-2 docs.
    return _pose(obj.getPose({"relativeToObject": base.handle}))


def _surface_point(touch_pose: list[float], width_x: float, side: float) -> list[float]:
    """Proxy inner-face center in base coordinates; side is -1 (left), +1 (right)."""
    p = touch_pose[:3]
    q = touch_pose[3:]
    local_offset = [side * width_x * 0.5, 0.0, 0.0]
    rotated = _quat_rotate(q, local_offset)
    return [p[i] + rotated[i] for i in range(3)]


def _world_point_to_base(point: Any, base_world_pose: list[float]) -> list[float]:
    p = _vec3(point)
    delta = [p[i] - base_world_pose[i] for i in range(3)]
    q = base_world_pose[3:]
    inverse = [-q[0], -q[1], -q[2], q[3]]
    return _quat_rotate(inverse, delta)


class RG2MeasurementSystem:
    def __init__(self, scene: Any):
        self.scene = scene
        self.base = scene.getObject(BASE_PATH)
        self.left_touch = scene.getObject(LEFT_TOUCH_PATH)
        self.right_touch = scene.getObject(RIGHT_TOUCH_PATH)
        self.left_link = scene.getObject(LEFT_LINK_PATH)
        self.right_link = scene.getObject(RIGHT_LINK_PATH)
        self.open_joint = scene.getObject(OPEN_JOINT_PATH)
        self.center_joint = scene.getObject(CENTER_JOINT_PATH)
        self._initial_left_x: float | None = None
        self._initial_right_x: float | None = None

    def sample(self, label: str = "sample") -> dict[str, Any]:
        base_world = _pose(self.base.getPose())
        left_world = _pose(self.left_touch.getPose())
        right_world = _pose(self.right_touch.getPose())
        left_base = _base_pose(self.left_touch, self.base)
        right_base = _base_pose(self.right_touch, self.base)
        left_dim = _vec3(self.left_touch.dimension)
        right_dim = _vec3(self.right_touch.dimension)
        left_link_world = _pose(self.left_link.getPose())
        right_link_world = _pose(self.right_link.getPose())
        left_link_base = _base_pose(self.left_link, self.base)
        right_link_base = _base_pose(self.right_link, self.base)

        # Measure the closest actual mesh points on corresponding visible link1
        # shapes. Proxy face points are retained separately as sensor references.
        distance_ok, minimum_mesh_distance, left_surface_world, right_surface_world, pair = (
            self.left_link.checkDistance(self.right_link.handle, {"threshold": 0.5})
        )
        if not distance_ok:
            raise RuntimeError("Visible finger meshes are beyond the 0.5 m distance query threshold")
        left_face = _world_point_to_base(left_surface_world, base_world)
        right_face = _world_point_to_base(right_surface_world, base_world)
        pair_handles = [int(x.handle if hasattr(x, "handle") else x) for x in pair]
        if set(pair_handles) != {int(self.left_link.handle), int(self.right_link.handle)}:
            raise RuntimeError(f"Unexpected mesh distance object pair: {pair_handles}")

        left_proxy_face = _surface_point(left_base, left_dim[0], -1.0)
        right_proxy_face = _surface_point(right_base, right_dim[0], +1.0)
        opening_axis = [1.0, 0.0, 0.0]  # RG2 base-local definition, not world X.
        # The installed RG2 hierarchy places the left finger on base-local +X
        # and the right finger on -X, so the opening vector is left minus right.
        gap = _dot([left_face[i] - right_face[i] for i in range(3)], opening_axis)

        if self._initial_left_x is None:
            self._initial_left_x = left_face[0]
            self._initial_right_x = right_face[0]
        left_outward = left_face[0] - self._initial_left_x
        right_outward = -(right_face[0] - float(self._initial_right_x))
        symmetry_error = abs(left_outward - right_outward)

        # Inward face normals are left -local-X and right +local-X.
        left_inward = _unit(_quat_rotate(left_link_base[3:], [-1.0, 0.0, 0.0]))
        right_inward = _unit(_quat_rotate(right_link_base[3:], [1.0, 0.0, 0.0]))
        normal_opposition_error = degrees(
            acos(max(-1.0, min(1.0, -_dot(left_inward, right_inward))))
        )

        return {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "simulation_time_s": float(self.scene.simulation.time),
            "label": label,
            "base": {"world_pose_xyzw": base_world},
            "left_contact_frame": {
                "frame_definition": "closest actual mesh point on leftLink1_visible to rightLink1_visible; orientation is leftLink1_visible frame",
                "base_relative_pose_xyzw": left_link_base,
                "world_pose_xyzw": left_link_world,
                "surface_point_base_m": left_face,
                "surface_point_world_m": _vec3(left_surface_world),
                "touch_proxy_base_pose_xyzw": left_base,
                "touch_proxy_world_pose_xyzw": left_world,
                "touch_proxy_dimensions_local_m": left_dim,
            },
            "right_contact_frame": {
                "frame_definition": "closest actual mesh point on rightLink1_visible to leftLink1_visible; orientation is rightLink1_visible frame",
                "base_relative_pose_xyzw": right_link_base,
                "world_pose_xyzw": right_link_world,
                "surface_point_base_m": right_face,
                "surface_point_world_m": _vec3(right_surface_world),
                "touch_proxy_base_pose_xyzw": right_base,
                "touch_proxy_world_pose_xyzw": right_world,
                "touch_proxy_dimensions_local_m": right_dim,
            },
            "mesh_distance_query": {
                "left_shape": LEFT_LINK_PATH,
                "right_shape": RIGHT_LINK_PATH,
                "minimum_euclidean_distance_m": float(minimum_mesh_distance),
                "returned_handles": pair_handles,
                "opening_gap_projection_uses_actual_mesh_points": True,
            },
            "joints": {
                "openCloseJoint_position_m": float(self.open_joint.jointPosition),
                "openCloseJoint_bounds_m": _bounds2(self.open_joint.bounds),
                "centerJoint_position_m": float(self.center_joint.jointPosition),
            },
            "opening_axis_base": list(OPENING_AXIS_BASE),
            "opening_gap_actual_mesh_projection_m": gap,
            "touch_proxy_face_projection_m": _dot(
                [left_proxy_face[i] - right_proxy_face[i] for i in range(3)], opening_axis
            ),
            "left_outward_displacement_m": left_outward,
            "right_outward_displacement_m": right_outward,
            "opposing_displacement_difference_m": symmetry_error,
            "surface_shape_orientation_difference_deg": _orientation_difference_deg(
                left_link_base[3:], right_link_base[3:]
            ),
            "local_x_inward_normal_opposition_error_deg": normal_opposition_error,
            "contact_reference_limit": "Closest points come from visible link1 mesh distance, but exact local surface normals are not returned by checkDistance; local X is a frame approximation.",
        }


def collision_pair_snapshot(scene: Any, first_path: str, second_path: str) -> dict[str, Any]:
    first = scene.getObject(first_path)
    second = scene.getObject(second_path)
    collided, handles = first.checkCollision(second.handle)
    return {
        "first": first_path,
        "second": second_path,
        "result": bool(collided),
        "returned_handles": [int(x.handle if hasattr(x, "handle") else x) for x in handles],
        "first_visible": bool(first.visible),
        "second_visible": bool(second.visible),
        "first_collidable": bool(first.collidable),
        "second_collidable": bool(second.collidable),
        "first_parent": int(first.parent.handle if hasattr(first.parent, "handle") else first.parent),
        "second_parent": int(second.parent.handle if hasattr(second.parent, "handle") else second.parent),
    }
