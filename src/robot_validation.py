"""Checks for the audited prototype robot joint map and runtime samples."""

from __future__ import annotations

import numpy as np


def validate_joint_snapshot(robot_config, joint_paths, joint_types, bounds, velocities, positions,
                            accelerations=None):
    dof = robot_config["degrees_of_freedom"]
    expected_paths = robot_config["joint_paths"]
    expected_types = robot_config["joint_types"]
    if len(joint_paths) != dof:
        raise RuntimeError(f"Robot joint count is {len(joint_paths)}; expected {dof}.")
    if list(joint_paths) != expected_paths:
        for index, (actual, expected) in enumerate(zip(joint_paths, expected_paths), 1):
            if actual != expected:
                raise RuntimeError(
                    f"Robot joint order mismatch at joint {index}: got {actual}, expected {expected}."
                )
        raise RuntimeError("Robot joint path order does not match the audited configuration.")
    if list(joint_types) != expected_types:
        for index, (actual, expected) in enumerate(zip(joint_types, expected_types), 1):
            if actual != expected:
                raise RuntimeError(
                    f"Joint {index} ({expected_paths[index - 1]}) is {actual}; expected {expected}."
                )
        raise RuntimeError("Robot joint types do not match the audited configuration.")

    actual_bounds = np.asarray(bounds, dtype=float)
    expected_bounds = np.asarray(robot_config["joint_limits_rad"], dtype=float)
    actual_velocities = np.asarray(velocities, dtype=float)
    expected_velocities = np.asarray(robot_config["maximum_joint_velocity_rad_s"], dtype=float)
    expected_accelerations = np.asarray(robot_config["maximum_joint_acceleration_rad_s2"], dtype=float)
    actual_accelerations = (expected_accelerations if accelerations is None
                            else np.asarray(accelerations, dtype=float))
    actual_positions = np.asarray(positions, dtype=float)
    if actual_bounds.shape != (dof, 2) or expected_bounds.shape != (dof, 2):
        raise RuntimeError(f"Robot joint limits must have shape ({dof}, 2).")
    if actual_velocities.shape != (dof,) or expected_velocities.shape != (dof,):
        raise RuntimeError(f"Robot max velocities must have shape ({dof},).")
    if actual_accelerations.shape != (dof,) or expected_accelerations.shape != (dof,):
        raise RuntimeError(f"Robot max accelerations must have shape ({dof},).")
    if actual_positions.shape != (dof,):
        raise RuntimeError(f"Robot position snapshot must contain {dof} values.")
    for label, values in (("joint limits", actual_bounds),
                          ("joint max velocities", actual_velocities),
                          ("joint max accelerations", actual_accelerations),
                          ("joint positions", actual_positions)):
        if not np.isfinite(values).all():
            raise RuntimeError(f"Robot {label} contain a non-finite value.")
    if np.any(actual_bounds[:, 0] >= actual_bounds[:, 1]):
        raise RuntimeError("Robot joint limits contain a lower bound that is not below its upper bound.")

    tolerance = float(robot_config["audit_comparison_tolerance"])
    for index in range(dof):
        path = expected_paths[index]
        if not np.allclose(actual_bounds[index], expected_bounds[index], rtol=0, atol=tolerance):
            raise RuntimeError(
                f"Joint limit mismatch at {path}: runtime {actual_bounds[index].tolist()}, "
                f"audit {expected_bounds[index].tolist()} rad."
            )
        if not np.isclose(actual_velocities[index], expected_velocities[index], rtol=0,
                          atol=tolerance):
            raise RuntimeError(
                f"Joint max velocity mismatch at {path}: runtime {actual_velocities[index]:.9g}, "
                f"audit {expected_velocities[index]:.9g} rad/s."
            )
        if not np.isclose(actual_accelerations[index], expected_accelerations[index], rtol=0,
                          atol=tolerance):
            raise RuntimeError(
                f"Joint max acceleration mismatch at {path}: runtime "
                f"{actual_accelerations[index]:.9g}, audit "
                f"{expected_accelerations[index]:.9g} rad/s^2."
            )
        if (actual_positions[index] < actual_bounds[index, 0] - tolerance
                or actual_positions[index] > actual_bounds[index, 1] + tolerance):
            raise RuntimeError(
                f"Joint position at {path} is outside its runtime bounds: "
                f"{actual_positions[index]:.9g} rad."
            )
    return actual_bounds, actual_positions
