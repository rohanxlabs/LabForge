"""Read-only UR5 joint-control inspection for CoppeliaSim Remote API v2."""

from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any, Mapping, Sequence


UNAVAILABLE = "unavailable"

REQUIRED_CONTROL_PROPERTIES = (
    "mode",
    "dynamics.ctrlMode",
    "targetPosition",
    "dynamics.targetForce",
)
MEASUREMENT_PROPERTIES = ("joint.position", "jointPosition", "velocity")
KNOWN_CONTROL_PROPERTIES = (
    *REQUIRED_CONTROL_PROPERTIES,
    "targetVelocity",
    "targetForce",  # deprecated API-2 alias; reported only if exposed
    "dynamics.force",
    "dynamics.averageForce",
    "motorEnabled",
    "controlLoop",
    "maxForceOrTorque",
    "targetTorque",
)
_CONTROL_NAME = re.compile(
    r"^(?:mode|.*ctrlMode|.*motor.*|.*control.*|target(?:Position|Velocity|Force|Torque)|"
    r"dynamics\.(?:force|averageForce|targetForce)|.*(?:MaxForce|MaxTorque))$",
    re.IGNORECASE,
)


def _property_maps(joint: Any) -> tuple[Mapping[str, Any], Mapping[str, Any], str | None]:
    try:
        values = joint.getProperties({"skipLarge": True})
        if not isinstance(values, Mapping):
            raise TypeError("getProperties did not return a mapping")
    except Exception as exc:
        return {}, {}, f"getProperties failed: {type(exc).__name__}: {exc}"
    try:
        infos = joint.getPropertiesInfos({"noError": True})
        if not isinstance(infos, Mapping):
            raise TypeError("getPropertiesInfos did not return a mapping")
    except Exception as exc:
        return values, {}, f"getPropertiesInfos failed: {type(exc).__name__}: {exc}"
    return values, infos, None


def _property_record(name: str, values: Mapping[str, Any], infos: Mapping[str, Any],
                     inventory_error: str | None) -> dict[str, Any]:
    info = infos.get(name)
    if not isinstance(info, Mapping):
        return {
            "available": False,
            "readable": None,
            "writable": None,
            "value": UNAVAILABLE,
            "reason": inventory_error or "property not exposed by the API-2 property inventory",
        }
    flags = info.get("flags")
    if not isinstance(flags, Mapping):
        return {
            "available": True,
            "readable": None,
            "writable": None,
            "value": UNAVAILABLE,
            "reason": "API-2 property flags unavailable",
        }
    readable = flags.get("readable")
    writable = flags.get("writable")
    if readable is True:
        value = values.get(name, UNAVAILABLE)
    else:
        value = UNAVAILABLE
    return {
        "available": True,
        "readable": readable if isinstance(readable, bool) else None,
        "writable": writable if isinstance(writable, bool) else None,
        "value": value,
        "reason": None if readable is True and name in values else (
            "not readable" if readable is False else "value absent from readable property snapshot"
        ),
    }


def collect_joint_control_diagnostics(
    joint_paths: Sequence[str], joints: Sequence[Any]
) -> list[dict[str, Any]]:
    """Return per-joint API-2 property values and availability without defaults."""
    rows: list[dict[str, Any]] = []
    for path, joint in zip(joint_paths, joints):
        values, infos, inventory_error = _property_maps(joint)
        names = set(KNOWN_CONTROL_PROPERTIES) | set(MEASUREMENT_PROPERTIES)
        names.update(name for name in infos if isinstance(name, str) and _CONTROL_NAME.match(name))
        properties = {
            name: _property_record(name, values, infos, inventory_error)
            for name in sorted(names)
        }
        measured_position = properties["joint.position"]
        if not measured_position["available"] and properties["jointPosition"]["available"]:
            measured_position = properties["jointPosition"]
        rows.append({
            "path": path,
            "handle": getattr(joint, "handle", UNAVAILABLE),
            "mode": properties["mode"],
            "dynamics_ctrl_mode": properties["dynamics.ctrlMode"],
            "target_position": properties["targetPosition"],
            "measured_position": measured_position,
            "measured_velocity": properties["velocity"],
            "target_force_or_torque": properties["dynamics.targetForce"],
            "properties": properties,
        })
    return rows


def validate_joint_control_diagnostics(
    rows: Sequence[Mapping[str, Any]], *, dynamic_mode: Any, position_mode: Any,
) -> list[str]:
    """Return explicit reasons why the supported dynamic position setup is unverified."""
    errors: list[str] = []
    if not rows:
        return ["UR5 control preflight: no joint diagnostics were collected."]
    for row in rows:
        path = row.get("path", "<unknown path>")
        props = row.get("properties", {})
        for name in REQUIRED_CONTROL_PROPERTIES:
            record = props.get(name, {})
            if not record.get("available"):
                errors.append(f"{path}: required API-2 property {name} is unavailable.")
            elif record.get("readable") is not True:
                errors.append(f"{path}: required API-2 property {name} is not verifiably readable.")
        for name in ("mode", "dynamics.ctrlMode", "targetPosition", "dynamics.targetForce"):
            record = props.get(name, {})
            if record.get("available") and record.get("writable") is not True:
                errors.append(f"{path}: required API-2 property {name} is not verifiably writable.")

        mode = props.get("mode", {})
        if mode.get("available") and mode.get("readable") is True and mode.get("value") != dynamic_mode:
            errors.append(f"{path}: joint mode must be dynamic; observed {mode.get('value')!r}.")
        ctrl = props.get("dynamics.ctrlMode", {})
        if ctrl.get("available") and ctrl.get("readable") is True and ctrl.get("value") != position_mode:
            errors.append(
                f"{path}: dynamic control mode must be position; observed {ctrl.get('value')!r}."
            )

        force = props.get("dynamics.targetForce", {})
        force_value = force.get("value")
        if force.get("available") and force.get("readable") is True:
            if isinstance(force_value, bool) or not isinstance(force_value, (int, float)):
                errors.append(f"{path}: dynamics.targetForce is not a readable numeric value.")
            elif not math.isfinite(float(force_value)) or float(force_value) <= 0:
                errors.append(
                    f"{path}: dynamics.targetForce must be finite and positive; observed {force_value!r}."
                )

        for name in ("targetPosition", "velocity"):
            record = props.get(name, {})
            value = record.get("value")
            if record.get("available") and record.get("readable") is True:
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
                    errors.append(f"{path}: {name} is not a readable finite numeric value.")

        position = row.get("measured_position", {})
        position_value = position.get("value") if isinstance(position, Mapping) else None
        if not isinstance(position, Mapping) or position.get("readable") is not True:
            errors.append(f"{path}: measured joint position cannot be verified through API-2.")
        elif isinstance(position_value, bool) or not isinstance(position_value, (int, float)) or not math.isfinite(float(position_value)):
            errors.append(f"{path}: measured joint position is not a finite numeric value.")
        velocity = props.get("velocity", {})
        if not velocity.get("available") or velocity.get("readable") is not True:
            errors.append(f"{path}: measured joint velocity cannot be verified through API-2.")
    return errors


def resolve_robot_model_path(
    model_config: Mapping[str, Any], *, project_root: Path, environ: Mapping[str, str],
) -> Path:
    """Resolve an optional project-owned model copy before the library model."""
    root = Path(project_root).resolve()
    project_relative = model_config.get("project_relative_path")
    if project_relative:
        candidate = Path(project_relative)
        if candidate.is_absolute():
            raise ValueError("models.robot.project_relative_path must be relative to the LabForge root")
        resolved = (root / candidate).resolve()
        try:
            resolved.relative_to(root)
        except ValueError as exc:
            raise ValueError("models.robot.project_relative_path must stay inside the LabForge root") from exc
        return resolved
    install_root = Path(
        environ.get(model_config["install_root_env"]) or model_config["default_install_root"]
    )
    return install_root / model_config["relative_path"]


def require_model_file(path: Path) -> Path:
    """Fail with the selected model path when an asset is missing or stale."""
    resolved = Path(path).resolve()
    if not resolved.is_file():
        raise RuntimeError(f"Model not found: {resolved}")
    return resolved


def validate_robot_script_quiescent(script_path: str, script: Any) -> list[str]:
    """Require a read-only verified disabled script before Python motion begins."""
    try:
        properties = script.getProperties({"skipLarge": True})
    except Exception as exc:
        return [
            f"{script_path}: cannot verify script enabled state through API-2 "
            f"({type(exc).__name__}: {exc}); inspect the model script in CoppeliaSim GUI."
        ]
    if not isinstance(properties, Mapping) or not isinstance(properties.get("enabled"), bool):
        return [
            f"{script_path}: enabled state is unavailable through API-2; inspect the model script "
            "in CoppeliaSim GUI before startup motion."
        ]
    if properties["enabled"]:
        return [
            f"{script_path}: script is enabled and its source/role is not present in the retained "
            "audit; inspect it in CoppeliaSim GUI and decide whether it is safe to disable before motion."
        ]
    return []
