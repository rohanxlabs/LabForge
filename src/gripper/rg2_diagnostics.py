"""Prepare and run the isolated RG2 controller diagnostic scene.

Usage (after loading rg2_controller_diagnostic.ttt in the installed CoppeliaSim
4.11 GUI with ZeroMQ Remote API 2 enabled at the configured .env endpoint):

    python -m src.gripper.rg2_diagnostics --preflight
    python -m src.gripper.rg2_diagnostics --prepare
    python -m src.gripper.rg2_diagnostics --run

Preparation only changes the diagnostic scene. Every run writes a new inventory
file and never overwrites earlier audit or test data.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import socket
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .rg2_controller import RG2BoundedController
from .rg2_measurements import (
    CENTER_JOINT_PATH,
    LEFT_LINK_PATH,
    LEFT_TOUCH_PATH,
    OPEN_JOINT_PATH,
    RIGHT_LINK_PATH,
    RIGHT_TOUCH_PATH,
    RG2MeasurementSystem,
    _vec3,
)


ROOT = Path(__file__).resolve().parents[2]
SCENE_PATH = ROOT / "simulation" / "scenes" / "rg2_controller_diagnostic.ttt"
MODEL_COPY = ROOT / "simulation" / "models" / "grippers" / "RG2_LabForge.ttm"
INSTALLED_MODEL = Path(
    r"C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\models\components\grippers\RG2.ttm"
)
RESULTS_DIR = ROOT / "docs" / "grippers" / "inventories"
FIXED_TIME_STEP_S = 0.005
CYLINDER_NAME = "RG2_DiagnosticCylinder_16mm"
BASE_WORLD_POSE_XYZW = [-0.15, 0.025, 0.0045, 0.0, 0.0, 0.0, 1.0]
MEASUREMENT_FRAMES = {
    "RG2_DiagBaseFrame": ("/RG2", [0.0, 0.0, 0.0]),
    "RG2_DiagLeftContactFrame": (LEFT_LINK_PATH, [0.0, 0.0, 0.0]),
    "RG2_DiagRightContactFrame": (RIGHT_LINK_PATH, [0.0, 0.0, 0.0]),
    "RG2_DiagLeftTouchProxyFrame": (LEFT_TOUCH_PATH, [0.0, 0.0, 0.0]),
    "RG2_DiagRightTouchProxyFrame": (RIGHT_TOUCH_PATH, [0.0, 0.0, 0.0]),
    "RG2_DiagCentrelineFrame": ("/RG2", [0.0, 0.0, 0.0]),
    "RG2_DiagOpeningAxisFrame": ("/RG2", [0.0, 0.0, 0.0]),
}
_ACTIVE_CONTROLLER: RG2BoundedController | None = None


def configured_endpoint() -> tuple[str, int, str]:
    """Resolve environment, .env, then project template settings in that order."""
    values: dict[str, str] = {}
    try:
        from dotenv import dotenv_values
        for path in (ROOT / ".env.example", ROOT / ".env"):
            if path.is_file():
                values.update({k: str(v) for k, v in dotenv_values(path).items() if v is not None})
    except ImportError:
        for path in (ROOT / ".env.example", ROOT / ".env"):
            if path.is_file():
                for line in path.read_text(encoding="utf-8-sig").splitlines():
                    if "=" in line and not line.lstrip().startswith("#"):
                        key, value = line.split("=", 1)
                        values[key.strip()] = value.strip().strip("\"'")
    host = os.getenv("COPPELIASIM_HOST", values.get("COPPELIASIM_HOST", "127.0.0.1")).strip()
    port_text = os.getenv("COPPELIASIM_PORT", values.get("COPPELIASIM_PORT", "24020")).strip()
    try:
        port = int(port_text)
    except ValueError as exc:
        raise RuntimeError(f"Invalid COPPELIASIM_PORT configuration: {port_text!r}") from exc
    if not host or not 1 <= port <= 65535:
        raise RuntimeError(f"Invalid CoppeliaSim endpoint configuration: {host!r}:{port}")
    source = "environment" if os.getenv("COPPELIASIM_HOST") or os.getenv("COPPELIASIM_PORT") else (
        ".env" if (ROOT / ".env").is_file() else ".env.example"
    )
    return host, port, source


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def require_remote(host: str, port: int) -> tuple[Any, Any]:
    try:
        with socket.create_connection((host, port), timeout=2.0):
            pass
    except OSError as exc:
        raise RuntimeError(
            f"No CoppeliaSim ZeroMQ API broker at {host}:{port}: {exc}. "
            "The CoppeliaSim GUI must have the Remote API 2 server addon enabled."
        ) from exc
    try:
        import sim
        from sim.zmqremoteapi import ZMQRemoteAPI
    except ImportError as exc:
        raise RuntimeError(f"CoppeliaSim Python Remote API client unavailable: {exc}") from exc
    remote = ZMQRemoteAPI(host=host, broker_port=port)
    sim.Object._callMethod = remote.call
    return sim, remote


def assert_scene(sim: Any) -> None:
    scene_path = str(sim.scene.path)
    if SCENE_PATH.name.lower() not in scene_path.lower():
        raise RuntimeError(f"Wrong active scene: {scene_path!r}; expected {SCENE_PATH.name}")
    if int(sim.scene.simulation.state) != 0:
        raise RuntimeError("Diagnostic scene must be stopped before preparation or a run")


def _expected_object_type(path: str) -> tuple[str, str]:
    if path in (OPEN_JOINT_PATH, CENTER_JOINT_PATH):
        return "joint", "jointPosition"
    if path == "/RG2/Script":
        return "scriptObject", "script"
    if path.rsplit("/", 1)[-1] in MEASUREMENT_FRAMES:
        return "dummy", "dummy.type"
    return "shape", "dimension"


def required_path_snapshot(scene: Any, paths: list[str]) -> dict[str, Any]:
    present: dict[str, Any] = {}
    missing: list[str] = []
    wrong_types: list[dict[str, str]] = []
    for path in paths:
        try:
            obj = scene.getObject(path)
            expected_type, type_property = _expected_object_type(path)
            try:
                if expected_type == "scriptObject":
                    script_handle = int(obj.script.handle)
                    if script_handle <= 0:
                        raise ValueError(f"Invalid associated script handle: {script_handle}")
                else:
                    obj.getPropertyInfo(type_property)
            except Exception as exc:
                wrong_types.append({
                    "path": path,
                    "expected_type": expected_type,
                    "type_check_property": type_property,
                    "error": str(exc),
                })
            present[path] = {
                "handle": int(obj.handle),
                "expected_type": expected_type,
                "name": path.rsplit("/", 1)[-1],
            }
        except Exception:
            missing.append(path)
    return {
        "present": present,
        "missing": missing,
        "wrong_types": wrong_types,
        "all_present": not missing,
        "all_types_valid": not wrong_types,
        "all_valid": not missing and not wrong_types,
    }


def preflight(sim: Any, host: str, port: int, config_source: str) -> dict[str, Any]:
    state = int(sim.scene.simulation.state)
    core_paths = [
        "/RG2", "/RG2/Script", LEFT_TOUCH_PATH, RIGHT_TOUCH_PATH,
        LEFT_LINK_PATH, RIGHT_LINK_PATH, OPEN_JOINT_PATH, CENTER_JOINT_PATH,
    ]
    core = required_path_snapshot(sim.scene, core_paths)
    frame_paths = [
        f"{parent_path.rstrip('/')}/{name}"
        for name, (parent_path, _) in MEASUREMENT_FRAMES.items()
    ]
    extension = required_path_snapshot(
        sim.scene, ["/" + CYLINDER_NAME, *frame_paths]
    )
    active_scene = str(sim.scene.path)
    return {
        "mode": "read-only-preflight",
        "connection_succeeded": True,
        "host": host,
        "port": port,
        "endpoint_config_source": config_source,
        "simulator_version": "CoppeliaSim Edu 4.11 (configured installation)",
        "active_scene": active_scene,
        "diagnostic_scene_loaded": SCENE_PATH.name.lower() in active_scene.lower(),
        "simulation_state": state,
        "simulation_stopped": state == 0,
        "core_required_objects": core,
        "prepared_scene_objects": extension,
        "preflight_passed": state == 0 and core["all_valid"] and SCENE_PATH.name.lower() in active_scene.lower(),
        "scene_modified": False,
        "simulation_started": False,
        "gripper_moved": False,
    }


def _load_tube_config() -> dict[str, float]:
    import yaml
    config = yaml.safe_load((ROOT / "config" / "test_tube.yaml").read_text(encoding="utf-8"))
    tube = config["test_tube"]
    diameter = float(tube["outer_diameter"])
    length = float(tube["length"])
    if abs(diameter - 0.016) > 1e-9:
        raise RuntimeError(f"Configured test-tube diameter is {diameter} m, expected 0.016 m")
    if length <= 0:
        raise RuntimeError("Configured test-tube length must be positive")
    return {"diameter_m": diameter, "length_m": length}


def _ensure_measurement_frames(sim: Any) -> list[dict[str, Any]]:
    result = []
    for name, (parent_path, local_position) in MEASUREMENT_FRAMES.items():
        path = f"{parent_path.rstrip('/')}/{name}"
        try:
            frame = sim.scene.getObject(path)
            created = False
        except Exception:
            try:
                # Migrate a frame left at the scene root by earlier preparation code.
                frame = sim.scene.getObject("/" + name)
                created = False
            except Exception:
                frame = sim.scene.createObject({"type": "dummy", "name": name, "size": 0.003})
                created = True
        parent = sim.scene.getObject(parent_path)
        frame.parent = parent.handle
        frame.position = local_position
        frame.quaternion = [0.0, 0.0, 0.0, 1.0]
        frame.name = name
        result.append({
            "path": path,
            "parent_path": parent_path,
            "local_position_m": list(local_position),
            "local_quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
            "created": created,
        })
    return result


def verify_model_copy_in_runtime(sim: Any) -> dict[str, Any]:
    if not MODEL_COPY.is_file() or not INSTALLED_MODEL.is_file():
        raise RuntimeError("Installed or LabForge RG2 model file is missing")
    source_hash = sha256(INSTALLED_MODEL)
    copy_hash = sha256(MODEL_COPY)
    if source_hash != copy_hash:
        raise RuntimeError("RG2_LabForge.ttm does not match the installed RG2.ttm")
    model, info = sim.scene.loadModel(str(MODEL_COPY), {"offset": [0.0, 0.5, 0.0]})
    try:
        if not bool(model.modelBase):
            raise RuntimeError("Runtime-loaded model copy does not report modelBase=true")
        if len(list(model.children)) == 0:
            raise RuntimeError("Runtime-loaded model copy has no child objects")
        return {
            "runtime_load_verified": True,
            "runtime_info": str(info),
            "model_base": bool(model.modelBase),
            "immediate_child_count": len(list(model.children)),
            "source_sha256": source_hash,
            "copy_sha256": copy_hash,
            "copy_bytes": MODEL_COPY.stat().st_size,
            "installed_model": str(INSTALLED_MODEL),
            "copy_path": str(MODEL_COPY),
        }
    finally:
        model.removeModel()


def prepare_scene(sim: Any) -> dict[str, Any]:
    assert_scene(sim)
    model_verification = verify_model_copy_in_runtime(sim)
    tube_config = _load_tube_config()

    embedded_base = sim.scene.getObject("/RG2")
    embedded_base.removeModel()
    base, load_info = sim.scene.loadModel(str(MODEL_COPY))
    base.setPose(BASE_WORLD_POSE_XYZW)
    if not bool(base.modelBase):
        raise RuntimeError("Loaded LabForge model copy did not retain modelBase=true")
    script_object = sim.scene.getObject("/RG2/Script")
    script = sim.Object(script_object.script.handle)
    script_source = script.getStringProperty("code")
    script_enabled = bool(script.getBoolProperty("enabled"))
    if not script_source.strip():
        raise RuntimeError("Loaded RG2 model copy has no readable embedded script source")
    if not script_enabled:
        raise RuntimeError("Embedded RG2 controller script is disabled in the model copy")
    base.setBoolProperty("dynamics.dynamic", False)
    base_fixed = not bool(base.getBoolProperty("dynamics.dynamic"))
    if not base_fixed:
        raise RuntimeError("Could not make the diagnostic RG2 base static")

    sim.scene.simulation.timeStep = FIXED_TIME_STEP_S
    if abs(float(sim.scene.simulation.timeStep) - FIXED_TIME_STEP_S) > 1e-9:
        raise RuntimeError("Could not apply the bounded diagnostic simulation time step")

    try:
        cylinder = sim.scene.getObject("/" + CYLINDER_NAME)
        cylinder_created = False
    except Exception:
        cylinder = sim.scene.createObject(
            {
                "type": "shape",
                "name": CYLINDER_NAME,
                "cylinder": {
                    "radius": tube_config["diameter_m"] / 2.0,
                    "length": tube_config["length_m"],
                    "open": False,
                },
                "dynamics.dynamic": False,
                "collidable": True,
            }
        )
        cylinder_created = True
    cylinder.setBoolProperty("dynamics.dynamic", False)
    cylinder.collidable = True
    cylinder.setPose([0.0, 0.30, 0.0, 0.0, 0.0, 0.0, 1.0], {"relativeToObject": base.handle})
    dims = _vec3(cylinder.dimension)
    if abs(max(dims[:2]) - tube_config["diameter_m"]) > 0.001:
        raise RuntimeError(f"Diagnostic reference cylinder is not 16 mm: dimensions {dims}")

    frames = _ensure_measurement_frames(sim)

    frame_definitions = {
        "base_frame": {"object": "/RG2", "pose": "object origin, quaternion from sampled pose"},
        "left_contact_frame": {"object": LEFT_TOUCH_PATH, "point": "proxy local -X face center"},
        "right_contact_frame": {"object": RIGHT_TOUCH_PATH, "point": "proxy local +X face center"},
        "left_touch_proxy": LEFT_TOUCH_PATH,
        "right_touch_proxy": RIGHT_TOUCH_PATH,
        "gripper_centreline": "base-local plane x=0; direction along local Z",
        "opening_axis": "base-local +X",
        "frame_storage": "calculated from touch object poses/dimensions in rg2_measurements; base pose is recorded with every sample",
    }
    state_after = int(sim.scene.simulation.state)
    if state_after != 0:
        raise RuntimeError(f"Simulation state changed during preparation: {state_after}")
    required = [
        "/RG2", "/RG2/Script", LEFT_TOUCH_PATH, RIGHT_TOUCH_PATH,
        LEFT_LINK_PATH, RIGHT_LINK_PATH, OPEN_JOINT_PATH, CENTER_JOINT_PATH,
        "/" + CYLINDER_NAME,
        *[
            f"{parent_path.rstrip('/')}/{name}"
            for name, (parent_path, _) in MEASUREMENT_FRAMES.items()
        ],
    ]
    object_checks = required_path_snapshot(sim.scene, required)
    if not object_checks["all_valid"]:
        raise RuntimeError(
            "Prepared scene object checks failed: "
            f"missing={object_checks['missing']}, wrong_types={object_checks['wrong_types']}"
        )
    # Sample before saving so invalid joint bounds or measurement geometry do not
    # leave a prepared scene that appears valid but cannot run.
    preparation_sample = RG2MeasurementSystem(sim.scene).sample("prepare-validation")
    sim.scene.save(str(SCENE_PATH))
    return {
        "scene_path": str(SCENE_PATH),
        "active_model_path": str(MODEL_COPY),
        "active_model_load_info": str(load_info),
        "embedded_script": {
            "path": "/RG2/Script",
            "enabled": script_enabled,
            "source_sha256": hashlib.sha256(script_source.encode("utf-8")).hexdigest(),
            "source": script_source,
        },
        "base_fixed": base_fixed,
        "base_pose_world_xyzw": list(base.getPose()),
        "time_step_s": float(sim.scene.simulation.timeStep),
        "cylinder_path": "/" + CYLINDER_NAME,
        "cylinder_dimensions_m": dims,
        "cylinder_created": cylinder_created,
        "cylinder_configuration": tube_config,
        "measurement_frames": frames,
        "required_object_checks": object_checks,
        "preparation_measurement_sample": preparation_sample,
        "frame_definitions": frame_definitions,
        "model_copy": model_verification,
        "scene_saved": True,
        "simulation_stopped_after_preparation": state_after == 0,
    }


def run_diagnostics(sim: Any, cycles: int) -> dict[str, Any]:
    global _ACTIVE_CONTROLLER
    assert_scene(sim)
    base = sim.scene.getObject("/RG2")
    if bool(base.getBoolProperty("dynamics.dynamic")):
        raise RuntimeError("RG2 root is dynamic; run --prepare before motion validation")
    if abs(float(sim.scene.simulation.timeStep) - FIXED_TIME_STEP_S) > 1e-9:
        raise RuntimeError("Unexpected scene time step; run --prepare before motion validation")

    measurements = RG2MeasurementSystem(sim.scene)
    start = measurements.sample("pre-run")
    open_ctrl = int(measurements.open_joint._call(
        measurements.open_joint.handle, "getIntProperty", "dynamics.ctrlMode"
    ))
    center_ctrl = int(measurements.center_joint._call(
        measurements.center_joint.handle, "getIntProperty", "dynamics.ctrlMode"
    ))
    open_mode = int(measurements.open_joint._call(
        measurements.open_joint.handle, "getIntProperty", "mode"
    ))
    if open_mode != 5 or open_ctrl != 4 or center_ctrl != 16:
        raise RuntimeError(
            f"Unexpected RG2 control modes: openCloseJoint mode/ctrl={open_mode}/{open_ctrl}, "
            f"centerJoint ctrl={center_ctrl}; expected dynamic/velocity and custom callback."
        )
    bounds = start["joints"]["openCloseJoint_bounds_m"]
    q0 = start["joints"]["openCloseJoint_position_m"]
    if q0 < bounds[0] + 0.001 or q0 > bounds[1] - 0.001:
        raise RuntimeError(f"Starting openCloseJoint position is too near a limit: {q0}")

    controller = RG2BoundedController(sim, measurements, max_steps=1200, cycles=cycles)
    controller.pre_run_sample = start
    _ACTIVE_CONTROLLER = controller
    run_result = controller.start()
    return {
        "status": "completed",
        "scene": str(SCENE_PATH),
        "simulator": "CoppeliaSim Edu 4.11 / ZeroMQ Remote API v2",
        "time_step_s": float(sim.scene.simulation.timeStep),
        "verified_control_modes": {
            "openCloseJoint_joint_mode_raw": open_mode,
            "openCloseJoint_control_mode_raw": open_ctrl,
            "centerJoint_control_mode_raw": center_ctrl,
        },
        "cycles_requested": cycles,
        "cycles_completed": len(run_result["cycles"]),
        "pre_run_sample": start,
        "controller_result": run_result,
        "collision_pair_definitions": {
            "left": [LEFT_TOUCH_PATH, LEFT_LINK_PATH],
            "right": [RIGHT_TOUCH_PATH, RIGHT_LINK_PATH],
            "expected_proxy_overlaps_are_reported_not_suppressed": True,
        },
        "tube_or_glass_grasp_tested": False,
    }


def result_path() -> Path:
    base = RESULTS_DIR / "rg2_controller_results.json"
    if not base.exists():
        return base
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    candidate = RESULTS_DIR / f"rg2_controller_results_{stamp}.json"
    index = 1
    while candidate.exists():
        candidate = RESULTS_DIR / f"rg2_controller_results_{stamp}_{index}.json"
        index += 1
    return candidate


def main(argv: list[str] | None = None) -> int:
    configured_host, configured_port, config_source = configured_endpoint()
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--preflight", action="store_true")
    mode.add_argument("--prepare", action="store_true")
    mode.add_argument("--run", action="store_true")
    parser.add_argument("--host", default=configured_host)
    parser.add_argument("--port", type=int, default=configured_port)
    parser.add_argument("--cycles", type=int, default=10)
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535 or args.cycles < 1:
        parser.error("port must be 1..65535 and cycles must be positive")

    payload: dict[str, Any] = {
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "mode": "read-only-preflight" if args.preflight else "prepare" if args.prepare else "run",
        "host": args.host,
        "port": args.port,
        "endpoint_config_source": config_source,
        "cycles_requested": args.cycles,
        "status": "failed",
        "warnings": [],
    }
    remote = None
    sim = None
    remote_disconnected_cleanly = False
    try:
        sim, remote = require_remote(args.host, args.port)
        if args.preflight:
            payload["preflight"] = preflight(sim, args.host, args.port, config_source)
            payload["status"] = "preflight_passed" if payload["preflight"]["preflight_passed"] else "connected_checks_failed"
        elif args.prepare:
            payload["preparation"] = prepare_scene(sim)
            payload["status"] = "prepared"
        else:
            payload.update(run_diagnostics(sim, args.cycles))
    except KeyboardInterrupt:
        payload["status"] = "interrupted"
        payload["error"] = "Ctrl+C received; controller cleanup requested simulation stop."
        if _ACTIVE_CONTROLLER is not None:
            payload["partial_controller_data"] = _ACTIVE_CONTROLLER.partial_snapshot()
    except Exception as exc:
        payload["error"] = str(exc)
        payload["traceback"] = traceback.format_exc()
        if _ACTIVE_CONTROLLER is not None:
            payload["partial_controller_data"] = _ACTIVE_CONTROLLER.partial_snapshot()
    finally:
        if sim is not None:
            try:
                if int(sim.scene.simulation.state) != 0:
                    sim.scene.simulation.stop()
            except Exception as exc:
                payload.setdefault("cleanup_errors", []).append(f"stop: {exc}")
        if remote is not None:
            try:
                remote.cleanup()
                remote_disconnected_cleanly = True
            except Exception as exc:
                payload.setdefault("cleanup_errors", []).append(f"remote cleanup: {exc}")

    if remote is not None:
        payload["remote_disconnected_cleanly"] = remote_disconnected_cleanly
    out = result_path()
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"RG2 diagnostic {payload['status']}; result: {out}")
    return 0 if payload["status"] in {"preflight_passed", "prepared", "completed"} else 1


if __name__ == "__main__":
    raise SystemExit(main())
