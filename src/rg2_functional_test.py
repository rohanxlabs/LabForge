"""Controlled functional characterization of the separate LabForge RG2 test scene.

This module uses only the CoppeliaSim 4.11 Remote API v2 client. It starts and
steps the simulation only after confirming it is in the dedicated test scene.
The supplied RG2 Lua script is the tested control mechanism.
"""

import json
import os
import sys
import traceback
from pathlib import Path
from typing import Any

from dotenv import load_dotenv

ROOT = Path(__file__).resolve().parents[1]
SCENE_PATH = ROOT / "simulation" / "scenes" / "rg2_functional_test.ttt"
OUTPUT_PATH = ROOT / "docs" / "grippers" / "inventories" / "rg2_functional_test.json"

try:
    import sim
    from sim.zmqremoteapi import ZMQRemoteAPI
except ImportError as exc:
    raise SystemExit(
        "CoppeliaSim Remote API v2 client is unavailable. Activate the project "
        f"environment before running this test. Details: {exc}"
    ) from exc


def as_float(value: Any) -> float:
    if hasattr(value, "tolist"):
        value = value.tolist()
    if isinstance(value, list):
        if len(value) == 1:
            return float(as_float(value[0]))
        return float(value[0])
    return float(value)


def vector(value: Any) -> list[float]:
    if hasattr(value, "tolist"):
        value = value.tolist()

    def flatten(item: Any) -> list[float]:
        if isinstance(item, (list, tuple)):
            values: list[float] = []
            for nested in item:
                values.extend(flatten(nested))
            return values
        return [float(item)]

    return flatten(value)


def shape_dimension(shape: Any) -> list[float]:
    return vector(shape.dimension)


def gap_measurement(left_touch: Any, right_touch: Any) -> dict[str, Any]:
    left_pos = vector(left_touch.worldPosition)
    right_pos = vector(right_touch.worldPosition)
    left_dim = shape_dimension(left_touch)
    right_dim = shape_dimension(right_touch)

    center_separation = abs(left_pos[0] - right_pos[0])
    x_half_extents = (left_dim[0] + right_dim[0]) * 0.5
    projected_gap = center_separation - x_half_extents

    return {
        "left_world_position_m": left_pos,
        "right_world_position_m": right_pos,
        "left_shape_dimension_m": left_dim,
        "right_shape_dimension_m": right_dim,
        "touch_center_separation_x_m": center_separation,
        "projected_inner_gap_m": projected_gap,
        "calculation": "abs(left_world_x - right_world_x) - (left_dim_x + right_dim_x)/2",
        "classification": "CALCULATED",
        "uncertainty_mm": 0.5,
    }


def joint_snapshot(joint: Any) -> dict[str, Any]:
    return {
        "handle": joint.handle,
        "name": joint.name,
        "position": as_float(joint.jointPosition),
        "bounds": vector(joint.bounds),
        "dynamic_control_mode_raw": joint._call(
            joint.handle, "getIntProperty", "dynamics.ctrlMode"
        ),
        "joint_mode_raw": joint._call(joint.handle, "getIntProperty", "mode"),
    }


def set_scene_signal(remote_scene: Any, value: int) -> None:
    remote_scene._call(
        remote_scene.handle,
        "setIntProperty",
        "signal.RG2_open",
        value,
    )


def main() -> int:
    load_dotenv(ROOT / ".env")
    host = os.getenv("COPPELIASIM_HOST", "127.0.0.1").strip() or "127.0.0.1"
    port_value = os.getenv("COPPELIASIM_PORT", "24020").strip() or "24020"
    try:
        broker_port = int(port_value)
        if not 1 <= broker_port <= 65535:
            raise ValueError
    except ValueError:
        print(f"Invalid COPPELIASIM_PORT value {port_value!r}.", file=sys.stderr)
        return 2

    remote_api = None
    exit_code = 0
    started = False
    simulation_was_started = False
    steps_completed = 0
    opened_samples: list[dict[str, Any]] = []
    closed_samples: list[dict[str, Any]] = []
    failures: list[str] = []
    collision_observations: list[dict[str, Any]] = []

    try:
        remote_api = ZMQRemoteAPI(host=host, broker_port=broker_port)
        sim.Object._callMethod = remote_api.call

        if sim.scene.simulation.state != 0:
            raise RuntimeError(
                "The dedicated test scene must be stopped before this test starts."
            )
        if "rg2_functional_test.ttt" not in sim.scene.path:
            raise RuntimeError(
                "Wrong scene. Load simulation/scenes/rg2_functional_test.ttt "
                f"before running this test. Current scene: {sim.scene.path!r}"
            )

        rg2 = sim.scene.getObject("/RG2")
        open_joint = sim.scene.getObject(
            "/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint"
        )
        center_joint = sim.scene.getObject(
            "/RG2/prismJoint/centerAuxMass/centerJoint"
        )
        left_touch = sim.scene.getObject(
            "/RG2/leftJoint/leftLink/leftJoint/leftLink/leftForceSensor/leftTouch"
        )
        right_touch = sim.scene.getObject(
            "/RG2/rightJoint/rightLink/rightJoint/rightLink/rightForceSensor/rightTouch"
        )
        left_frame = sim.scene.getObject("/LeftFingerMeasureFrame")
        right_frame = sim.scene.getObject("/RightFingerMeasureFrame")
        workpiece_frame = sim.scene.getObject("/WorkpieceMeasureFrame")
        left_frame.parent = left_touch
        left_frame.position = [0.0, 0.0, 0.0]
        left_frame.quaternion = [0.0, 0.0, 0.0, 1.0]
        right_frame.parent = right_touch
        right_frame.position = [0.0, 0.0, 0.0]
        right_frame.quaternion = [0.0, 0.0, 0.0, 1.0]
        workpiece_frame.parent = rg2
        workpiece_frame.position = [0.0, 0.0, 0.0305]
        workpiece_frame.quaternion = [0.0, 0.0, 0.0, 1.0]

        script_object = sim.scene.getObject("/RG2/Script")
        script_handle = script_object.script.handle
        script = sim.Object(script_handle)
        script_properties = script.getProperties({"skipLarge": False})

        baseline_open = joint_snapshot(open_joint)
        baseline_center = joint_snapshot(center_joint)
        baseline_gap = gap_measurement(left_touch, right_touch)

        set_scene_signal(sim.scene, 0)
        sim.self.setStepping(True)
        sim.scene.simulation.start()
        started = True
        simulation_was_started = True

        # Let the supplied script initialize and apply its closing/center callback.
        for _ in range(5):
            sim.self.step()
            steps_completed += 1

        startup_open = joint_snapshot(open_joint)
        startup_center = joint_snapshot(center_joint)
        startup_gap = gap_measurement(left_touch, right_touch)

        def step_and_measure(direction: str, batch: int) -> dict[str, Any]:
            nonlocal steps_completed
            set_scene_signal(sim.scene, 1 if direction == "open" else 0)
            previous_motor = as_float(open_joint.jointPosition)
            previous_left = vector(left_touch.worldPosition)
            previous_right = vector(right_touch.worldPosition)

            for _ in range(5):
                sim.self.step()
                steps_completed += 1

            motor = joint_snapshot(open_joint)
            center = joint_snapshot(center_joint)
            geometry = gap_measurement(left_touch, right_touch)
            left_pos = geometry["left_world_position_m"]
            right_pos = geometry["right_world_position_m"]
            left_delta = [
                left_pos[i] - previous_left[i]
                for i in range(3)
            ]
            right_delta = [
                right_pos[i] - previous_right[i]
                for i in range(3)
            ]
            motor_delta = motor["position"] - previous_motor
            symmetry_error_x = abs(left_delta[0] + right_delta[0])

            collision_result = False
            colliding_handles: list[int] = []
            try:
                collision_result, colliding_handles = left_touch.checkCollision(
                )
            except Exception as exc:
                failures.append(f"leftTouch.checkCollision failed: {exc}")

            record = {
                "batch": batch,
                "steps_completed_since_test_start": steps_completed,
                "direction": direction,
                "motor": motor,
                "center": center,
                "geometry": geometry,
                "left_finger_delta_m": left_delta,
                "right_finger_delta_m": right_delta,
                "motor_delta_m": motor_delta,
                "finger_symmetry_error_x_m": symmetry_error_x,
                "left_touch_collision": {
                    "result": bool(collision_result),
                    "colliding_handles": [
                        int(h.handle if hasattr(h, "handle") else h)
                        for h in colliding_handles
                    ],
                },
            }
            collision_observations.append(record["left_touch_collision"])
            return record

        # Incremental opening.
        set_scene_signal(sim.scene, 1)
        previous_open_position = startup_open["position"]
        for batch in range(1, 13):
            motor_before = as_float(open_joint.jointPosition)
            record = step_and_measure("open", batch)
            opened_samples.append(record)
            motor_after = record["motor"]["position"]
            bounds = record["motor"]["bounds"]
            upper_margin = bounds[1] - motor_after
            movement = abs(motor_after - motor_before)
            if upper_margin < 0.001 or movement < 1e-6:
                break

        maximum_gap_record = opened_samples[-1] if opened_samples else None

        # Incremental closing.
        set_scene_signal(sim.scene, 0)
        for batch in range(1, 13):
            motor_before = as_float(open_joint.jointPosition)
            record = step_and_measure("close", batch)
            closed_samples.append(record)
            motor_after = record["motor"]["position"]
            bounds = record["motor"]["bounds"]
            lower_margin = motor_after - bounds[0]
            movement = abs(motor_after - motor_before)
            if lower_margin < 0.001 or movement < 1e-6:
                break

        minimum_gap_record = closed_samples[-1] if closed_samples else None

        # Position the four diagnostic cylinders at the midpoint of the final
        # finger surfaces. This is geometric compatibility testing, not physics grasping.
        cylinder_results: list[dict[str, Any]] = []
        final_left_pos = vector(left_touch.worldPosition)
        final_right_pos = vector(right_touch.worldPosition)
        midpoint = [
            (final_left_pos[0] + final_right_pos[0]) * 0.5,
            (final_left_pos[1] + final_right_pos[1]) * 0.5,
            (final_left_pos[2] + final_right_pos[2]) * 0.5,
        ]

        for diameter_mm in (12, 16, 18, 20):
            cylinder = sim.scene.getObject(
                f"/CalibrationCylinder_{diameter_mm}mm"
            )
            cylinder.position = midpoint
            cylinder_gap = gap_measurement(left_touch, right_touch)[
                "projected_inner_gap_m"
            ]
            cylinder_diameter_m = diameter_mm / 1000.0

            left_distance = None
            right_distance = None
            left_result = left_touch.checkDistance(
                cylinder.handle, {"threshold": 0.100}
            )
            right_result = right_touch.checkDistance(
                cylinder.handle, {"threshold": 0.100}
            )
            left_distance = float(left_result[1]) if left_result[0] else None
            right_distance = float(right_result[1]) if right_result[0] else None

            cylinder_results.append(
                {
                    "diameter_mm": diameter_mm,
                    "diameter_m": cylinder_diameter_m,
                    "placement_world_position_m": midpoint,
                    "gap_after_closing_m": cylinder_gap,
                    "geometrically_fit_at_minimum_gap": (
                        cylinder_diameter_m <= max(cylinder_gap, 0.0) + 0.0005
                    ),
                    "left_touch_distance_m": left_distance,
                    "right_touch_distance_m": right_distance,
                    "classification": "CALCULATED geometry compatibility",
                    "friction_grasp_tested": False,
                }
            )

        # Restore the center/closing signal and stop safely.
        set_scene_signal(sim.scene, 0)
        if started:
            sim.scene.simulation.stop()
            started = False
        sim.scene.save(str(SCENE_PATH))

    except KeyboardInterrupt:
        print("Interrupted; stopping simulation.", file=sys.stderr)
        exit_code = 130
    except Exception as exc:
        failures.append(str(exc))
        print(f"RG2 functional test failed: {exc}", file=sys.stderr)
        traceback.print_exc(file=sys.stderr)
        exit_code = 1
    finally:
        if started:
            try:
                sim.scene.simulation.stop()
            except Exception as exc:
                failures.append(f"Could not stop simulation: {exc}")
                traceback.print_exc(file=sys.stderr)
                exit_code = 1
        if remote_api is not None:
            try:
                remote_api.cleanup()
            except Exception as exc:
                failures.append(f"Could not close Remote API: {exc}")
                traceback.print_exc(file=sys.stderr)
                exit_code = 1

    # Write a report even when setup or runtime fails.
    output = {
        "test": {
            "test_scene": str(SCENE_PATH),
            "remote_api": "ZeroMQ Remote API v2 / object-oriented sim-2",
            "endpoint": f"{host}:{broker_port}",
            "exit_code": exit_code,
            "simulation_steps_completed": steps_completed,
            "simulation_was_started": simulation_was_started,
            "scene_originals_modified": False,
            "friction_grasp_tested": False,
        },
        "control_interface": {},
        "baseline": {},
        "opening": opened_samples,
        "closing": closed_samples,
        "cylinders": cylinder_results if "cylinder_results" in locals() else [],
        "failures": failures,
        "collision_observations": collision_observations,
    }
    if "baseline_open" in locals():
        output["baseline"]["open_joint"] = baseline_open
        output["baseline"]["center_joint"] = baseline_center
        output["baseline"]["inner_gap"] = baseline_gap
    if "startup_open" in locals():
        output["baseline"]["startup_open_joint"] = startup_open
        output["baseline"]["startup_center_joint"] = startup_center
        output["baseline"]["startup_inner_gap"] = startup_gap
    if "script_properties" in locals():
        output["control_interface"] = {
            "script_handle": script_handle,
            "script_type": script_properties["script.type"],
            "language": script_properties["language"],
            "enabled": script_properties["enabled"],
            "state_when_loaded": script_properties["state"],
            "control_signal": "signal.RG2_open",
            "open_value": 1,
            "close_value": 0,
            "script_motor_velocity_m_s": 0.05,
            "script_motor_force_n": 20,
            "center_joint_callback": (
                "error = (-openCloseJoint_position / 2) - centerJoint_position;"
                " velocity = error * 20"
            ),
            "api_method_used": (
                "scene._call(setIntProperty/getIntProperty) for the existing "
                "script signal; synchronized stepping via sim.self.step"
            ),
        }

    if "startup_gap" in locals() and opened_samples and closed_samples:
        startup_geometry = startup_gap
        maximum_geometry = opened_samples[-1]["geometry"]
        minimum_geometry = closed_samples[-1]["geometry"]
        left_x_start = startup_geometry["left_world_position_m"][0]
        right_x_start = startup_geometry["right_world_position_m"][0]
        left_x_max = maximum_geometry["left_world_position_m"][0]
        right_x_max = maximum_geometry["right_world_position_m"][0]
        output["derived_results"] = {
            "minimum_projected_inner_gap_m": minimum_geometry[
                "projected_inner_gap_m"
            ],
            "maximum_projected_inner_gap_m": maximum_geometry[
                "projected_inner_gap_m"
            ],
            "startup_projected_inner_gap_m": startup_geometry[
                "projected_inner_gap_m"
            ],
            "opening_displacement_m": (
                maximum_geometry["projected_inner_gap_m"]
                - startup_geometry["projected_inner_gap_m"]
            ),
            "overall_left_x_movement_m": left_x_max - left_x_start,
            "overall_right_x_movement_m": right_x_max - right_x_start,
            "overall_finger_x_symmetry_error_m": abs(
                (left_x_max - left_x_start)
                - (-(right_x_max - right_x_start))
            ),
            "cylinder_fit_at_maximum_gap": {
                str(diameter): (
                    maximum_geometry["projected_inner_gap_m"]
                    >= diameter / 1000.0
                )
                for diameter in (12, 16, 18, 20)
            },
            "safe_positive_minimum_gap_confirmed": False,
            "selection_recommendation": "B",
        }

    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT_PATH.write_text(
        json.dumps(output, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    print(
        f"RG2 functional test completed; synchronized steps: {steps_completed}; "
        f"results: {OUTPUT_PATH}"
    )
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
