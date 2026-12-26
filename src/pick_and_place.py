"""UR5 + RG2 pick-and-place prototype with contact-based grasp checks.

Build from an empty scene once, then run or preflight the saved LabForge scene:

    python -m src.pick_and_place --build-scene
    python -m src.pick_and_place --preflight
    python -m src.pick_and_place
"""

from __future__ import annotations

import argparse
from collections import Counter
import json
import os
import re
import sys
import time
import traceback
import uuid
from pathlib import Path
from typing import Sequence

import numpy as np
from dotenv import load_dotenv

from .kinematics import Arm, quat_to_matrix, rotation_error_degrees
from .configuration import ROOT, load_configuration
from .robot_validation import validate_joint_snapshot
from .robot_control import (
    collect_joint_control_diagnostics,
    resolve_robot_model_path,
    require_model_file,
    validate_joint_control_diagnostics,
    validate_robot_script_quiescent,
)
from .task_controller.state_machine import TaskState, TaskStateMachine
from .task_controller.contact_grasp import (
    ContactGraspError,
    GRASP_ORIENTATION_TOLERANCE_DEGREES,
    read_contact_evidence,
    verify_contact_grasp,
    verify_grasp_pose,
    verify_released,
)
from .trial_results import (
    RESET_ORIENTATION_TOLERANCE_DEGREES,
    RESET_POSITION_TOLERANCE_M,
    TrialRecorder,
    aggregate_trials,
    new_trial_record,
    orientation_error_degrees,
    record_tube_measurement,
    sha256_file,
    sha256_paths,
    strictly_under_tolerance,
    translation_error_m,
    verify_reset_start_pose,
)

DEFAULT_CONFIG = load_configuration()
OBJECTS = DEFAULT_CONFIG["scene"]["objects"]
JOINT_PATHS = OBJECTS["robot_joint_paths"]
ROBOT_LINK_PATHS = (
    f"{OBJECTS['robot_root']}/link1_visible",
    *(f"{path}/link/link{index + 2}_visible"
      for index, path in enumerate(JOINT_PATHS)),
)
FLANGE_PATH = OBJECTS["flange"]
JAW_PATH = OBJECTS["gripper_jaw"]
TCP_PATH = OBJECTS["gripper_tcp"]
ANCHOR_PATH = OBJECTS["world_anchor"]
MODEL_ROOTS = (OBJECTS["robot_root"], OBJECTS["gripper_root"])
BUILD_OBJECT_PATHS = (
    *MODEL_ROOTS,
    ANCHOR_PATH,
    OBJECTS["table"],
    OBJECTS["source_fixture"],
    OBJECTS["destination_fixture"],
    OBJECTS["test_tube"],
)
REQUIRED_OBJECT_PATHS = (
    *MODEL_ROOTS,
    OBJECTS["robot_script"],
    *ROBOT_LINK_PATHS,
    *JOINT_PATHS,
    FLANGE_PATH,
    OBJECTS["gripper_script"],
    JAW_PATH,
    TCP_PATH,
    OBJECTS["left_finger_contact"],
    OBJECTS["right_finger_contact"],
    ANCHOR_PATH,
    OBJECTS["table"],
    OBJECTS["source_fixture"],
    OBJECTS["destination_fixture"],
    OBJECTS["test_tube"],
)
def floats(value):
    for name in ("getdata", "data", "tolist"):
        method = getattr(value, name, None)
        if callable(method):
            value = method()
            break
    return np.asarray(value, float).ravel()


def _scene_object_or_none(scene, path):
    try:
        return scene.getObject(path)
    except Exception as exc:
        message = str(exc).lower()
        if "object was not found" in message and path.lower() in message:
            return None
        raise RuntimeError(f"Could not inspect scene object {path}: {exc}") from exc


def canonical_scene_path(alias):
    return "/" + "/".join(
        re.sub(r"\[\d+\]$", "", part) for part in alias.strip("/").split("/")
    )


def duplicate_required_paths(required_paths, aliases):
    duplicates = []
    for path in required_paths:
        matches = [alias for alias in aliases if canonical_scene_path(alias) == path]
        if len(matches) > 1:
            duplicates.append(f"{path} ({', '.join(matches)})")
    return duplicates


def enumerate_scene_aliases(scene):
    """Return full scene paths by traversing the v2 object-oriented scene tree."""
    aliases = []

    def visit(obj, parent_path):
        name = obj.name
        if not isinstance(name, str) or not name:
            raise RuntimeError("scene tree contains an object with an empty name")
        path = f"{parent_path}/{name}" if parent_path else f"/{name}"
        aliases.append(path)
        for child in (obj.children or []):
            visit(child, path)

    try:
        for root in scene.orphans:
            visit(root, "")
        return aliases
    except Exception as exc:
        raise RuntimeError(f"Could not inspect scene for duplicate required objects: {exc}") from exc


def resolve_required_objects(scene, aliases=None, required_paths=None):
    paths = REQUIRED_OBJECT_PATHS if required_paths is None else required_paths
    if aliases is not None:
        duplicates = duplicate_required_paths(paths, aliases)
        if duplicates:
            raise RuntimeError("Prepared LabForge scene has duplicate required objects: "
                               + "; ".join(duplicates))
    objects = {}
    missing = []
    for path in paths:
        obj = _scene_object_or_none(scene, path)
        if obj is None:
            missing.append(path)
        else:
            objects[path] = obj
    if missing:
        raise RuntimeError(
            "Prepared LabForge scene is missing required objects: "
            + ", ".join(missing)
        )
    return objects


def parse_args(argv: Sequence[str] | None = None):
    parser = argparse.ArgumentParser(
        description="Build or run the LabForge pick-and-place prototype."
    )
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument(
        "--build-scene",
        action="store_true",
        help="build and save the workcell from the currently open empty scene, without running it",
    )
    modes.add_argument(
        "--preflight",
        action="store_true",
        help="load the saved LabForge scene and validate its required objects without moving",
    )
    modes.add_argument(
        "--home-only",
        action="store_true",
        help="validate then make one supervised move to the configured home target",
    )
    modes.add_argument(
        "--path-check",
        action="store_true",
        help="run empty-tool source approach and retreat without actuating the gripper",
    )
    modes.add_argument(
        "--trials",
        type=_positive_int,
        metavar="N",
        help="run N reset-isolated full-task trials and enforce the repeatability gate",
    )
    parser.add_argument(
        "--inject-failure",
        choices=("missing-object", "unreachable-target", "timeout"),
        help="offline fake-backend test hook; never runs against a live CoppeliaSim API",
    )
    parser.add_argument(
        "--verbose-motion",
        action="store_true",
        help="print seed, IK, predicted TCP, and measured joint diagnostics for each point-to-point move",
    )
    parser.add_argument(
        "--scene-file",
        type=Path,
        help="override the configured scene path; relative paths are resolved from the project root",
    )
    parser.add_argument(
        "--measure-startup-clearance",
        action="store_true",
        help="measure link3/table clearance during startup steps without motion commands",
    )
    parser.add_argument(
        "--compare-scene",
        type=Path,
        help="optional second scene to compare clearance behavior (use with --measure-startup-clearance)",
    )
    args = parser.parse_args(argv)
    if args.inject_failure and args.trials is None:
        parser.error("--inject-failure requires --trials")
    if args.compare_scene and not args.measure_startup_clearance:
        parser.error("--compare-scene requires --measure-startup-clearance")
    return args


def _positive_int(value):
    try:
        parsed = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("must be a positive integer") from exc
    if parsed < 1:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return parsed


def stop_if_running(sim):
    """Stop the simulator whenever it is running, including partial start failures."""
    if int(sim.scene.simulation.state) != 0:
        sim.scene.simulation.stop()


def _read_simulation_float(simulation, attr):
    try:
        value = getattr(simulation, attr)
    except Exception:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    parsed = float(value)
    return parsed if np.isfinite(parsed) else None


_IN_STEPPING_THREAD = False


def run_in_stepping_thread(client, sim, action):
    """Run action inside CoppeliaSim ZMQRemoteAPI-2 sysCall_thread for true stepping.

    In CoppeliaSim 4.11 ZMQRemoteAPI-2-worker.lua, main-loop clients yield on
    every worker cycle and free-run between RPC calls. Registering
    sysCall_thread keeps the simulation paused between explicit sim.self.step()
    calls. Fake/mock clients without registerCallback/spinSome run directly.
    """
    global _IN_STEPPING_THREAD
    register = getattr(client, "registerCallback", None)
    spin_some = getattr(client, "spinSome", None)
    if not callable(register) or not callable(spin_some):
        sim.self.setStepping(True)
        return action()

    sim.self.setStepping(True)
    done = False
    outcome = {"value": None, "error": None}

    def s_thread():
        global _IN_STEPPING_THREAD
        previous = _IN_STEPPING_THREAD
        _IN_STEPPING_THREAD = True
        try:
            outcome["value"] = action()
        except BaseException as exc:
            outcome["error"] = exc
        finally:
            _IN_STEPPING_THREAD = previous
            nonlocal done
            done = True

    register("sysCall_thread", s_thread, True)
    while not done:
        spin_some(1.0)
    if outcome["error"] is not None:
        raise outcome["error"]
    return outcome["value"]


def start_simulation(sim):
    print("[simulation] startSimulation BEGIN")
    try:
        sim.scene.simulation.start()
        if _IN_STEPPING_THREAD:
            waited = 0
            while int(sim.scene.simulation.state) == 0:
                if waited >= 100:
                    raise RuntimeError(
                        "CoppeliaSim did not enter running state within 100 stepping ticks."
                    )
                sim.self.step()
                waited += 1
    except BaseException as exc:
        print(
            f"[simulation] startSimulation FAIL; category="
            f"{classify_runtime_failure(exc)}; {type(exc).__name__}: {exc}",
            file=sys.stderr,
        )
        raise
    state = int(sim.scene.simulation.state)
    sim_time = _read_simulation_float(sim.scene.simulation, "time")
    time_step = _read_simulation_float(sim.scene.simulation, "timeStep")
    if sim_time is None:
        print(f"[simulation] startSimulation RETURN; state={state}")
        return
    print(f"[simulation] startSimulation RETURN; state={state}; sim_time={sim_time:.6f}s")
    if time_step is not None and time_step > 0:
        max_startup_time = time_step + max(1e-6, time_step * 0.1)
        if sim_time > max_startup_time:
            raise RuntimeError(
                "Simulation time already advanced before the first client step "
                f"(sim_time={sim_time:.6f}s, timeStep={time_step:.6f}s). "
                "Stepping synchronization is not pausing the simulation; check "
                "CoppeliaSim ZMQ Remote API v2 stepping mode and ensure no other "
                "client or script is stepping the simulation."
            )


def classify_runtime_failure(error, simulation_state=None):
    message = str(error).lower()
    if isinstance(error, TimeoutError) or "timed out" in message or "timeout" in message:
        return "ZMQ/Remote API timeout"
    if "lua" in message or ("script" in message and "error" in message):
        return "CoppeliaSim Lua/script error"
    if simulation_state == 0 and "stop" in message:
        return "CoppeliaSim already stopped"
    if "remote api" in message or "zmq" in message:
        return "Remote API failure (possible blocked/disconnected call)"
    return "Python/runtime failure"


def load_audited_joint_position_snapshot(robot_cfg):
    inventory_path = Path(robot_cfg["limits_source"])
    if not inventory_path.is_absolute():
        inventory_path = ROOT / inventory_path
    with inventory_path.open("r", encoding="utf-8") as handle:
        inventory = json.load(handle)
    positions_by_path = {
        joint["path"]: float(joint["current_position"])
        for joint in inventory["model"]["joints"]
    }
    return np.asarray(
        [positions_by_path[path] for path in robot_cfg["joint_paths"]], dtype=float
    ), inventory_path


class Cell:
    def __init__(self, sim, configuration=None):
        self.sim = sim
        self.scene = sim.scene
        self.configuration = configuration or DEFAULT_CONFIG
        self.verbose_motion = False
        self.workspace = self.configuration["workspace"]
        self.tube_cfg = self.configuration["tube"]["test_tube"]
        self.task_cfg = self.configuration["task"]["task"]
        self.geometry_cfg = self.configuration["task"]["scene_geometry"]
        self.objects = self.configuration["scene"]["objects"]
        self.models = self.configuration["models"]
        self.robot_cfg = self.configuration["robot"]["robot"]
        self.robot_link_paths = (
            f"{self.objects['robot_root']}/link1_visible",
            *(f"{path}/link/link{index + 2}_visible"
              for index, path in enumerate(self.objects["robot_joint_paths"])),
        )
        self.table_z = self.workspace["robot"]["base_position"][2]
        self.jaw_target = self.task_cfg["jaw_open_position"]
        self.model_roots = (self.objects["robot_root"], self.objects["gripper_root"])
        self.build_object_paths = (
            *self.model_roots,
            self.objects["world_anchor"],
            self.objects["table"],
            self.objects["source_fixture"],
            self.objects["destination_fixture"],
            self.objects["test_tube"],
        )
        self.required_object_paths = (
            *self.model_roots,
            self.objects["robot_script"],
            *self.robot_link_paths,
            *self.objects["robot_joint_paths"],
            self.objects["flange"],
            self.objects["gripper_script"],
            self.objects["gripper_jaw"],
            self.objects["gripper_tcp"],
            self.objects["left_finger_contact"],
            self.objects["right_finger_contact"],
            self.objects["world_anchor"],
            self.objects["table"],
            self.objects["source_fixture"],
            self.objects["destination_fixture"],
            self.objects["test_tube"],
        )
        self.joint_paths = list(self.objects["robot_joint_paths"])
        self.task_state = TaskStateMachine()
        self.collision_observations = []
        self.grasp_observations = []
        self.grasp_reference_relative_pose = None
        self._runtime_stage = "setup"
        self._last_collision_result = {"status": "not queried"}
        self._last_simulation_state = None
        self.step_index = 0
        self.trial_recorder = None
        self.current_task_stage = "task_setup"

    @staticmethod
    def object_name(path):
        return path.rstrip("/").rsplit("/", 1)[-1]

    # ---------- scene ----------
    def disc(self, name, radius, height, pos, dynamic=False, respondable=False, mass=None):
        shape = self.scene.createObject({
            "type": "shape", "name": name,
            "cylinder": {"radius": radius, "length": height, "open": False},
            "dynamics.dynamic": bool(dynamic),
        })
        shape.dynamics.dynamic = bool(dynamic)
        shape.dynamics.respondable = bool(respondable)
        if respondable:
            shape.collidable = True
        if mass is not None:
            shape.dynamics.mass = float(mass)
        shape.setPose([*pos, 0.0, 0.0, 0.0, 1.0])
        return shape

    def build(self):
        existing = [
            path for path in self.build_object_paths
            if _scene_object_or_none(self.scene, path) is not None
        ]
        if existing:
            raise RuntimeError(
                f"{', '.join(existing)} already exists. Use a new empty scene with --build-scene."
            )

        model_config = self.models["robot"]
        ur5_file = resolve_robot_model_path(
            model_config, project_root=ROOT, environ=os.environ
        )
        gripper_file = ROOT / self.models["gripper"]["project_relative_path"]
        for file in (ur5_file, gripper_file):
            require_model_file(file)

        base = self.workspace["robot"]["base_position"]
        ur5, _ = self.scene.loadModel(str(ur5_file))
        self.ur5 = ur5
        ur5.setPose([*base, *floats(ur5.getPose())[3:]])
        self.joint_paths = list(self.objects["robot_joint_paths"])
        self.joints = [self.scene.getObject(p) for p in self.joint_paths]
        rg2, _ = self.scene.loadModel(str(gripper_file))
        self.gripper = rg2
        self.jaw = self.scene.getObject(self.objects["gripper_jaw"])
        self.tcp = self.scene.getObject(self.objects["gripper_tcp"])

        flange = self.scene.getObject(self.objects["flange"])
        self.flange = flange
        mount = floats(flange.getPose())
        rg2.parent = flange.handle
        rg2.setPose(mount.tolist())
        wrist = floats(self.joints[-1].getPose())[:3]
        if (np.linalg.norm(floats(self.tcp.getPose())[:3] - wrist)
                <= np.linalg.norm(mount[:3] - wrist)):
            raise RuntimeError("RG2 is mounted backwards; check the flange orientation")

        # World anchor used to release objects without changing their pose
        self.anchor = self.scene.createObject({
            "type": "dummy", "name": self.object_name(self.objects["world_anchor"]),
            "size": self.geometry_cfg["world_anchor_size"],
        })

        self.table = self.disc(
            self.object_name(self.objects["table"]),
            self.geometry_cfg["table_radius"],
            self.geometry_cfg["table_height"],
            [base[0], base[1], self.table_z + self.geometry_cfg["table_z_offset_from_robot_base"]],
            dynamic=False,
            respondable=True,
        )
        
        for joint in self.joints:
            joint.joint.position = 0.0
        racks = self.workspace["racks"]
        self.source = np.array(racks["source"]["position"], float)
        self.dest = np.array(racks["destination"]["position"], float)
        fixtures = []
        for path, pos in ((self.objects["source_fixture"], self.source),
                          (self.objects["destination_fixture"], self.dest)):
            fixtures.append(self.disc(
                self.object_name(path),
                self.geometry_cfg["fixture_radius"],
                self.geometry_cfg["fixture_height"],
                [pos[0], pos[1], pos[2] + self.geometry_cfg["fixture_z_offset"]],
                dynamic=False,
                respondable=True,
            ))
        self.source_fixture, self.destination_fixture = fixtures

        length = self.tube_cfg["length"]
        self.tube = self.disc(self.object_name(self.objects["test_tube"]),
                              self.tube_cfg["outer_diameter"] / 2, length,
                              [self.source[0], self.source[1], self.source[2] + length / 2],
                              dynamic=True, respondable=True, mass=self.tube_cfg["mass"])
        self.left_finger = self.scene.getObject(self.objects["left_finger_contact"])
        self.right_finger = self.scene.getObject(self.objects["right_finger_contact"])
        self.configure_contact_geometry()

    def bind(self):
        aliases = enumerate_scene_aliases(self.scene)
        objects = resolve_required_objects(self.scene, aliases, self.required_object_paths)
        self.ur5 = objects[self.objects["robot_root"]]
        self.joint_paths = list(self.objects["robot_joint_paths"])
        self.joints = [objects[path] for path in self.joint_paths]
        self.gripper = objects[self.objects["gripper_root"]]
        self.flange = objects[self.objects["flange"]]
        self.jaw = objects[self.objects["gripper_jaw"]]
        self.tcp = objects[self.objects["gripper_tcp"]]
        self.left_finger = objects[self.objects["left_finger_contact"]]
        self.right_finger = objects[self.objects["right_finger_contact"]]
        self.anchor = objects[self.objects["world_anchor"]]
        self.table = objects[self.objects["table"]]
        self.source_fixture = objects[self.objects["source_fixture"]]
        self.destination_fixture = objects[self.objects["destination_fixture"]]
        self.tube = objects[self.objects["test_tube"]]
        racks = self.workspace["racks"]
        self.source = np.array(racks["source"]["position"], float)
        self.dest = np.array(racks["destination"]["position"], float)

    def setup_collision_monitoring(self):
        """
        Set up collision shape references needed for check_collisions().
        This is a subset of what build_arm() does, extracted for diagnostics
        that need collision checking before full arm initialization.
        """
        self.ur5_link_shapes = [
            (index, path, self.scene.getObject(path))
            for index, path in enumerate(self.robot_link_paths, start=1)
        ]
        self.collision_objects = [
            (path, self.scene.getObject(path)) for path in (
                self.objects["table"], self.objects["source_fixture"],
                self.objects["destination_fixture"], self.objects["test_tube"],
            )
        ]
        self.expected_contact_pairs = {
            frozenset((int(self.left_finger.handle), int(self.tube.handle))),
            frozenset((int(self.right_finger.handle), int(self.tube.handle))),
        }

    def build_arm(self):
        dof = self.robot_cfg["degrees_of_freedom"]
        if len(self.joints) != dof:
            raise RuntimeError(f"Resolved {len(self.joints)} robot joints; expected {dof}.")
        joint_types = []
        bounds = []
        velocities = []
        accelerations = []
        positions = []
        poses = []
        for path, joint in zip(self.robot_cfg["joint_paths"], self.joints):
            try:
                joint_type = str(joint.joint.type)
                joint_bounds = floats(joint.bounds)
                limits = floats(joint.maxVelAccelJerk)
                if limits.shape != (3,):
                    raise RuntimeError("expected velocity, acceleration, and jerk limits")
                max_velocity, max_acceleration = limits[:2]
                position = float(joint.joint.position)
                pose = floats(joint.getPose())
            except Exception as exc:
                raise RuntimeError(f"Could not inspect configured robot joint {path}: {exc}") from exc
            if pose.shape != (7,):
                raise RuntimeError(f"Robot joint pose at {path} must contain position and quaternion values.")
            joint_types.append(joint_type)
            bounds.append(joint_bounds)
            velocities.append(max_velocity)
            accelerations.append(max_acceleration)
            positions.append(position)
            poses.append(pose)
        self.bounds, self.q = validate_joint_snapshot(
            self.robot_cfg, self.joint_paths, joint_types,
            bounds, velocities, positions, accelerations,
        )
        tcp = floats(self.tcp.getPose())
        if tcp.shape != (7,) or not np.isfinite(tcp).all():
            raise RuntimeError("Configured tool-tip candidate pose must contain seven finite values.")
        root_pose = floats(self.ur5.getPose())
        flange_pose = floats(self.flange.getPose())
        if root_pose.shape != (7,) or not np.isfinite(root_pose).all():
            raise RuntimeError("Configured robot base frame pose must contain seven finite values.")
        if flange_pose.shape != (7,) or not np.isfinite(flange_pose).all():
            raise RuntimeError("Configured flange candidate pose must contain seven finite values.")
        base_expected = np.asarray(self.workspace["robot"]["base_position"], float)
        base_tolerance = self.robot_cfg["base_position_tolerance_m"]
        base_error = float(np.linalg.norm(root_pose[:3] - base_expected))
        if base_error > base_tolerance:
            raise RuntimeError(
                f"Robot base frame {self.robot_cfg['base_frame']} is {base_error * 1000:.2f} mm "
                f"from configured base position; allowed config consistency tolerance is "
                f"{base_tolerance * 1000:.2f} mm."
            )
        flange_rotation = quat_to_matrix(flange_pose[3:])
        tcp_rotation = quat_to_matrix(tcp[3:])
        self.frame_report = {
            "base_pose": root_pose,
            "flange_path": self.robot_cfg["flange_candidate_frame"],
            "flange_pose": flange_pose,
            "tool_tip_path": self.robot_cfg["tool_tip_candidate_frame"],
            "tool_tip_pose": tcp,
            "tool_tip_offset_from_flange_m": flange_rotation.T @ (tcp[:3] - flange_pose[:3]),
            "tool_tip_rotation_from_flange": flange_rotation.T @ tcp_rotation,
            "base_position_error_m": base_error,
        }
        self.arm = Arm(
            [p[:3] for p in poses], [quat_to_matrix(p[3:])[:, 2] for p in poses],
            tcp[:3], tcp_rotation, self.q, self.bounds[:, 0], self.bounds[:, 1])
        self.ur5_link_shapes = [
            (index, path, self.scene.getObject(path))
            for index, path in enumerate(self.robot_link_paths, start=1)
        ]
        self.collision_objects = [
            (path, self.scene.getObject(path)) for path in (
                self.objects["table"], self.objects["source_fixture"],
                self.objects["destination_fixture"], self.objects["test_tube"],
            )
        ]
        self.expected_contact_pairs = {
            frozenset((int(self.left_finger.handle), int(self.tube.handle))),
            frozenset((int(self.right_finger.handle), int(self.tube.handle))),
        }

    def report_robot_binding(self):
        self._runtime_log(
            f"UR5 bound: path={self.objects['robot_root']}; "
            f"handle={int(self.ur5.handle)}; joint_count={len(self.joints)}"
        )
        for path, joint in zip(self.joint_paths, self.joints):
            self._runtime_log(
                f"UR5 joint binding: path={path}; handle={int(joint.handle)}; "
                f"position_rad={float(joint.joint.position):.12g}"
            )
        visible_shapes = []
        for _index, path, shape in self.ur5_link_shapes:
            visible = bool(shape.visible)
            visible_shapes.append(visible)
            self._runtime_log(
                f"UR5 shape binding: path={path}; handle={int(shape.handle)}; visible={visible}"
            )
        if not any(visible_shapes):
            raise RuntimeError("No audited UR5 link shape is visible in the loaded scene")
        self.report_joint_control_diagnostics()

    def report_joint_control_diagnostics(self):
        rows = collect_joint_control_diagnostics(self.joint_paths, self.joints)
        for row in rows:
            self._runtime_log(
                "UR5 joint control properties: "
                + json.dumps(row, sort_keys=True, default=str, separators=(",", ":"))
            )
        return rows

    def validate_startup_control_configuration(self):
        rows = collect_joint_control_diagnostics(self.joint_paths, self.joints)
        joint_mode = getattr(getattr(self.sim, "jointMode", None), "dynamic", None)
        position_mode = getattr(
            getattr(self.sim, "jointDynamicsCtrlMode", None), "position", None
        )
        errors = []
        if joint_mode is None:
            errors.append("CoppeliaSim API-2 dynamic joint mode enum is unavailable.")
        if position_mode is None:
            errors.append("CoppeliaSim API-2 position dynamics-control enum is unavailable.")
        if joint_mode is not None and position_mode is not None:
            errors.extend(validate_joint_control_diagnostics(
                rows, dynamic_mode=joint_mode, position_mode=position_mode
            ))

        script_path = self.objects["robot_script"]
        try:
            script_object = self.scene.getObject(script_path)
            linked_script = self.sim.Object(int(script_object.script.handle))
            errors.extend(validate_robot_script_quiescent(script_path, linked_script))
        except Exception as exc:
            errors.append(
                f"{script_path}: cannot inspect the attached script through API-2 "
                f"({type(exc).__name__}: {exc}); inspect the model script in CoppeliaSim GUI."
            )
        if errors:
            raise RuntimeError(
                "UR5 startup control preflight failed:\n- " + "\n- ".join(errors)
            )
        self._runtime_log(
            "UR5 startup control configuration is readable and writable through API-2; "
            "this does not establish dynamic hold performance."
        )
        return rows

    def measured_joint_positions(self):
        positions = np.asarray(
            [float(joint.joint.position) for joint in self.joints], dtype=float
        )
        if positions.shape != (self.robot_cfg["degrees_of_freedom"],) or not np.isfinite(positions).all():
            raise RuntimeError("Runtime joint positions must be finite and match the configured DOF.")
        return positions

    def hold_joints_until_stable(self, stage="startup"):
        previous = self.measured_joint_positions()
        commanded_target = previous.copy()
        self.command(previous)
        tolerance = self.robot_cfg["audit_comparison_tolerance"]
        max_steps = self.task_cfg["tcp_settle_max_steps"]
        required_stable_steps = 3
        stable_steps = 0
        
        print(f"[joint-hold:{stage}] commanded target rad: {commanded_target.tolist()}")
        
        # PART B: Log simulation time before/after every step and collision query
        print(f"[audit:{stage}] === SIMULATION TIME TRACKING ===")
        try:
            sim_time_initial = float(self.scene.simulation.time)
            print(f"[audit:{stage}] Initial simulation time: {sim_time_initial:.6f}s")
        except Exception as e:
            print(f"[audit:{stage}] Initial sim time query FAILED: {e}")
            sim_time_initial = None
        
        for step in range(1, max_steps + 1):
            # PART B: Log simulation time and wall time before step
            wall_time_before_step = time.monotonic()
            try:
                sim_time_before_step = float(self.scene.simulation.time)
            except:
                sim_time_before_step = None
            
            self.step()
            
            # PART B: Log simulation time and wall time after step
            wall_time_after_step = time.monotonic()
            try:
                sim_time_after_step = float(self.scene.simulation.time)
            except:
                sim_time_after_step = None
            
            current = self.measured_joint_positions()
            drift = current - commanded_target
            max_drift = float(np.max(np.abs(drift)))
            
            # Calculate time deltas
            wall_dt_step = wall_time_after_step - wall_time_before_step
            if sim_time_before_step is not None and sim_time_after_step is not None:
                sim_dt_step = sim_time_after_step - sim_time_before_step
                print(f"[joint-hold:{stage}] step {step}: wall_dt={wall_dt_step:.6f}s, sim_dt={sim_dt_step:.6f}s, sim_time={sim_time_after_step:.6f}s")
            else:
                print(f"[joint-hold:{stage}] step {step}: wall_dt={wall_dt_step:.6f}s, sim_time=N/A")
            
            print(f"[joint-hold:{stage}] step {step}: measured rad: {current.tolist()}")
            print(f"[joint-hold:{stage}] step {step}: drift from target rad: {drift.tolist()}")
            print(f"[joint-hold:{stage}] step {step}: max_drift: {max_drift:.9f} rad ({np.degrees(max_drift):.6f} deg)")

            if max_drift > tolerance:
                raise RuntimeError(
                    f"Robot joints drifted from the commanded hold target during {stage} "
                    f"at step {step}; maximum drift was {max_drift:.9g} rad "
                    f"(allowed {tolerance:.9g} rad)."
                )
            
            max_change = float(np.max(np.abs(current - previous)))
            if max_change <= tolerance:
                stable_steps += 1
                if stable_steps >= required_stable_steps:
                    self.q = current.copy()
                    print(f"[joint-hold:{stage}] stable after {step} steps; measured rad: {current.tolist()}")
                    return current
            else:
                stable_steps = 0
            previous = current
        
        raise RuntimeError(
            f"Robot joints did not stabilize within {max_steps} steps; "
            f"last maximum change was {max_change:.9g} rad."
        )

    def _runtime_log(self, message):
        print(f"[runtime-diagnostic] {message}")

    def _log_audit_joint_comparison(self, label, measured, audited):
        delta = np.asarray(measured, float) - np.asarray(audited, float)
        self._runtime_log(f"{label} measured q rad: {np.asarray(measured).tolist()}")
        self._runtime_log(f"{label} audit-scene snapshot q rad: {np.asarray(audited).tolist()}")
        self._runtime_log(f"{label} measured-minus-audit q rad: {delta.tolist()}")
        self._runtime_log(
            f"{label} max deviation from audit-scene snapshot: "
            f"{float(np.max(np.abs(delta))):.12g} rad "
            "(snapshot is not an approved home configuration)"
        )

    def verify_kinematics_with_probe(self):
        start = self.measured_joint_positions()
        self.q = start.copy()
        try:
            audited_q, audit_path = load_audited_joint_position_snapshot(self.robot_cfg)
            self._runtime_log(f"joint-position snapshot source: {audit_path}")
            self._log_audit_joint_comparison("probe start", start, audited_q)
        except Exception as exc:
            audited_q = None
            self._runtime_log(
                f"could not load audited joint-position snapshot: "
                f"{type(exc).__name__}: {exc}"
            )

        workspace_home = np.asarray(self.workspace["targets"]["home"], float)
        runtime_home = np.asarray(self.configured_targets()["home"], float)
        home_difference = runtime_home - workspace_home
        self._runtime_log(f"workspace.yaml targets.home m: {workspace_home.tolist()}")
        self._runtime_log(f"configured_targets() home m: {runtime_home.tolist()}")
        self._runtime_log(f"runtime-minus-configured home m: {home_difference.tolist()}")
        if not np.allclose(workspace_home, runtime_home, rtol=0, atol=1e-12):
            raise RuntimeError(
                "workspace.yaml targets.home disagrees with configured_targets(); "
                "runtime motion refused"
            )

        before_tcp = floats(self.tcp.getPose())[:3]
        before_prediction = self.arm.chain(start)[0]
        print(f"[kinematic-probe] starting joints rad: {start.tolist()}")
        print(f"[kinematic-probe] starting measured TCP m: {before_tcp.tolist()}")
        print(f"[kinematic-probe] starting predicted TCP m: {before_prediction.tolist()}")

        probe_joint = 2
        probe_delta = 0.01
        probe_value = start[probe_joint] + probe_delta
        if probe_value > self.bounds[probe_joint, 1]:
            probe_delta = -probe_delta
            probe_value = start[probe_joint] + probe_delta
        if probe_value < self.bounds[probe_joint, 0]:
            raise RuntimeError("No safe 0.01 rad probe direction is available for joint 3.")
        probe_goal = start.copy()
        probe_goal[probe_joint] = probe_value
        print(f"[kinematic-probe] commanded goal rad: {probe_goal.tolist()}")
        try:
            self.move_joints(probe_goal, diagnostic_label="kinematic probe")
        except BaseException as exc:
            self._runtime_log(
                f"kinematic probe failed: {classify_runtime_failure(exc, self._last_simulation_state)}"
            )
            raise

        measured_joints = self.measured_joint_positions()
        measured_tcp = floats(self.tcp.getPose())[:3]
        predicted_tcp = self.arm.chain(measured_joints)[0]
        tcp_error = float(np.linalg.norm(predicted_tcp - measured_tcp))
        observed_joint_delta = abs(float(measured_joints[probe_joint] - start[probe_joint]))
        tolerance = self.task_cfg["tcp_settle_tolerance"]
        print(f"[kinematic-probe] measured joints rad: {measured_joints.tolist()}")
        print(f"[kinematic-probe] measured TCP m: {measured_tcp.tolist()}")
        print(f"[kinematic-probe] predicted TCP m: {predicted_tcp.tolist()}")
        print(
            f"[kinematic-probe] TCP model error: {tcp_error * 1000:.3f} mm "
            f"(limit {tolerance * 1000:.3f} mm)"
        )
        if observed_joint_delta <= self.robot_cfg["audit_comparison_tolerance"]:
            raise RuntimeError("Joint 3 did not move during the kinematic consistency probe.")
        if tcp_error > tolerance:
            raise RuntimeError(
                f"Kinematic consistency probe failed: predicted TCP differs from measured "
                f"TCP by {tcp_error * 1000:.1f} mm; limit is {tolerance * 1000:.1f} mm."
            )

        self._runtime_log("returning to captured startup joint configuration")
        self.move_joints(start, diagnostic_label="post-probe return")
        returned_joints = self.hold_joints_until_stable("post-probe return")
        if audited_q is not None:
            self._log_audit_joint_comparison("probe return", returned_joints, audited_q)
        self.build_arm()
        self.validate_targets()

    def measure_startup_clearance(self):
        """
        Stage 0.3 diagnostic: measure link3/table clearance during startup steps.
        
        This diagnostic measures the minimum Z clearance between link3_visible and Table
        bounding boxes at each step of hold_joints_until_stable() to determine if/when
        clearance becomes negative (collision condition).
        
        NO modifications to production code paths, configuration, or scene files.
        """
        print("[clearance-diagnostic] Starting link3/table clearance measurement")
        print("[clearance-diagnostic] Target objects: /UR5/joint/link/joint/link/link3_visible and /Table")
        
        # Locate target objects
        try:
            link3_obj = self.scene.getObject("/UR5/joint/link/joint/link/link3_visible")
            table_obj = self.scene.getObject("/Table")
            link3_handle = link3_obj.handle
            table_handle = table_obj.handle
            print(f"[clearance-diagnostic] link3_visible handle: {link3_handle}")
            print(f"[clearance-diagnostic] Table handle: {table_handle}")
        except Exception as exc:
            print(f"[clearance-diagnostic] FAILED to locate objects: {type(exc).__name__}: {exc}")
            raise RuntimeError(f"Cannot locate required objects for clearance measurement: {exc}")
        
        # Measure initial clearance before any simulation steps
        def get_clearance():
            """Calculate clearance = link3_min_z - table_max_z using poses"""
            try:
                # Get poses in world frame
                link3_pose = floats(link3_obj.getPose())
                table_pose = floats(table_obj.getPose())
                # For clearance, use Z positions as approximation
                # (This is simpler than bounding boxes but less precise)
                link3_z = link3_pose[2]
                table_z = table_pose[2]
                # Approximate: table is 0.05m thick (from config), link3 has ~0.03m radius
                table_max_z = table_z + 0.025  # half thickness
                link3_min_z = link3_z - 0.03    # approximate radius
                clearance = link3_min_z - table_max_z
                return clearance, link3_min_z, table_max_z
            except Exception as exc:
                print(f"[clearance-diagnostic] ERROR reading poses: {type(exc).__name__}: {exc}")
                return None, None, None
        
        # Initial measurement before any steps
        clearance_initial, link3_z_initial, table_z_initial = get_clearance()
        if clearance_initial is not None:
            print(f"[clearance-diagnostic] Initial state (before steps):")
            print(f"[clearance-diagnostic]   link3_min_z: {link3_z_initial * 1000:.6f} mm")
            print(f"[clearance-diagnostic]   table_max_z: {table_z_initial * 1000:.6f} mm")
            print(f"[clearance-diagnostic]   clearance: {clearance_initial * 1000:.6f} mm")
        else:
            print(f"[clearance-diagnostic] Initial measurement FAILED")
        
        # Now step through hold_joints_until_stable with per-step measurements
        print("[clearance-diagnostic] Beginning stepped hold_joints_until_stable...")
        
        previous = None
        max_steps = 300
        settle_tolerance = self.robot_cfg["audit_comparison_tolerance"]
        
        for step_num in range(1, max_steps + 1):
            # Execute one simulation step
            self.step()
            
            # Measure current joint positions
            current = self.measured_joint_positions()
            
            # Measure clearance after this step
            clearance, link3_z, table_z = get_clearance()
            
            # Check collision state
            collision_events = self.check_collisions()
            collision_count = len([e for e in collision_events if e["collided"]])
            
            # Log step measurement
            print(f"[clearance-diagnostic] Step {step_num}:")
            if clearance is not None:
                print(f"[clearance-diagnostic]   link3_min_z: {link3_z * 1000:.6f} mm")
                print(f"[clearance-diagnostic]   table_max_z: {table_z * 1000:.6f} mm")
                print(f"[clearance-diagnostic]   clearance: {clearance * 1000:.6f} mm")
            else:
                print(f"[clearance-diagnostic]   clearance: MEASUREMENT_FAILED")
            print(f"[clearance-diagnostic]   collision_count: {collision_count}")
            
            if clearance is not None and clearance < 0:
                print(f"[clearance-diagnostic] NEGATIVE CLEARANCE detected at step {step_num}")
            
            if collision_count > 0:
                print(f"[clearance-diagnostic] COLLISION detected at step {step_num}")
                # Let the collision monitor raise the actual error
                break
            
            # Check joint stability
            if previous is not None:
                delta = np.asarray(current, float) - np.asarray(previous, float)
                max_change = float(np.max(np.abs(delta)))
                if max_change <= settle_tolerance:
                    print(f"[clearance-diagnostic] Joints stabilized at step {step_num}")
                    print(f"[clearance-diagnostic] Final clearance: {clearance * 1000:.6f} mm")
                    return current
            
            previous = current
        
        raise RuntimeError(
            f"[clearance-diagnostic] Robot joints did not stabilize within {max_steps} steps"
        )

    def initialize_runtime_motion(self):
        stages = (
            ("startup joint hold", self.hold_joints_until_stable),
            ("build arm model", self.build_arm),
            ("validate configured targets", self.validate_targets),
            ("kinematic probe and return", self.verify_kinematics_with_probe),
        )
        for label, action in stages:
            self._runtime_stage = label
            self._runtime_log(f"stage BEGIN: {label}")
            try:
                action()
            except BaseException as exc:
                self._runtime_log(
                    f"stage FAIL: {label}; category="
                    f"{classify_runtime_failure(exc, self._last_simulation_state)}; "
                    f"error={type(exc).__name__}: {exc}"
                )
                raise
            self._runtime_log(f"stage PASS: {label}")
        self._runtime_stage = "ready"

    def configure_contact_geometry(self):
        """Enable configured prototype dynamics and static support contact surfaces."""
        self.tube.collidable = True
        self.tube.dynamics.dynamic = True
        self.tube.dynamics.respondable = True
        self.tube.dynamics.mass = float(self.tube_cfg["mass"])
        for finger in (self.left_finger, self.right_finger):
            finger.collidable = True
            finger.dynamics.respondable = True
        for support in (
            getattr(self, "table", None),
            getattr(self, "source_fixture", None),
            getattr(self, "destination_fixture", None),
        ):
            if support is not None:
                support.collidable = True
                support.dynamics.respondable = True

    def grasp_evidence(self):
        evidence = read_contact_evidence(
            self.tube, self.gripper, self.left_finger, self.right_finger
        )
        observation = {
            "step": self.step_index,
            "task_state": self.task_state.state.value,
            "tube_dynamic": evidence.tube_dynamic,
            "tube_respondable": evidence.tube_respondable,
            "tube_parent_handle": evidence.tube_parent_handle,
            "left_contact": evidence.left_contact,
            "right_contact": evidence.right_contact,
            "finger_surfaces_ready": evidence.finger_surfaces_ready,
            "tube_pose_world_xyzw": floats(self.tube.getPose()).tolist(),
        }
        self.grasp_observations.append(observation)
        trial_recorder = getattr(self, "trial_recorder", None)
        if trial_recorder is not None:
            trial_recorder.record_contact_observation(observation)
        print("[contact-evidence] " + json.dumps(observation, sort_keys=True, separators=(",", ":")))
        return evidence

    def verify_grasp(self):
        try:
            verified = verify_contact_grasp(self.grasp_evidence())
        except ContactGraspError as exc:
            observation = self.grasp_observations[-1]
            observation["verification_error"] = str(exc)
            print(
                "[contact-evidence-detail] "
                + json.dumps(observation, sort_keys=True, separators=(",", ":"))
            )
            raise
        if self.task_state.state is TaskState.GRASP:
            if self.grasp_reference_relative_pose is None:
                self.capture_grasp_reference_pose()
            self.grasp_observations[-1]["tube_pose_tcp_xyzw"] = (
                self.grasp_reference_relative_pose.tolist()
            )
        elif self.task_state.state in {
            TaskState.LIFT, TaskState.DESTINATION_APPROACH, TaskState.LOWER,
        }:
            if self.grasp_reference_relative_pose is None:
                raise ContactGraspError(
                    "Grasp relative-pose reference was not captured during GRASP"
                )
            current_relative_pose = self.tube_pose_in_tcp_frame()
            observation = self.grasp_observations[-1]
            observation["tube_pose_tcp_xyzw"] = current_relative_pose.tolist()
            try:
                drift = verify_grasp_pose(
                    self.grasp_reference_relative_pose,
                    current_relative_pose,
                    tolerance_mm=3.0,
                    orientation_tolerance_degrees=GRASP_ORIENTATION_TOLERANCE_DEGREES,
                )
            except ContactGraspError as exc:
                observation["verification_error"] = str(exc)
                print(
                    "[contact-evidence-detail] "
                    + json.dumps(observation, sort_keys=True, separators=(",", ":"))
                )
                raise
            observation.update(drift)
        print(
            "[contact-evidence-detail] "
            + json.dumps(self.grasp_observations[-1], sort_keys=True, separators=(",", ":"))
        )
        return verified

    def tube_pose_in_tcp_frame(self):
        try:
            pose = floats(self.tube.getPose({"relativeToObject": self.tcp.handle}))
        except Exception as exc:
            raise ContactGraspError(
                f"Could not read tube pose relative to TCP: {exc}"
            ) from exc
        verify_grasp_pose(pose, pose)
        return pose

    def capture_grasp_reference_pose(self):
        if self.task_state.state is not TaskState.GRASP:
            raise ContactGraspError(
                "Grasp relative-pose reference can only be captured in GRASP"
            )
        self.grasp_reference_relative_pose = self.tube_pose_in_tcp_frame().copy()
        return self.grasp_reference_relative_pose

    def verify_release(self):
        """Require contact loss and a stable tube pose within the configured destination gate."""
        expected_position = np.asarray(self.dest, dtype=float) + np.array(
            [0.0, 0.0, float(self.tube_cfg["length"]) / 2.0]
        )
        placement_tolerance = float(self.task_cfg["placement_check_tolerance"])
        stable_reference = None
        stable_samples = 0
        last_position_error = float("inf")
        for _ in range(self.task_cfg["tcp_settle_max_steps"]):
            evidence = verify_released(self.grasp_evidence())
            pose = np.asarray(self.grasp_observations[-1]["tube_pose_world_xyzw"], dtype=float)
            last_position_error = float(np.linalg.norm(pose[:3] - expected_position))
            observation = self.grasp_observations[-1]
            observation["destination_position_error_m"] = last_position_error
            if strictly_under_tolerance(last_position_error, placement_tolerance):
                if stable_reference is None:
                    stable_reference = pose.copy()
                    stable_samples = 1
                else:
                    drift = verify_grasp_pose(
                        stable_reference, pose, tolerance_mm=3.0,
                        orientation_tolerance_degrees=GRASP_ORIENTATION_TOLERANCE_DEGREES,
                    )
                    observation.update({
                        "released_translation_drift_mm": drift["translation_drift_mm"],
                        "released_rotation_drift_degrees": drift["rotation_drift_degrees"],
                    })
                    stable_samples += 1
                observation["release_stable_samples"] = stable_samples
                if stable_samples >= 3:
                    print(
                        "[release-evidence] PASS: bilateral contact lost; tube stable at "
                        f"destination (position_error_m={last_position_error:.9g}, "
                        f"samples={stable_samples})"
                    )
                    return evidence
            else:
                stable_reference = None
                stable_samples = 0
                observation["release_stable_samples"] = 0
            print(
                "[release-sample] "
                + json.dumps(observation, sort_keys=True, separators=(",", ":"))
            )
            self.step()
        raise ContactGraspError(
            "Released tube did not remain stable at the configured destination within "
            f"{self.task_cfg['tcp_settle_max_steps']} steps; last position error was "
            f"{last_position_error:.9g} m (configured tolerance "
            f"{placement_tolerance:.9g} m)."
        )

    def close_until_contact(self):
        """Close through the embedded RG2 script and stop the close sequence on bilateral contact."""
        self.grasp_reference_relative_pose = None
        self.jaw_target = self.task_cfg["jaw_hold_position"]
        for _ in range(self.task_cfg["jaw_settle_max_steps"]):
            self.step()
            evidence = self.grasp_evidence()
            if evidence.bilateral_contact:
                verified = verify_contact_grasp(evidence)
                if self.grasp_reference_relative_pose is None:
                    self.capture_grasp_reference_pose()
                self.grasp_observations[-1]["tube_pose_tcp_xyzw"] = (
                    self.grasp_reference_relative_pose.tolist()
                )
                print(
                    "[contact-evidence-detail] "
                    + json.dumps(
                        self.grasp_observations[-1], sort_keys=True, separators=(",", ":")
                    )
                )
                print("Bilateral dynamic tube contact detected; RG2 script remains sole joint writer")
                return verified
        raise RuntimeError("RG2 closed to its configured step limit without bilateral tube contact")

    # ---------- motion ----------
    def _rg2_signal_for_target(self):
        """Map the configured jaw target to the RG2 script's open/close signal."""
        target = float(self.jaw_target)
        if np.isclose(
            target,
            float(self.task_cfg["jaw_open_position"]),
            rtol=0.0,
            atol=1e-12,
        ):
            return 1
        if np.isclose(
            target,
            float(self.task_cfg["jaw_hold_position"]),
            rtol=0.0,
            atol=1e-12,
        ):
            return 0
        raise RuntimeError(
            f"Jaw target {target:.9g} m does not match the configured RG2 "
            "open or close target."
        )

    def step(self):
        position = float(self.jaw.joint.position)
        signal_value = self._rg2_signal_for_target()
        if signal_value != getattr(self, "_last_rg2_signal_value", None):
            action = "open" if signal_value else "close"
            print(
                f"[rg2-signal] name={self.task_cfg['jaw_open_signal']} "
                f"value={signal_value} action={action} "
                f"jaw_position_m={position:.6f} target_m={self.jaw_target:.6f}"
            )
            self._last_rg2_signal_value = signal_value
        # The RG2 child script is the only joint writer; this signal selects open or close.
        diagnostics = (
            getattr(self, "verbose_motion", False)
            or getattr(self, "_runtime_stage", "").startswith("kinematic probe")
            or getattr(self, "_active_motion_diagnostic_label", None) is not None
        )
        time_step = _read_simulation_float(self.scene.simulation, "timeStep")
        sim_time_before_step = _read_simulation_float(self.scene.simulation, "time")
        if diagnostics:
            self._runtime_log("remote API call BEGIN: setIntProperty jaw signal")
        try:
            self.scene._call(
                self.scene.handle, "setIntProperty", self.task_cfg["jaw_open_signal"],
                signal_value,
            )
        except BaseException as exc:
            if diagnostics:
                self._runtime_log(
                    f"remote API call FAIL: setIntProperty; "
                    f"category={classify_runtime_failure(exc, self._last_simulation_state)}; "
                    f"error={type(exc).__name__}: {exc}"
                )
            raise
        if diagnostics:
            self._runtime_log("remote API call RETURN: setIntProperty jaw signal")
        if diagnostics:
            self._runtime_log(f"remote API call BEGIN: sim.self.step at step {self.step_index + 1}")
        step_started = time.monotonic()
        try:
            self.sim.self.step()
        except BaseException as exc:
            if diagnostics:
                self._runtime_log(
                    f"remote API call FAIL: sim.self.step after "
                    f"{time.monotonic() - step_started:.6f}s; "
                    f"category={classify_runtime_failure(exc, self._last_simulation_state)}; "
                    f"error={type(exc).__name__}: {exc}"
                )
            raise
        step_wall_dt = time.monotonic() - step_started
        self.step_index += 1
        if diagnostics:
            self._runtime_log(
                f"remote API call RETURN: sim.self.step after {step_wall_dt:.6f}s"
            )
        
        sim_time_after_step = _read_simulation_float(self.scene.simulation, "time")
        if sim_time_after_step is not None and diagnostics:
            self._runtime_log(f"simulation time after step: {sim_time_after_step:.6f}s")
        if (
            sim_time_before_step is not None
            and sim_time_after_step is not None
            and time_step is not None
            and time_step > 0
        ):
            sim_dt = sim_time_after_step - sim_time_before_step
            max_step_dt = time_step + max(1e-6, time_step * 0.1)
            if sim_dt > max_step_dt:
                raise RuntimeError(
                    "Stepping synchronization lost during step "
                    f"{self.step_index}: simulation time advanced by {sim_dt:.6f}s "
                    f"(from {sim_time_before_step:.6f}s to {sim_time_after_step:.6f}s, "
                    f"wall_dt={step_wall_dt:.6f}s) for configured timeStep "
                    f"{time_step:.6f}s. Stopping before uncommanded physics motion."
                )
        
        try:
            self._last_simulation_state = int(self.scene.simulation.state)
        except BaseException as exc:
            self._last_collision_result = {
                "status": "not queried; simulation state read failed",
                "error": f"{type(exc).__name__}: {exc}",
            }
            if diagnostics:
                self._runtime_log(
                    f"simulation state query FAIL: category="
                    f"{classify_runtime_failure(exc)}; {type(exc).__name__}: {exc}"
                )
            raise
        if diagnostics:
            self._runtime_log(
                f"simulation state after step: {self._last_simulation_state}"
            )
        if self._last_simulation_state == 0:
            self._last_collision_result = {
                "status": "not queried; CoppeliaSim reported stopped",
                "simulation_state": self._last_simulation_state,
            }
            if diagnostics:
                self._runtime_log("CoppeliaSim stopped before the collision query")
            raise RuntimeError("CoppeliaSim stopped during task execution.")
        
        sim_time_before_collision = _read_simulation_float(self.scene.simulation, "time")
        if sim_time_before_collision is not None and diagnostics:
            self._runtime_log(
                f"simulation time before collision queries: {sim_time_before_collision:.6f}s"
            )
        
        try:
            collision_started = time.monotonic()
            if diagnostics:
                self._runtime_log("remote API calls BEGIN: collision queries")
            collision_events = self.check_collisions()
            sim_time_after_collision = _read_simulation_float(self.scene.simulation, "time")
            if sim_time_after_collision is not None and diagnostics:
                self._runtime_log(
                    f"simulation time after collision queries: {sim_time_after_collision:.6f}s"
                )
            if (
                sim_time_after_step is not None
                and sim_time_after_collision is not None
                and sim_time_after_collision - sim_time_after_step > 1e-6
            ):
                drift_dt = sim_time_after_collision - sim_time_after_step
                raise RuntimeError(
                    "Stepping synchronization lost between steps: simulation time "
                    f"advanced by {drift_dt:.6f}s (from {sim_time_after_step:.6f}s to "
                    f"{sim_time_after_collision:.6f}s) while no step() call was in "
                    "progress. CoppeliaSim is free-running between remote API calls."
                )
            
            collided = [
                (event["moving_model"], event["obstacle"], event["handles"])
                for event in collision_events if event["collided"]
            ]
            self._last_collision_result = {
                "status": "checked",
                "collisions": collided,
                "query_count": len(collision_events),
            }
            if diagnostics:
                self._runtime_log(
                    f"collision queries RETURN after "
                    f"{time.monotonic() - collision_started:.6f}s; "
                    f"result={self._last_collision_result}"
                )
        except BaseException as exc:
            self._last_collision_result = {
                "status": "collision query failed",
                "error": f"{type(exc).__name__}: {exc}",
            }
            if diagnostics:
                self._runtime_log(
                    f"collision query FAIL: category="
                    f"{classify_runtime_failure(exc, self._last_simulation_state)}; "
                    f"error={type(exc).__name__}: {exc}"
                )
            raise
        if self.task_state.state in {
            TaskState.LIFT, TaskState.DESTINATION_APPROACH, TaskState.LOWER,
        }:
            self.verify_grasp()

    def check_collisions(self):
        observations = []
        try:
            for index, (first_link_index, first_path, first_shape) in enumerate(
                self.ur5_link_shapes
            ):
                for second_link_index, second_path, second_shape in self.ur5_link_shapes[index + 1:]:
                    if abs(first_link_index - second_link_index) <= 1:
                        continue
                    observations.append(self._query_and_record_collision(
                        first_path, second_path, first_shape, second_shape,
                        collision_kind="UR5 non-adjacent self-collision",
                    ))

            for _link_index, path, shape in self.ur5_link_shapes:
                for obstacle_path, obstacle in self.collision_objects:
                    if obstacle_path == self.objects["table"]:
                        observations.append(self._query_and_record_collision(
                            path, obstacle_path, shape, obstacle,
                            collision_kind="UR5 link/table collision",
                        ))

            observations.append(self._query_and_record_collision(
                self.objects["robot_root"], self.objects["gripper_root"],
                self.ur5, self.gripper,
                collision_kind="UR5/RG2 inter-model collision",
            ))

            moving_models = ((self.objects["robot_root"], self.ur5),
                             (self.objects["gripper_root"], self.gripper))
            for moving_path, moving_model in moving_models:
                for path, obstacle in self.collision_objects:
                    observations.append(self._query_and_record_collision(
                        moving_path, path, moving_model, obstacle
                    ))
        except RuntimeError:
            raise
        except Exception as exc:
            raise RuntimeError(f"Collision query failed; motion stopped: {exc}") from exc
        return observations

    def _query_and_record_collision(
        self, moving_path, obstacle_path, moving_object, obstacle, collision_kind=None
    ):
        collided, returned_handles = moving_object.checkCollision(obstacle.handle)
        collided = bool(collided)
        handles = (
            [int(getattr(handle, "handle", handle)) for handle in returned_handles]
            if collided else []
        )
        whitelist_entry = (
            self.collision_whitelist_entry(
                moving_path, obstacle_path, moving_object, obstacle, handles
            )
            if collided else None
        )
        event = {
            "moving_model": moving_path,
            "obstacle": obstacle_path,
            "collided": collided,
            "handles": handles,
            "expected_contact": whitelist_entry is not None,
            "whitelist_entry": whitelist_entry,
            "collision_kind": collision_kind,
        }
        self.collision_observations.append(event)
        if collided and whitelist_entry is None:
            detail = collision_kind or "Unexpected collision"
            raise RuntimeError(f"{detail} between {moving_path} and {obstacle_path}: {handles}")
        return event

    def collision_whitelist_entry(
        self, moving_path, obstacle_path, moving_object, obstacle, handles
    ):
        if self.is_expected_mounting_contact(
            moving_path, obstacle_path, moving_object, obstacle, handles
        ):
            return "ur5_base_table_mount"
        if self.is_expected_grasp_contact(moving_path, obstacle_path, handles):
            return "rg2_finger_test_tube_contact"
        return None

    def is_expected_mounting_contact(
        self, moving_path, obstacle_path, moving_object, obstacle, handles
    ):
        return (
            moving_path in (
                self.objects["robot_root"],
                self.robot_link_paths[0],
            )
            and obstacle_path == self.objects["table"]
            and frozenset(int(handle) for handle in handles)
            == frozenset((int(moving_object.handle), int(obstacle.handle)))
        )

    def is_expected_grasp_contact(self, moving_path, obstacle_path, handles):
        grasp_contact_states = {
            TaskState.GRASP, TaskState.LIFT, TaskState.DESTINATION_APPROACH,
            TaskState.LOWER, TaskState.RELEASE,
        }
        return (
            obstacle_path == self.objects.get("test_tube")
            and moving_path == self.objects["gripper_root"]
            and self.task_state.state in grasp_contact_states
            and frozenset(int(handle) for handle in handles) in self.expected_contact_pairs
        )

    def command(self, q):
        for joint, value in zip(self.joints, q):
            joint.joint.targetPosition = float(value)

    def move_joints(self, q_goal, speed=None, diagnostic_label=None):
        """Quintic joint-space move with zero start and end velocity."""
        speed = self.task_cfg["joint_speed"] if speed is None else speed
        q_goal = np.asarray(q_goal, float)
        if q_goal.shape != self.q.shape or not np.isfinite(q_goal).all():
            raise RuntimeError("Joint target must contain finite values for every robot joint")
        if np.any(q_goal < self.bounds[:, 0]) or np.any(q_goal > self.bounds[:, 1]):
            raise RuntimeError("Joint target is outside configured joint limits")
        start = self.q.copy()
        if np.any(start < self.bounds[:, 0]) or np.any(start > self.bounds[:, 1]):
            raise RuntimeError("Current joint state is outside configured joint limits")
        delta = np.abs(q_goal - start)
        velocity_limits = np.minimum(self.robot_cfg["maximum_joint_velocity_rad_s"], speed)
        acceleration_limits = np.asarray(self.robot_cfg["maximum_joint_acceleration_rad_s2"])
        duration = max(self.task_cfg["minimum_joint_move_duration"],
                       float(np.max(1.875 * delta / velocity_limits)),
                       float(np.max(np.sqrt(5.774 * delta / acceleration_limits))))
        steps = int(np.ceil(duration / float(self.scene.simulation.timeStep)))
        if diagnostic_label is not None:
            self._active_motion_diagnostic_label = diagnostic_label
            self._runtime_log(
                f"{diagnostic_label} BEGIN: q_seed={start.tolist()}; "
                f"q_goal={q_goal.tolist()}; steps={steps}; duration={duration:.6f}s"
            )
        try:
            for i in range(1, steps + 1):
                s = i / steps
                commanded = start + (q_goal - start) * (10 * s**3 - 15 * s**4 + 6 * s**5)
                self.command(commanded)
                try:
                    self.step()
                except BaseException as exc:
                    if diagnostic_label is not None:
                        self._log_motion_step(
                            diagnostic_label, i, steps, start, q_goal, commanded, exc
                        )
                    raise
                if diagnostic_label is not None:
                    self._log_motion_step(
                        diagnostic_label, i, steps, start, q_goal, commanded
                    )
        finally:
            if diagnostic_label is not None:
                self._active_motion_diagnostic_label = None
        self.q = np.array(q_goal, float)
        if diagnostic_label is not None:
            self._runtime_log(f"{diagnostic_label} PASS: commanded goal completed")

    def _log_motion_step(
        self, label, step_index, total_steps, q_seed, q_goal, q_commanded, error=None
    ):
        self._runtime_log(
            f"{label} step {step_index}/{total_steps}: q_seed={np.asarray(q_seed).tolist()}; "
            f"q_goal={np.asarray(q_goal).tolist()}; "
            f"q_commanded={np.asarray(q_commanded).tolist()}"
        )
        try:
            measured = self.measured_joint_positions()
            tracking = measured - np.asarray(q_commanded, float)
            predicted_commanded = self.arm.chain(q_commanded)[0]
            predicted_measured = self.arm.chain(measured)[0]
            measured_tcp = floats(self.tcp.getPose())[:3]
            self._runtime_log(f"{label} step measured_q={measured.tolist()}")
            self._runtime_log(f"{label} step tracking_error_rad={tracking.tolist()}")
            self._runtime_log(
                f"{label} step predicted_TCP_commanded_m={predicted_commanded.tolist()}"
            )
            self._runtime_log(
                f"{label} step predicted_TCP_measured_joints_m={predicted_measured.tolist()}"
            )
            self._runtime_log(f"{label} step measured_TCP_m={measured_tcp.tolist()}")
        except Exception as diagnostic_exc:
            self._runtime_log(
                f"{label} step state capture failed: "
                f"{type(diagnostic_exc).__name__}: {diagnostic_exc}"
            )
        self._runtime_log(
            f"{label} step collision_result={self._last_collision_result}"
        )
        if error is not None:
            self._runtime_log(
                f"{label} step STOP: category="
                f"{classify_runtime_failure(error, self._last_simulation_state)}; "
                f"{type(error).__name__}: {error}"
            )

    def _measured_joint_positions(self):
        if not hasattr(self, "joints"):
            return np.asarray([], float)
        measured = []
        for joint in self.joints:
            joint_state = getattr(joint, "joint", joint)
            value = getattr(joint_state, "position", None)
            if value is None:
                return np.asarray([], float)
            measured.append(float(value))
        return np.asarray(measured, float)

    def _print_motion_diagnostics(self, expected, tolerance, position_error=None):
        context = getattr(self, "_verbose_move_context", None)
        if not self.verbose_motion or context is None:
            return
        context["diagnostics_printed"] = True
        q_seed = np.asarray(context["q_seed"], float)
        q_goal = np.asarray(context["q_goal"], float)
        predicted_tcp = self.arm.chain(q_goal)[0]
        measured = self._measured_joint_positions()
        tracking_error = measured - q_goal if measured.size == q_goal.size else np.asarray([], float)
        def format_vector(values):
            return "[" + ", ".join(f"{float(value):.6f}" for value in values) + "]"
        print(f"[verbose-motion] label: {context['label']}")
        print(f"[verbose-motion] q_seed: {format_vector(q_seed)}")
        print(f"[verbose-motion] q_goal: {format_vector(q_goal)}")
        print(f"[verbose-motion] max|q_goal - q_seed|: {float(np.max(np.abs(q_goal - q_seed))):.12g} rad")
        print(f"[verbose-motion] predicted TCP: {np.asarray(predicted_tcp, float).tolist()} m")
        print(f"[verbose-motion] requested target position: {np.asarray(expected, float).tolist()} m")
        print(f"[verbose-motion] measured joint positions: {format_vector(measured)}")
        print(
            "[verbose-motion] per-joint tracking error measured-commanded: "
            f"{format_vector(tracking_error)} rad"
        )
        passed = position_error is not None and np.isfinite(position_error) and position_error < tolerance
        print(f"[verbose-motion] final: {'PASS' if passed else 'FAIL'} "
              f"(TCP position error={position_error if position_error is not None else 'unavailable'} m, "
              f"tolerance={tolerance:.12g} m)")

    def settle(self, expected, tolerance=None, max_steps=None):
        tolerance = self.task_cfg["tcp_settle_tolerance"] if tolerance is None else tolerance
        max_steps = self.task_cfg["tcp_settle_max_steps"] if max_steps is None else max_steps
        for _ in range(max_steps):
            pose = floats(self.tcp.getPose())
            if pose.shape != (7,) or not np.isfinite(pose).all():
                raise RuntimeError("Tool-tip pose became invalid while settling at target.")
            error = np.linalg.norm(pose[:3] - expected)
            if error < tolerance:
                target_rotation = getattr(self, "tool_down", quat_to_matrix(pose[3:]))
                orientation_error = rotation_error_degrees(
                    quat_to_matrix(pose[3:]), target_rotation
                )
                result = {
                    "position_error_m": float(error),
                    "orientation_error_degrees": orientation_error,
                }
                if hasattr(self, "joints"):
                    self.q = self.measured_joint_positions()
                self._print_motion_diagnostics(expected, tolerance, float(error))
                return result
            self.step()
        self._print_motion_diagnostics(expected, tolerance, float(error))
        raise RuntimeError(f"Robot did not reach target; TCP error {error * 1000:.1f} mm")

    def solve(self, pos, seed=None, enforce_branch=False):
        return self.arm.solve(pos, self.tool_down, self.q if seed is None else seed,
                              min_z=self.table_z + self.task_cfg["minimum_table_clearance"],
                              max_branch_jump=(self.task_cfg["maximum_ik_branch_jump"]
                                               if enforce_branch else None))

    def _log_branch_jump_rejection(self, label, position, q_seed, error):
        self._runtime_log(
            f"{label} branch rejection: {type(error).__name__}: {error}"
        )
        self._runtime_log(f"{label} q_seed rad: {q_seed.tolist()}")
        try:
            q_goal = np.asarray(self.solve(position, seed=q_seed, enforce_branch=False), float)
        except Exception as diagnostic_exc:
            self._runtime_log(
                f"{label} unconstrained diagnostic IK failed: "
                f"{type(diagnostic_exc).__name__}: {diagnostic_exc}"
            )
            return
        deltas = q_goal - q_seed
        limit = float(self.task_cfg["maximum_ik_branch_jump"])
        self._runtime_log(f"{label} diagnostic q_goal rad: {q_goal.tolist()}")
        self._runtime_log(f"{label} per-joint deltas rad: {deltas.tolist()}")
        for index, delta in enumerate(deltas):
            self._runtime_log(
                f"{label} joint {index + 1} ({self.joint_paths[index]}) delta: "
                f"{float(delta):.12g} rad"
            )
        exceedances = [
            f"joint {index + 1} ({self.joint_paths[index]}): {delta:.12g} rad"
            for index, delta in enumerate(deltas) if abs(float(delta)) > limit
        ]
        self._runtime_log(
            f"{label} joints exceeding {limit:g} rad: "
            f"{exceedances if exceedances else 'none'}"
        )
        self._runtime_log(
            f"{label} predicted TCP at q_seed m: {self.arm.chain(q_seed)[0].tolist()}"
        )
        self._runtime_log(
            f"{label} predicted TCP at diagnostic q_goal m: {self.arm.chain(q_goal)[0].tolist()}"
        )
        try:
            measured_tcp = floats(self.tcp.getPose())[:3]
            self._runtime_log(f"{label} measured TCP m: {measured_tcp.tolist()}")
        except Exception as diagnostic_exc:
            self._runtime_log(
                f"{label} measured TCP unavailable: "
                f"{type(diagnostic_exc).__name__}: {diagnostic_exc}"
            )
        self._runtime_log(
            f"{label} requested target m: {np.asarray(position, float).tolist()}"
        )
        self._runtime_log(
            f"{label} branch signature: not represented by the current Arm model"
        )

    def move_to(self, label, pos):
        print(f"-> {label}")
        q_seed = np.asarray(self.q, float).copy()
        try:
            q_goal = np.asarray(self.solve(pos, seed=q_seed, enforce_branch=True), float)
        except RuntimeError as exc:
            if "IK branch jump exceeds" in str(exc):
                self._log_branch_jump_rejection(label, pos, q_seed, exc)
            raise
        max_delta = float(np.max(np.abs(q_goal - q_seed)))
        max_branch_jump = self.task_cfg["maximum_ik_branch_jump"]
        if max_delta > max_branch_jump:
            exc = RuntimeError(
                f"IK branch jump exceeds {max_branch_jump:g} rad during {label}: "
                f"{max_delta:.6g} rad"
            )
            self._log_branch_jump_rejection(label, pos, q_seed, exc)
            raise exc
        self._verbose_move_context = {"label": label, "q_seed": q_seed, "q_goal": q_goal}
        try:
            self.move_joints(q_goal)
            return self.settle(pos)
        except BaseException:
            context = getattr(self, "_verbose_move_context", None)
            if (self.verbose_motion and context is not None
                    and not context.get("diagnostics_printed", False)):
                self._print_motion_diagnostics(pos, self.task_cfg["tcp_settle_tolerance"])
            raise
        finally:
            self._verbose_move_context = None

    def move_line(self, label, start, end, spacing=None):
        solutions = self.solve_cartesian_path(
            start, end, seed=self.q, spacing=spacing, label=label
        )
        print(f"-> {label}")
        for q in solutions:
            self.follow(q)
        self.settle(end)

    def solve_cartesian_path(self, start, end, seed=None, spacing=None, label="path"):
        """Prevalidate a sampled Cartesian segment on one continuous IK branch."""
        spacing = self.task_cfg["cartesian_spacing"] if spacing is None else spacing
        start = np.asarray(start, dtype=float)
        end = np.asarray(end, dtype=float)
        if (start.shape != (3,) or end.shape != (3,)
                or not np.isfinite(start).all() or not np.isfinite(end).all()):
            raise RuntimeError(f"Cartesian {label} endpoints must be three finite coordinates")
        if not np.isfinite(spacing) or spacing <= 0:
            raise RuntimeError("Cartesian path spacing must be finite and positive")
        q = np.asarray(self.q if seed is None else seed, dtype=float).copy()
        if q.shape != (self.robot_cfg["degrees_of_freedom"],) or not np.isfinite(q).all():
            raise RuntimeError(f"Cartesian {label} seed must contain finite values for every joint")
        count = max(1, int(np.ceil(np.linalg.norm(end - start) / spacing)))
        solutions = []
        for i in range(1, count + 1):
            point = start + (end - start) * i / count
            candidate = np.asarray(self.solve(point, seed=q, enforce_branch=True), dtype=float)
            if candidate.shape != q.shape or not np.isfinite(candidate).all():
                raise RuntimeError(f"IK returned an invalid joint sample during {label}")
            max_delta = float(np.max(np.abs(candidate - q)))
            if max_delta > self.task_cfg["maximum_ik_branch_jump"]:
                raise RuntimeError(
                    f"IK branch jump during {label}: {max_delta:.6g} rad exceeds "
                    f"{self.task_cfg['maximum_ik_branch_jump']:g} rad"
                )
            q = candidate
            solutions.append(q.copy())
        return solutions

    def follow(self, q_goal, seconds=None):
        seconds = self.task_cfg["cartesian_step_time"] if seconds is None else seconds
        q_goal = np.asarray(q_goal, float)
        if q_goal.shape != self.q.shape or not np.isfinite(q_goal).all():
            raise RuntimeError("Joint path sample must contain finite values for every robot joint")
        if np.any(q_goal < self.bounds[:, 0]) or np.any(q_goal > self.bounds[:, 1]):
            raise RuntimeError("Joint path sample is outside configured joint limits")
        start = self.q.copy()
        delta = np.abs(q_goal - start)
        velocity_limits = np.asarray(self.robot_cfg["maximum_joint_velocity_rad_s"])
        acceleration_limits = np.asarray(self.robot_cfg["maximum_joint_acceleration_rad_s2"])
        duration = max(float(seconds), float(np.max(1.875 * delta / velocity_limits)),
                       float(np.max(np.sqrt(5.774 * delta / acceleration_limits))))
        steps = max(1, int(np.ceil(duration / float(self.scene.simulation.timeStep))))
        for i in range(1, steps + 1):
            s = i / steps
            self.command(start + (q_goal - start) * (10 * s**3 - 15 * s**4 + 6 * s**5))
            self.step()
        self.q = q_goal

    def set_jaw(self, target, label):
        print(f"-> {label}")
        self.jaw_target = target
        for _ in range(self.task_cfg["jaw_settle_max_steps"]):
            self.step()
            if abs(float(self.jaw.joint.position) - target) < self.task_cfg["jaw_settle_tolerance"]:
                return
        raise RuntimeError(f"Gripper did not reach {label} position")

    # ---------- task ----------
    def configured_targets(self):
        grasp = self.source + [0, 0, self.task_cfg["grasp_height"]]
        place = self.dest + [0, 0, self.task_cfg["grasp_height"]]
        up = np.array([0, 0, self.task_cfg["approach_height"]])
        home = np.asarray(self.workspace["targets"]["home"], float)
        return {
            "home": home,
            "source_approach": grasp + up,
            "source_grasp": grasp,
            "destination_approach": place + up,
            "destination_place": place,
        }

    def validate_targets(self):
        targets = self.configured_targets()
        for label, point in targets.items():
            point = np.asarray(point, dtype=float)
            if point.shape != (3,) or not np.isfinite(point).all():
                raise RuntimeError(
                    f"Configured target {label!r} must contain three finite coordinates "
                    "in the configured world frame."
                )
        failure_details = []
        home = targets["home"]
        route = (
            ("source_approach", home, "source_approach"),
            ("source_grasp", "source_approach", "source_grasp"),
            ("source_approach_retreat", "source_grasp", "source_approach"),
            ("destination_approach", "source_approach", "destination_approach"),
            ("destination_place", "destination_approach", "destination_place"),
            ("destination_retreat", "destination_place", "destination_approach"),
            ("return_home", "destination_approach", "home"),
        )
        for yaw in np.radians(self.task_cfg["candidate_tool_yaws_degrees"]):
            c, s = np.cos(yaw), np.sin(yaw)
            self.tool_down = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1]])
            seed = self.q.copy()
            stage_label = "home"
            try:
                # Reset-to-home is a bounded joint-space move. All task segments
                # after home are sampled at the runtime Cartesian spacing and must
                # stay on the same IK branch at every sample.
                seed = self.solve(home, seed, enforce_branch=False)
                target_joints = {"home": seed.copy()}
                for label, start_key, end_key in route:
                    stage_label = label
                    start = targets[start_key] if isinstance(start_key, str) else start_key
                    end = targets[end_key]
                    samples = self.solve_cartesian_path(
                        start, end, seed=seed, label=label
                    )
                    seed = samples[-1]
                    if end_key not in target_joints:
                        target_joints[end_key] = seed.copy()
                self.validated_targets = targets
                self.validated_target_joints = target_joints
                self.validated_tool_yaw_degrees = float(np.degrees(yaw))
                return target_joints
            except RuntimeError as exc:
                failure_details.append(f"yaw {np.degrees(yaw):g} deg, {stage_label}: {exc}")
        details = "; ".join(failure_details)
        raise RuntimeError(
            "Configured home/source/destination paths could not be validated for a bounded "
            f"home move and continuous sampled IK branches thereafter. Failures: {details}"
        )

    def move_to_validated_joint_target(self, label):
        """Execute a prevalidated target using bounded joint-space interpolation."""
        if label not in getattr(self, "validated_target_joints", {}):
            raise RuntimeError(f"No prevalidated joint-space solution exists for {label!r}.")
        if label not in getattr(self, "validated_targets", {}):
            raise RuntimeError(f"No prevalidated Cartesian target exists for {label!r}.")
        print(f"-> {label} (prevalidated joint-space path)")
        self.move_joints(
            self.validated_target_joints[label],
            diagnostic_label=f"{label} validated joint-space path",
        )
        return self.settle(self.validated_targets[label])

    def run(self):
        def stage(state, label, action):
            self.task_state.transition(state)
            self.current_task_stage = state.value
            print(f"[task:{state.value}] {label}")
            if self.trial_recorder is not None:
                self.trial_recorder.begin_stage(state.value)
            try:
                return action()
            finally:
                if self.trial_recorder is not None:
                    self.trial_recorder.end_stage()

        try:
            self.task_state.transition(TaskState.VALIDATING)
            if not hasattr(self, "validated_targets"):
                self.validate_targets()
            self.task_state.transition(TaskState.READY)
            self._run_stages(stage)
        except BaseException as exc:
            self.task_state.fail(exc)
            raise

    def _run_stages(self, stage):
        if not hasattr(self, "validated_targets"):
            self.validate_targets()
        targets = self.validated_targets
        home = targets["home"]
        source_approach = targets["source_approach"]
        grasp = targets["source_grasp"]
        destination_approach = targets["destination_approach"]
        place = targets["destination_place"]

        stage(TaskState.HOME, "home", lambda: self.move_to_validated_joint_target("home"))
        stage(TaskState.GRIPPER_OPEN, "open gripper",
              lambda: self.set_jaw(self.task_cfg["jaw_open_position"], "open gripper"))
        stage(TaskState.SOURCE_APPROACH, "above source",
              lambda: self.move_line("home to above source", home, source_approach))
        stage(TaskState.APPROACH, "approach",
              lambda: self.move_line("approach", source_approach, grasp))
        stage(TaskState.GRASP, "close gripper",
              self.close_until_contact)
        stage(TaskState.LIFT, "lift", lambda: self.move_line("lift", grasp, source_approach))
        stage(TaskState.DESTINATION_APPROACH, "above destination",
              lambda: self.move_line(
                  "source to above destination", source_approach, destination_approach
              ))
        stage(TaskState.LOWER, "lower", lambda: self.move_line("lower", destination_approach, place))
        stage(TaskState.RELEASE, "release",
              lambda: self.set_jaw(self.task_cfg["jaw_open_position"], "release"))
        self.verify_release()
        stage(TaskState.RETREAT, "retreat",
              lambda: self.move_line("retreat", place, destination_approach))
        stage(TaskState.RETURN_HOME, "return home",
              lambda: self.move_line("destination to home", destination_approach, home))

        expected = self.dest + [0, 0, self.tube_cfg["length"] / 2]
        error = np.linalg.norm(floats(self.tube.getPose())[:3] - expected)
        print(f"Tube placement error: {error * 1000:.1f} mm")
        tolerance = self.task_cfg["placement_check_tolerance"]
        if not strictly_under_tolerance(error, tolerance):
            raise RuntimeError(
                "Task failed: tube placement error is not under the configured tolerance "
                f"({tolerance * 1000:.1f} mm)"
            )
        print("Pick-and-place PASSED")
        self.task_state.transition(TaskState.COMPLETE)

    def run_path_check(self):
        """Exercise the configured source approach/retreat with jaw and tube stationary."""
        try:
            self.task_state.transition(TaskState.VALIDATING)
            if not hasattr(self, "validated_targets"):
                self.validate_targets()
            self.task_state.transition(TaskState.READY)
            targets = self.validated_targets
            self.task_state.transition(TaskState.PATH_CHECK)
            self.current_task_stage = TaskState.PATH_CHECK.value
            print("[task:path_check] empty tool; gripper command and tube pose held stationary")
            
            self.move_to_validated_joint_target("home")
            
            self.move_line("home to above source", targets["home"], targets["source_approach"])
            self.move_line("approach path check", targets["source_approach"],
                           targets["source_grasp"])
            self.move_line("retreat path check", targets["source_grasp"],
                           targets["source_approach"])
            self.move_line("above source to home", targets["source_approach"], targets["home"])
            self.task_state.transition(TaskState.COMPLETE)
            print("Empty-tool path check passed")
        except BaseException as exc:
            self.task_state.fail(exc)
            raise


def _read_simulator_version(sim):
    app = getattr(sim, "app", None)
    if app is None:
        raise RuntimeError("CoppeliaSim app handle is unavailable.")
    for attr in ("productVersion", "version"):
        try:
            value = getattr(app, attr)
        except AttributeError:
            continue
        text = str(value).strip()
        if text:
            return text
    raise RuntimeError(
        "CoppeliaSim app exposes neither a non-empty 'productVersion' nor 'version' property."
    )


def _trial_identity(sim, scene_path):
    code_files = list((ROOT / "src").glob("*.py"))
    code_files.extend((ROOT / "src" / "task_controller").glob("*.py"))
    config_files = list((ROOT / "config").glob("*.yaml"))
    try:
        simulator_version = _read_simulator_version(sim)
    except Exception as exc:
        raise RuntimeError(f"Could not identify the CoppeliaSim version: {exc}") from exc
    return {
        "code_id": sha256_paths(code_files, ROOT),
        "config_id": sha256_paths(config_files, ROOT),
        "scene_id": sha256_file(scene_path),
        "simulator_version": simulator_version,
    }


def _record_unexpected_collisions(cell, recorder):
    for event in getattr(cell, "collision_observations", ()):
        if event.get("collided") and not event.get("expected_contact"):
            recorder.record_collision(event)


def _trial_safety_stop_reason(cell, failure, failure_stage, outcome):
    if outcome == "aborted":
        return "operator_or_runtime_abort"
    if failure is not None and "coppeliasim stopped" in str(failure).lower():
        return "simulator_stopped_during_task"
    if getattr(cell, "collision_observations", None) and any(
        event.get("collided") and not event.get("expected_contact")
        for event in cell.collision_observations
    ):
        return "unexpected_collision"
    collision_result = getattr(cell, "_last_collision_result", {})
    collision_status = (
        collision_result.get("status") if isinstance(collision_result, dict) else None
    )
    if collision_status in {
        "collision query failed",
        "not queried; simulation state read failed",
        "not queried; CoppeliaSim reported stopped",
    }:
        return "collision_monitor_or_simulator_state_failure"
    setup_stages = {
        "scene_reset", "scene_bind", "target_validation", "task_start",
        "runtime_initialization", "cleanup",
    }
    task_stage = getattr(cell, "current_task_stage", None)
    if failure_stage in setup_stages or task_stage in {
        "scene_reset", "scene_bind", "target_validation", "task_start",
        "runtime_initialization",
    }:
        return f"trial_setup_failure:{task_stage or failure_stage}"
    if task_stage in {
        "home", "gripper_open", "source_approach", "approach", "lift",
        "destination_approach", "lower", "release", "retreat", "return_home",
    }:
        return f"motion_stage_failure:{task_stage}"
    if isinstance(failure, ContactGraspError):
        return f"contact_verification_failure:{task_stage or failure_stage}"
    return None


def execute_trial(sim, configuration, scene_path, identity, trial_number,
                  inject_failure=None, verbose_motion=False, results_directory="results",
                  *, batch_id=None, trial_index=None):
    if inject_failure not in (None, "missing-object", "unreachable-target", "timeout"):
        raise ValueError(f"Unknown offline failure injection mode: {inject_failure}")
    tube_config = configuration["tube"]["test_tube"]
    task_config = configuration["task"]["task"]
    acceptance = task_config["acceptance"]
    reference_frame = acceptance["placement_reference"]
    record = new_trial_record(
        code_id=identity["code_id"],
        config_id=identity["config_id"],
        scene_id=identity["scene_id"],
        simulator_version=identity["simulator_version"],
        translation_tolerance_m=acceptance["translation_tolerance_m"],
        orientation_tolerance_degrees=acceptance["orientation_tolerance_degrees"],
        reference_frame=reference_frame,
        reference_frame_approved=acceptance["reference_frame_approved"],
        translation_tolerance_approved=acceptance["translation_tolerance_approved"],
        orientation_scored=acceptance["orientation_scored"],
        approval_source=acceptance.get("approval_source"),
        batch_id=batch_id,
        trial_index=trial_index,
    )
    record["simulation_assumptions"] = {
        "status": "simulation assumptions; not measured physical specifications",
        "tube_length_m": tube_config["length"],
        "tube_outer_diameter_m": tube_config["outer_diameter"],
        "tube_assumed_mass_kg": tube_config["mass"],
        "grasp_contact_region": tube_config.get("grasp", {}).get(
            "contact_region", "not supplied by test configuration"
        ),
        "grasp_height_m": task_config["grasp_height"],
        "placement_translation_tolerance_m": acceptance["translation_tolerance_m"],
        "placement_reference": reference_frame,
        "held_relative_pose_translation_limit_mm": 3.0,
        "held_relative_pose_orientation_limit_degrees": GRASP_ORIENTATION_TOLERANCE_DEGREES,
    }
    recorder = TrialRecorder(record, results_directory)
    cell = None
    initial_tube_pose = None
    expected_tube_pose = None
    failure = None
    failure_stage = None
    completed = False

    try:
        print(f"[trial {trial_number}] reloading scene: {scene_path}")
        recorder.begin_stage("scene_reset")
        sim.app.loadScene(str(scene_path))
        recorder.end_stage()
        if int(sim.scene.simulation.state) != 0:
            raise RuntimeError("The reloaded scene is not in a stopped state.")

        cell = Cell(sim, configuration)
        cell.verbose_motion = verbose_motion
        cell.trial_recorder = recorder
        cell.current_task_stage = "scene_bind"
        if inject_failure == "missing-object":
            raise RuntimeError("Injected missing-object failure (offline test hook).")

        recorder.begin_stage("scene_bind")
        cell.bind()
        cell.build_arm()
        if inject_failure == "unreachable-target":
            cell.current_task_stage = "target_validation"
            raise RuntimeError("Injected unreachable-target failure (offline test hook).")
        cell.validate_targets()
        cell.report_robot_binding()
        recorder.end_stage()

        cell.current_task_stage = "task_start"
        cell.validate_startup_control_configuration()
        initial_tube_pose = floats(cell.tube.getPose()).tolist()
        source = np.asarray(configuration["workspace"]["racks"]["source"]["position"], dtype=float)
        destination_fixture = np.asarray(
            configuration["workspace"]["racks"]["destination"]["position"], dtype=float
        )
        tube_half_length = float(tube_config["length"]) / 2.0
        expected_start_pose = [
            source[0], source[1], source[2] + tube_half_length, 0.0, 0.0, 0.0, 1.0,
        ]
        expected_reset = {
            "expected_tube_pose_xyzw": expected_start_pose,
            "observed_tube_pose_xyzw": initial_tube_pose,
            "position_error_m": translation_error_m(
                expected_start_pose[:3], initial_tube_pose[:3]
            ),
            "orientation_error_degrees": orientation_error_degrees(
                expected_start_pose[3:], initial_tube_pose[3:]
            ),
            "position_tolerance_m": RESET_POSITION_TOLERANCE_M,
            "orientation_tolerance_degrees": RESET_ORIENTATION_TOLERANCE_DEGREES,
            "verified": False,
        }
        record["reset_verification"] = expected_reset
        reset_report = verify_reset_start_pose(
            initial_tube_pose,
            expected_start_pose,
            position_tolerance_m=RESET_POSITION_TOLERANCE_M,
            orientation_tolerance_degrees=RESET_ORIENTATION_TOLERANCE_DEGREES,
        )
        expected_reset.update(reset_report)
        expected_reset["verified"] = True
        destination = destination_fixture + np.array([0.0, 0.0, tube_half_length])
        expected_tube_pose = [*destination, *initial_tube_pose[3:]]
        record["measurement"]["start_tube_pose_xyzw"] = initial_tube_pose
        cell.configure_contact_geometry()
        if not _IN_STEPPING_THREAD:
            sim.self.setStepping(True)

        recorder.begin_stage("task_start")
        start_simulation(sim)
        if inject_failure == "timeout":
            cell.current_task_stage = "runtime_initialization"
            raise TimeoutError("Injected timeout failure (offline test hook).")
        cell.initialize_runtime_motion()
        recorder.end_stage()

        cell.current_task_stage = "task_run"
        cell.run()
        if cell.task_state.state is not TaskState.COMPLETE:
            raise RuntimeError(
                f"Task returned without completion (state={cell.task_state.state.value})."
            )
        completed = True
    except BaseException as exc:
        failure = exc
        if cell is not None:
            cell.task_state.fail(exc)
            failure_stage = (
                getattr(cell, "_runtime_stage", None)
                or getattr(cell, "current_task_stage", None)
                or "trial execution"
            )
        else:
            failure_stage = "scene_reset"
    finally:
        try:
            stop_if_running(sim)
        except BaseException as cleanup_exc:
            if failure is None:
                failure = cleanup_exc
                failure_stage = "cleanup"
                completed = False
            else:
                failure = RuntimeError(
                    f"{type(failure).__name__}: {failure}; simulator cleanup also failed: "
                    f"{type(cleanup_exc).__name__}: {cleanup_exc}"
                )
                failure_stage = "cleanup"

    if cell is not None:
        try:
            if initial_tube_pose is not None and expected_tube_pose is not None:
                final_tube_pose = floats(cell.tube.getPose()).tolist()
                record_tube_measurement(
                    record,
                    reference_frame=reference_frame,
                    start_pose_xyzw=initial_tube_pose,
                    expected_pose_xyzw=expected_tube_pose,
                    final_pose_xyzw=final_tube_pose,
                )
        except Exception as measurement_exc:
            record["measurement"]["capture_error"] = (
                f"{type(measurement_exc).__name__}: {measurement_exc}"
            )
        _record_unexpected_collisions(cell, recorder)

    if failure is None and completed:
        if (acceptance["reference_frame_approved"]
                and acceptance["translation_tolerance_approved"]):
            outcome = "success"
            failure_stage = None
            failure_message = None
        else:
            outcome = "unscored"
            failure_stage = "acceptance_definition"
            failure_message = (
                "Task completed, but the placement reference or translation tolerance "
                "is not approved in acceptance metadata."
            )
    else:
        outcome = "aborted" if isinstance(failure, (KeyboardInterrupt, SystemExit)) else "failed"
        failure_message = (
            f"{type(failure).__name__}: {failure}" if failure is not None
            else "Trial did not complete."
        )
    safety_stop_reason = _trial_safety_stop_reason(cell, failure, failure_stage, outcome)
    if safety_stop_reason is not None:
        record["safety_stop"] = True
        record["safety_stop_reason"] = safety_stop_reason
    recorder.finish(
        outcome,
        failure_stage=failure_stage,
        failure_message=failure_message,
    )
    print(
        f"[trial {trial_number}] record saved: {recorder.path} ({outcome}); "
        f"failure_stage={failure_stage or 'none'}; "
        f"message={failure_message or 'none'}"
    )
    return record


def _print_trial_summary(summary, records):
    print(f"Batch ID: {summary['batch_id'] or 'not supplied'}")
    print(f"Ordered batch identity: {summary['batch_ordered']}")
    print(f"Scored successes / N: {summary['successes']} / {summary['trials']}")
    errors_mm = [
        float(record["measurement"]["placement_translation_error_m"]) * 1000
        for record in records
        if record["measurement"]["placement_translation_error_m"] is not None
        and np.isfinite(record["measurement"]["placement_translation_error_m"])
    ]
    if errors_mm:
        print(
            "Placement error distribution "
            f"(captured {len(errors_mm)} trials, mm): "
            f"min={min(errors_mm):.3f}, median={float(np.median(errors_mm)):.3f}, "
            f"max={max(errors_mm):.3f}, p95={float(np.percentile(errors_mm, 95)):.3f}"
        )
    else:
        print("Placement error distribution: no captured placement measurements")
    print(f"Collision-trial count: {summary['collision_trials']}")
    print(f"Safety-stop trial count: {summary['safety_stop_trials']}")
    print(f"Failed / aborted / unscored / running: {summary['failures']} / "
          f"{summary['aborted']} / {summary['unscored']} / {summary['running']}")
    print(f"Reset verified for all records: {summary['reset_verified']}")
    failure_states = Counter(
        record["failure_stage"] or record["outcome"]
        for record in records
        if record["outcome"] != "success"
    )
    if failure_states:
        print(
            "Failure-state breakdown: "
            + ", ".join(f"{state}={count}" for state, count in sorted(failure_states.items()))
        )
    else:
        print("Failure-state breakdown: none")
    print(
        f"Gate result: {'PASS' if summary['meets_27_of_30_gate'] else 'FAIL'} "
        "(N=30, >=27 scored successes, zero collision trials, one ordered batch, "
        "consistent identifiers, verified reset, no safety stops, "
        "no aborted/unscored/running records)"
    )


def run_trial_batch(trial_count, trial_executor, inject_failure=None):
    if isinstance(trial_count, bool) or not isinstance(trial_count, int) or trial_count < 1:
        raise ValueError("trial_count must be a positive integer")
    if inject_failure not in (None, "missing-object", "unreachable-target", "timeout"):
        raise ValueError(f"Unknown offline failure injection mode: {inject_failure}")
    batch_id = uuid.uuid4().hex
    records = []
    injection_index = min(1, trial_count - 1)
    for index in range(trial_count):
        injection = inject_failure if index == injection_index else None
        print(f"[trial {index + 1}/{trial_count}] BEGIN")
        record = trial_executor(index + 1, injection, batch_id)
        if record.get("batch_id") != batch_id or record.get("trial_index") != index + 1:
            raise ValueError("trial executor returned a record with incorrect batch identity or index")
        records.append(record)
        if (
            record.get("safety_stop") is True
            or bool(record["collision_events"])
            or record["outcome"] in {"aborted", "unscored", "running"}
            or record["failure_stage"] == "cleanup"
        ):
            acceptance_stop = record["outcome"] in {"unscored", "running"}
            stop_reason = record.get("safety_stop_reason")
            if stop_reason is None:
                stop_reason = (
                    "unscored result cannot form an acceptance batch"
                    if acceptance_stop else "trial aborted or collision detected"
                )
            stop_type = "ACCEPTANCE STOP" if acceptance_stop else "SAFETY STOP"
            print(
                f"[trial {index + 1}/{trial_count}] {stop_type}: "
                f"{stop_reason}"
            )
            break
    summary = aggregate_trials(records)
    _print_trial_summary(summary, records)
    return summary, records


def main(argv: Sequence[str] | None = None, *, sim_module=None,
         remote_api_factory=None):
    import traceback
    args = parse_args(argv)
    if args.inject_failure and (
        not getattr(sim_module, "_labforge_offline_fake", False)
        or not getattr(remote_api_factory, "_labforge_offline_fake", False)
    ):
        raise RuntimeError(
            "--inject-failure is an offline test hook; only an injected fake simulator "
            "backend may use it."
        )
    configuration = load_configuration()
    load_dotenv(ROOT / ".env")
    if sim_module is None:
        import sim as sim_module
    if remote_api_factory is None:
        from sim.zmqremoteapi import ZMQRemoteAPI as remote_api_factory
    sim = sim_module

    remote_defaults = configuration["project"]["remote_api"]
    host = os.getenv("COPPELIASIM_HOST") or remote_defaults["default_host"]
    port_value = os.getenv("COPPELIASIM_PORT") or str(remote_defaults["default_port"])
    try:
        broker_port = int(port_value)
        if not 1 <= broker_port <= 65535:
            raise ValueError
    except ValueError as exc:
        raise RuntimeError(
            f"Invalid COPPELIASIM_PORT value {port_value!r}; expected a port from 1 to 65535."
        ) from exc

    client = None
    cell = None
    start_attempted = False
    configured_scene_path = Path(configuration["project"]["development"]["scene_file"])
    scene_path = args.scene_file or configured_scene_path
    if not scene_path.is_absolute():
        scene_path = ROOT / scene_path
    scene_path = scene_path.resolve()
    try:
        print(f"[remote-api] connecting to {host}:{broker_port}")
        client = remote_api_factory(host=host, broker_port=broker_port)
        sim.Object._callMethod = client.call
        print("[remote-api] connected")
        if int(sim.scene.simulation.state) != 0:
            raise RuntimeError("Stop the CoppeliaSim simulation before using LabForge.")

        if args.build_scene:
            cell = Cell(sim, configuration)
            cell.verbose_motion = args.verbose_motion
            cell.build()
            cell.bind()
            cell.build_arm()
            cell.validate_targets()
            cell.report_robot_binding()
            sim.scene.save(str(scene_path))
            print(f"Built and saved the LabForge scene to {scene_path}")
            return 0

        if not scene_path.is_file():
            raise RuntimeError(
                f"Prepared scene not found: {scene_path}. "
                "Open a new empty scene and run with --build-scene first."
            )

        if args.trials is not None:
            identity = _trial_identity(sim, scene_path)
            start_attempted = True

            def execute(number, injected_mode, batch_id):
                return execute_trial(
                    sim,
                    configuration,
                    scene_path,
                    identity,
                    number,
                    inject_failure=injected_mode,
                    verbose_motion=args.verbose_motion,
                    batch_id=batch_id,
                    trial_index=number,
                )

            summary, _records = run_in_stepping_thread(
                client,
                sim,
                lambda: run_trial_batch(
                    args.trials, execute, inject_failure=args.inject_failure
                ),
            )
            return 0 if summary["meets_27_of_30_gate"] else 1

        print(f"[scene] loadScene BEGIN: {scene_path}")
        sim.app.loadScene(str(scene_path))
        print(f"[scene] loadScene RETURN: {scene_path}")
        if int(sim.scene.simulation.state) != 0:
            raise RuntimeError("The saved LabForge scene did not load in a stopped state.")
        cell = Cell(sim, configuration)
        cell.verbose_motion = args.verbose_motion
        cell.bind()
        cell.build_arm()
        cell.validate_targets()
        cell.report_robot_binding()
        cell.validate_startup_control_configuration()
        state = int(sim.scene.simulation.state)
        scene_name = configuration["project"]["development"]["scene_name"]
        print(f"Remote API endpoint: {host}:{broker_port}")
        try:
            sim_version = _read_simulator_version(sim)
        except Exception as version_exc:
            sim_version = f"unavailable ({type(version_exc).__name__}: {version_exc})"
        print(f"Simulator version: {sim_version}")
        print(f"Simulation state raw value: {state}")
        print(f"Scene: {scene_name} ({scene_path})")
        print(
            f"Scene file size/mtime: {scene_path.stat().st_size} bytes / "
            f"{scene_path.stat().st_mtime:.3f}"
        )
        print(f"Required scene paths resolved: {len(cell.required_object_paths)}")
        print(f"Robot joints validated: {cell.robot_cfg['degrees_of_freedom']} in configured order")
        print(f"Joint types and limits match scene audit: {cell.robot_cfg['limits_source']}")
        print(
            f"Base frame position error: {cell.frame_report['base_position_error_m'] * 1000:.3f} mm"
        )
        print(
            f"Candidate frames: flange={cell.robot_cfg['flange_candidate_frame']}; "
            f"tool tip={cell.robot_cfg['tool_tip_candidate_frame']}"
        )
        print(f"Candidate tool offset from flange (m): "
              f"{np.round(cell.frame_report['tool_tip_offset_from_flange_m'], 6).tolist()}")
        print(
            f"Configured home/source/destination targets reachable at tool yaw "
            f"{cell.validated_tool_yaw_degrees:g} deg"
        )
        if args.preflight:
            return 0

        if args.home_only:
            if hasattr(cell, "configure_contact_geometry"):
                cell.configure_contact_geometry()
            start_attempted = True

            def _run_home_only():
                start_simulation(sim)
                cell.initialize_runtime_motion()
                return cell.move_to_validated_joint_target("home")

            pose_error = run_in_stepping_thread(client, sim, _run_home_only)
            print(
                f"Home TCP position error: {pose_error['position_error_m'] * 1000:.3f} mm; "
                f"orientation error: {pose_error['orientation_error_degrees']:.3f} deg"
            )
            print("Home-only check passed; task transfer was not run.")
            return 0

        if args.path_check:
            if hasattr(cell, "configure_contact_geometry"):
                cell.configure_contact_geometry()
            start_attempted = True

            def _run_path_check():
                start_simulation(sim)
                cell.initialize_runtime_motion()
                cell.run_path_check()

            run_in_stepping_thread(client, sim, _run_path_check)
            return 0

        if args.measure_startup_clearance:
            print("[clearance-diagnostic] Stage 0.3: Startup clearance measurement")
            print(f"[clearance-diagnostic] Scene: {scene_path}")
            if args.compare_scene:
                print(f"[clearance-diagnostic] Comparison mode: will measure {args.compare_scene} next")
            sim.self.setStepping(True)
            start_attempted = True
            start_simulation(sim)
            print("[clearance-diagnostic] Simulation started")
            
            # Set up collision shapes needed for measurement
            cell.setup_collision_monitoring()
            
            try:
                cell.measure_startup_clearance()
                print("[clearance-diagnostic] Measurement completed successfully")
            except Exception as exc:
                print(f"[clearance-diagnostic] Measurement FAILED: {type(exc).__name__}: {exc}")
                import traceback
                traceback.print_exc()
                if args.compare_scene:
                    print("[clearance-diagnostic] Stopping after first scene failure")
                return 1
            
            # If comparison mode, reload the second scene and measure again
            if args.compare_scene:
                print(f"[clearance-diagnostic] Loading comparison scene: {args.compare_scene}")
                stop_simulation(sim)
                compare_path = Path(args.compare_scene)
                if not compare_path.is_absolute():
                    compare_path = ROOT / compare_path
                compare_path = compare_path.resolve()
                if not compare_path.is_file():
                    print(f"[clearance-diagnostic] ERROR: Comparison scene not found: {compare_path}")
                    return 1
                
                print(f"[clearance-diagnostic] loadScene BEGIN: {compare_path}")
                sim.app.loadScene(str(compare_path))
                print(f"[clearance-diagnostic] loadScene RETURN: {compare_path}")
                
                # Rebind to the new scene
                cell2 = Cell(sim, configuration)
                cell2.verbose_motion = args.verbose_motion
                cell2.bind()
                cell2.validate_startup_control_configuration()
                sim.self.setStepping(True)
                start_simulation(sim)
                print("[clearance-diagnostic] Simulation started for comparison scene")
                
                cell2.setup_collision_monitoring()
                
                try:
                    cell2.measure_startup_clearance()
                    print("[clearance-diagnostic] Comparison measurement completed successfully")
                except Exception as exc:
                    print(f"[clearance-diagnostic] Comparison measurement FAILED: {type(exc).__name__}: {exc}")
                    import traceback
                    traceback.print_exc()
                    return 1
            
            print("[clearance-diagnostic] Stage 0.3 diagnostic complete")
            return 0

        identity = _trial_identity(sim, scene_path)
        record = run_in_stepping_thread(
            client,
            sim,
            lambda: execute_trial(
                sim,
                configuration,
                scene_path,
                identity,
                1,
                verbose_motion=args.verbose_motion,
            ),
        )
        return 0 if record["outcome"] == "success" else 1
    except BaseException as exc:
        try:
            simulation_state = int(sim.scene.simulation.state)
        except Exception:
            simulation_state = None
        stage = (
            getattr(cell, "_runtime_stage", None)
            or getattr(cell, "current_task_stage", None)
            or "scene setup"
        )
        print(
            f"[runtime-failure] stage={stage}; "
            f"category={classify_runtime_failure(exc, simulation_state)}; "
            f"simulation_state={simulation_state}; "
            f"error={type(exc).__name__}: {exc}",
            file=sys.stderr,
        )
        print("[runtime-failure] full Python traceback:", file=sys.stderr)
        traceback.print_exc(file=sys.stderr)
        raise
    finally:
        active_exception = sys.exc_info()[0] is not None
        cleanup_errors = []
        print("[cleanup] BEGIN")
        if start_attempted:
            try:
                simulation_state = int(sim.scene.simulation.state)
                print(f"[cleanup] simulation state before cleanup: {simulation_state}")
                if simulation_state == 0:
                    print("[cleanup] simulation already stopped; stopSimulation not called")
                else:
                    print("[cleanup] calling stopSimulation")
                    sim.scene.simulation.stop()
                    print("[cleanup] stopSimulation returned")
            except BaseException as cleanup_exc:
                cleanup_errors.append(cleanup_exc)
                print(
                    f"[cleanup] stopSimulation FAIL; category="
                    f"{classify_runtime_failure(cleanup_exc)}; "
                    f"error={type(cleanup_exc).__name__}: {cleanup_exc}",
                    file=sys.stderr,
                )
                traceback.print_exc(file=sys.stderr)
        else:
            print("[cleanup] simulation was not started by this run")
        if client is not None:
            try:
                print("[cleanup] calling ZMQRemoteAPI.cleanup")
                client.cleanup()
                print("[cleanup] ZMQRemoteAPI.cleanup returned")
            except BaseException as cleanup_exc:
                cleanup_errors.append(cleanup_exc)
                print(
                    f"[cleanup] ZMQRemoteAPI.cleanup FAIL; category="
                    f"{classify_runtime_failure(cleanup_exc)}; "
                    f"error={type(cleanup_exc).__name__}: {cleanup_exc}",
                    file=sys.stderr,
                )
                traceback.print_exc(file=sys.stderr)
        else:
            print("[cleanup] no ZMQ client was created")
        print("[cleanup] END")
        if cleanup_errors and not active_exception:
            raise cleanup_errors[0]


if __name__ == "__main__":
    raise SystemExit(main())
