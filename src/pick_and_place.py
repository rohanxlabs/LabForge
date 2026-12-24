"""UR5 + RG2 pick-and-place prototype with contact-based grasp checks.

Build from an empty scene once, then run or preflight the saved LabForge scene:

    python -m src.pick_and_place --build-scene
    python -m src.pick_and_place --preflight
    python -m src.pick_and_place
"""

from __future__ import annotations

import argparse
import os
import re
from pathlib import Path
from typing import Sequence

import numpy as np
from dotenv import load_dotenv

from .kinematics import Arm, quat_to_matrix, rotation_error_degrees
from .configuration import ROOT, load_configuration
from .robot_validation import validate_joint_snapshot
from .task_controller.state_machine import TaskState, TaskStateMachine
from .task_controller.contact_grasp import read_contact_evidence, verify_contact_grasp, verify_released
from .trial_results import (
    TrialRecorder,
    new_trial_record,
    record_tube_measurement,
    sha256_file,
    sha256_paths,
)

DEFAULT_CONFIG = load_configuration()
OBJECTS = DEFAULT_CONFIG["scene"]["objects"]
JOINT_PATHS = OBJECTS["robot_joint_paths"]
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
    parser.add_argument(
        "--scene-file",
        type=Path,
        help="override the configured scene path; relative paths are resolved from the project root",
    )
    return parser.parse_args(argv)


def stop_if_running(sim):
    """Stop the simulator whenever it is running, including partial start failures."""
    if int(sim.scene.simulation.state) != 0:
        sim.scene.simulation.stop()


class Cell:
    def __init__(self, sim, configuration=None):
        self.sim = sim
        self.scene = sim.scene
        self.configuration = configuration or DEFAULT_CONFIG
        self.workspace = self.configuration["workspace"]
        self.tube_cfg = self.configuration["tube"]["test_tube"]
        self.task_cfg = self.configuration["task"]["task"]
        self.geometry_cfg = self.configuration["task"]["scene_geometry"]
        self.objects = self.configuration["scene"]["objects"]
        self.models = self.configuration["models"]
        self.robot_cfg = self.configuration["robot"]["robot"]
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
        if mass is not None:
            shape.dynamics.mass = float(mass)
        shape.setPose([*pos, 0.0, 0.0, 0.0, 1.0])
        return shape

    def disable_script(self, path):
        holder = self.scene.getObject(path)
        self.sim.Object(holder.script.handle).setBoolProperty("enabled", False)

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
        install = Path(os.getenv(model_config["install_root_env"])
                       or model_config["default_install_root"])
        ur5_file = install / model_config["relative_path"]
        gripper_file = ROOT / self.models["gripper"]["project_relative_path"]
        for file in (ur5_file, gripper_file):
            if not file.is_file():
                raise RuntimeError(f"Model not found: {file}")

        base = self.workspace["robot"]["base_position"]
        ur5, _ = self.scene.loadModel(str(ur5_file))
        self.ur5 = ur5
        ur5.setPose([*base, *floats(ur5.getPose())[3:]])
        self.disable_script(self.objects["robot_script"])  # avoid conflicting demo control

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

        self.disc(self.object_name(self.objects["table"]), self.geometry_cfg["table_radius"],
                  self.geometry_cfg["table_height"],
                  [base[0], base[1], self.table_z + self.geometry_cfg["table_z_offset_from_robot_base"]])
        racks = self.workspace["racks"]
        self.source = np.array(racks["source"]["position"], float)
        self.dest = np.array(racks["destination"]["position"], float)
        for path, pos in ((self.objects["source_fixture"], self.source),
                          (self.objects["destination_fixture"], self.dest)):
            self.disc(self.object_name(path), self.geometry_cfg["fixture_radius"],
                      self.geometry_cfg["fixture_height"],
                      [pos[0], pos[1], pos[2] + self.geometry_cfg["fixture_z_offset"]])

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
        self.tube = objects[self.objects["test_tube"]]
        racks = self.workspace["racks"]
        self.source = np.array(racks["source"]["position"], float)
        self.dest = np.array(racks["destination"]["position"], float)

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

    def measured_joint_positions(self):
        positions = np.asarray(
            [float(joint.joint.position) for joint in self.joints], dtype=float
        )
        if positions.shape != (self.robot_cfg["degrees_of_freedom"],) or not np.isfinite(positions).all():
            raise RuntimeError("Runtime joint positions must be finite and match the configured DOF.")
        return positions

    def hold_joints_until_stable(self, stage="startup"):
        previous = self.measured_joint_positions()
        self.command(previous)
        tolerance = self.robot_cfg["audit_comparison_tolerance"]
        max_steps = self.task_cfg["tcp_settle_max_steps"]
        required_stable_steps = 3
        stable_steps = 0
        print(f"[joint-hold:{stage}] measured targets rad: {previous.tolist()}")
        for step in range(1, max_steps + 1):
            self.step()
            current = self.measured_joint_positions()
            max_change = float(np.max(np.abs(current - previous)))
            if max_change <= tolerance:
                stable_steps += 1
                if stable_steps >= required_stable_steps:
                    self.q = current.copy()
                    print(
                        f"[joint-hold:{stage}] stable after {step} steps; "
                        f"measured rad: {current.tolist()}"
                    )
                    return current
            else:
                stable_steps = 0
            previous = current
        raise RuntimeError(
            f"Robot joints did not stabilize within {max_steps} steps; "
            f"last maximum change was {max_change:.9g} rad."
        )

    def verify_kinematics_with_probe(self):
        start = self.measured_joint_positions()
        self.q = start.copy()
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
        self.move_joints(probe_goal)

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

        self.move_joints(start)
        self.hold_joints_until_stable("post-probe return")
        self.build_arm()
        self.validate_targets()

    def initialize_runtime_motion(self):
        self.hold_joints_until_stable()
        self.build_arm()
        self.validate_targets()
        self.verify_kinematics_with_probe()

    def configure_contact_geometry(self):
        """Enable configured prototype dynamics and finger contact surfaces."""
        self.tube.collidable = True
        self.tube.dynamics.dynamic = True
        self.tube.dynamics.respondable = True
        self.tube.dynamics.mass = float(self.tube_cfg["mass"])
        for finger in (self.left_finger, self.right_finger):
            finger.collidable = True
            finger.dynamics.respondable = True

    def grasp_evidence(self):
        evidence = read_contact_evidence(
            self.tube, self.gripper, self.left_finger, self.right_finger
        )
        self.grasp_observations.append({
            "step": self.step_index,
            "tube_dynamic": evidence.tube_dynamic,
            "tube_respondable": evidence.tube_respondable,
            "tube_parent_handle": evidence.tube_parent_handle,
            "left_contact": evidence.left_contact,
            "right_contact": evidence.right_contact,
        })
        return evidence

    def verify_grasp(self):
        return verify_contact_grasp(self.grasp_evidence())

    def verify_release(self):
        return verify_released(self.grasp_evidence())

    def close_until_contact(self):
        """Close through the embedded RG2 script and stop the close sequence on bilateral contact."""
        self.jaw_target = self.task_cfg["jaw_hold_position"]
        for _ in range(self.task_cfg["jaw_settle_max_steps"]):
            self.step()
            evidence = self.grasp_evidence()
            if evidence.bilateral_contact:
                verified = verify_contact_grasp(evidence)
                print("Bilateral dynamic tube contact detected; RG2 script remains sole joint writer")
                return verified
        raise RuntimeError("RG2 closed to its configured step limit without bilateral tube contact")

    # ---------- motion ----------
    def step(self):
        position = float(self.jaw.joint.position)
        # The RG2 child script is the only joint writer; this signal selects open or close.
        self.scene._call(self.scene.handle, "setIntProperty", self.task_cfg["jaw_open_signal"],
                         1 if position < self.jaw_target else 0)
        self.sim.self.step()
        self.step_index += 1
        if int(self.scene.simulation.state) == 0:
            raise RuntimeError("CoppeliaSim stopped during task execution.")
        self.check_collisions()
        if self.task_state.state in {
            TaskState.LIFT, TaskState.DESTINATION_APPROACH, TaskState.LOWER,
        }:
            self.verify_grasp()

    def check_collisions(self):
        observations = []
        try:
            moving_models = ((self.objects["robot_root"], self.ur5),
                             (self.objects["gripper_root"], self.gripper))
            for moving_path, moving_model in moving_models:
                for path, obstacle in self.collision_objects:
                    collided, handles = moving_model.checkCollision(obstacle.handle)
                    collided = bool(collided)
                    event = {"moving_model": moving_path, "obstacle": path,
                             "collided": collided,
                             "handles": ([int(getattr(handle, "handle", handle))
                                          for handle in handles] if collided else []),
                             "expected_contact": False}
                    observations.append(event)
                    self.collision_observations.append(event)
                    if collided:
                        is_expected_contact = self.is_expected_grasp_contact(
                            moving_path, path, event["handles"]
                        )
                        event["expected_contact"] = is_expected_contact
                        if is_expected_contact:
                            continue
                        raise RuntimeError(
                            f"Unexpected collision between {moving_path} and {path}: "
                            f"{event['handles']}"
                        )
        except RuntimeError:
            raise
        except Exception as exc:
            raise RuntimeError(f"Collision query failed; motion stopped: {exc}") from exc
        return observations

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

    def move_joints(self, q_goal, speed=None):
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
        for i in range(1, steps + 1):
            s = i / steps
            self.command(start + (q_goal - start) * (10 * s**3 - 15 * s**4 + 6 * s**5))
            self.step()
        self.q = np.array(q_goal, float)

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
                return {
                    "position_error_m": float(error),
                    "orientation_error_degrees": orientation_error,
                }
            self.step()
        raise RuntimeError(f"Robot did not reach target; TCP error {error * 1000:.1f} mm")

    def solve(self, pos, seed=None, enforce_branch=False):
        return self.arm.solve(pos, self.tool_down, self.q if seed is None else seed,
                              min_z=self.table_z + self.task_cfg["minimum_table_clearance"],
                              max_branch_jump=(self.task_cfg["maximum_ik_branch_jump"]
                                               if enforce_branch else None))

    def move_to(self, label, pos):
        print(f"-> {label}")
        self.move_joints(self.solve(pos, enforce_branch=False))
        return self.settle(pos)

    def move_line(self, label, start, end, spacing=None):
        spacing = self.task_cfg["cartesian_spacing"] if spacing is None else spacing
        print(f"-> {label}")
        count = max(1, int(np.ceil(np.linalg.norm(end - start) / spacing)))
        for i in range(1, count + 1):
            q = self.solve(start + (end - start) * i / count, enforce_branch=True)
            if np.abs(q - self.q).max() > self.task_cfg["maximum_ik_branch_jump"]:
                raise RuntimeError(f"IK branch jump during {label}")
            self.follow(q)
        self.settle(end)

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
        home = np.array([self.task_cfg["home_x_offset"], self.source[1],
                         grasp[2] + self.task_cfg["home_clearance"]])
        return {
            "home": home,
            "source_approach": grasp + up,
            "source_grasp": grasp,
            "destination_approach": place + up,
            "destination_place": place,
        }

    def validate_targets(self):
        targets = self.configured_targets()
        failure_details = []
        for yaw in np.radians(self.task_cfg["candidate_tool_yaws_degrees"]):
            c, s = np.cos(yaw), np.sin(yaw)
            self.tool_down = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1]])
            seed = self.q.copy()
            target_joints = {}
            for label, point in targets.items():
                try:
                    # Fixed-pose moves use bounded joint-space interpolation; branch
                    # continuity is enforced on the sampled Cartesian segments.
                    seed = self.solve(point, seed)
                    target_joints[label] = seed
                except RuntimeError as exc:
                    failure_details.append(f"yaw {np.degrees(yaw):g} deg, {label}: {exc}")
                    break
            else:
                self.validated_targets = targets
                self.validated_target_joints = target_joints
                self.validated_tool_yaw_degrees = float(np.degrees(yaw))
                return target_joints
        details = "; ".join(failure_details)
        raise RuntimeError(
            "Configured home/source/destination targets are unreachable for all candidate tool "
            f"orientations. Failures: {details}"
        )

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

        stage(TaskState.HOME, "home", lambda: self.move_to("home", home))
        stage(TaskState.GRIPPER_OPEN, "open gripper",
              lambda: self.set_jaw(self.task_cfg["jaw_open_position"], "open gripper"))
        stage(TaskState.SOURCE_APPROACH, "above source",
              lambda: self.move_to("above source", source_approach))
        stage(TaskState.APPROACH, "approach",
              lambda: self.move_line("approach", source_approach, grasp))
        stage(TaskState.GRASP, "close gripper",
              self.close_until_contact)
        stage(TaskState.LIFT, "lift", lambda: self.move_line("lift", grasp, source_approach))
        stage(TaskState.DESTINATION_APPROACH, "above destination",
              lambda: self.move_to("above destination", destination_approach))
        stage(TaskState.LOWER, "lower", lambda: self.move_line("lower", destination_approach, place))
        stage(TaskState.RELEASE, "release",
              lambda: self.set_jaw(self.task_cfg["jaw_open_position"], "release"))
        self.verify_release()
        stage(TaskState.RETREAT, "retreat",
              lambda: self.move_line("retreat", place, destination_approach))
        stage(TaskState.RETURN_HOME, "return home", lambda: self.move_to("home", home))

        expected = self.dest + [0, 0, self.tube_cfg["length"] / 2]
        error = np.linalg.norm(floats(self.tube.getPose())[:3] - expected)
        print(f"Tube placement error: {error * 1000:.1f} mm")
        tolerance = self.task_cfg["placement_check_tolerance"]
        if error > tolerance:
            raise RuntimeError(
                "Task failed: tube is outside the configured prototype tolerance "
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
            self.move_to("home", targets["home"])
            self.move_to("above source", targets["source_approach"])
            self.move_line("approach path check", targets["source_approach"],
                           targets["source_grasp"])
            self.move_line("retreat path check", targets["source_grasp"],
                           targets["source_approach"])
            self.move_to("home", targets["home"])
            self.task_state.transition(TaskState.COMPLETE)
            print("Empty-tool path check passed")
        except BaseException as exc:
            self.task_state.fail(exc)
            raise


def main(argv: Sequence[str] | None = None):
    args = parse_args(argv)
    configuration = load_configuration()
    load_dotenv(ROOT / ".env")
    import sim
    from sim.zmqremoteapi import ZMQRemoteAPI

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

    client = ZMQRemoteAPI(host=host, broker_port=broker_port)
    sim.Object._callMethod = client.call
    start_attempted = False
    configured_scene_path = Path(configuration["project"]["development"]["scene_file"])
    scene_path = args.scene_file or configured_scene_path
    if not scene_path.is_absolute():
        scene_path = ROOT / scene_path
    scene_path = scene_path.resolve()
    try:
        if int(sim.scene.simulation.state) != 0:
            raise RuntimeError("Stop the CoppeliaSim simulation before using LabForge.")

        if args.build_scene:
            cell = Cell(sim, configuration)
            cell.build()
            cell.bind()
            cell.build_arm()
            cell.validate_targets()
            sim.scene.save(str(scene_path))
            print(f"Built and saved the LabForge scene to {scene_path}")
            return 0

        if not scene_path.is_file():
            raise RuntimeError(
                f"Prepared scene not found: {scene_path}. "
                "Open a new empty scene and run with --build-scene first."
            )

        sim.app.loadScene(str(scene_path))
        if int(sim.scene.simulation.state) != 0:
            raise RuntimeError("The saved LabForge scene did not load in a stopped state.")
        cell = Cell(sim, configuration)
        cell.bind()
        cell.build_arm()
        cell.validate_targets()
        state = int(sim.scene.simulation.state)
        scene_name = configuration["project"]["development"]["scene_name"]
        print(f"Remote API endpoint: {host}:{broker_port}")
        print(f"Simulation state: stopped ({state})")
        print(f"Scene: {scene_name} ({scene_path})")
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
            cell.disable_script(configuration["scene"]["objects"]["robot_script"])
            sim.self.setStepping(True)
            start_attempted = True
            sim.scene.simulation.start()
            cell.initialize_runtime_motion()
            pose_error = cell.move_to("guarded home-only check", cell.validated_targets["home"])
            print(
                f"Home TCP position error: {pose_error['position_error_m'] * 1000:.3f} mm; "
                f"orientation error: {pose_error['orientation_error_degrees']:.3f} deg"
            )
            print("Home-only check passed; task transfer was not run.")
            return 0

        if args.path_check:
            cell.disable_script(configuration["scene"]["objects"]["robot_script"])
            sim.self.setStepping(True)
            start_attempted = True
            sim.scene.simulation.start()
            cell.initialize_runtime_motion()
            cell.run_path_check()
            return 0

        cell.disable_script(configuration["scene"]["objects"]["robot_script"])
        code_files = list((ROOT / "src").glob("*.py"))
        code_files.extend((ROOT / "src" / "task_controller").glob("*.py"))
        config_files = list((ROOT / "config").glob("*.yaml"))
        try:
            simulator_version = str(sim.app.version)
        except Exception:
            simulator_version = None
        initial_tube_pose = floats(cell.tube.getPose()).tolist()
        destination = cell.dest + [0, 0, cell.tube_cfg["length"] / 2]
        expected_tube_pose = [*destination, *initial_tube_pose[3:]]
        record = new_trial_record(
            code_id=sha256_paths(code_files, ROOT),
            config_id=sha256_paths(config_files, ROOT),
            scene_id=sha256_file(scene_path),
            simulator_version=simulator_version,
            reference_frame="world (provisional tube shape origin)",
            reference_frame_approved=False,
        )
        record["measurement"]["start_tube_pose_xyzw"] = initial_tube_pose
        cell.trial_recorder = TrialRecorder(record)
        try:
            cell.current_task_stage = "task_start"
            cell.trial_recorder.begin_stage("task_start")
            cell.configure_contact_geometry()
            sim.self.setStepping(True)
            start_attempted = True
            sim.scene.simulation.start()
            sim.self.step()
            cell.build_arm()
            cell.command(cell.q)
            cell.trial_recorder.end_stage()
            cell.current_task_stage = "task_start"
            cell.run()
            final_tube_pose = floats(cell.tube.getPose()).tolist()
            record_tube_measurement(
                record,
                reference_frame="world (provisional tube shape origin)",
                start_pose_xyzw=initial_tube_pose,
                expected_pose_xyzw=expected_tube_pose,
                final_pose_xyzw=final_tube_pose,
            )
            for event in cell.collision_observations:
                if event.get("collided"):
                    cell.trial_recorder.record_collision(event)
            cell.trial_recorder.finish(
                "unscored",
                failure_stage="acceptance_definition",
                failure_message=(
                    "Task completed, but owner-approved placement reference frame and tolerance "
                    "are not configured; this run cannot count as an acceptance success."
                ),
            )
            print(f"Trial record saved: {cell.trial_recorder.path}")
        except BaseException as exc:
            try:
                final_tube_pose = floats(cell.tube.getPose()).tolist()
                record_tube_measurement(
                    record,
                    reference_frame="world (provisional tube shape origin)",
                    start_pose_xyzw=initial_tube_pose,
                    expected_pose_xyzw=expected_tube_pose,
                    final_pose_xyzw=final_tube_pose,
                )
            except Exception as measurement_exc:
                record["measurement"]["capture_error"] = (
                    f"{type(measurement_exc).__name__}: {measurement_exc}"
                )
            for event in cell.collision_observations:
                if event.get("collided"):
                    cell.trial_recorder.record_collision(event)
            outcome = "aborted" if isinstance(exc, (KeyboardInterrupt, SystemExit)) else "failed"
            cell.trial_recorder.finish(
                outcome,
                failure_stage=cell.current_task_stage,
                failure_message=f"{type(exc).__name__}: {exc}",
            )
            print(f"Trial record saved: {cell.trial_recorder.path}")
            raise
        return 0
    finally:
        try:
            if start_attempted:
                stop_if_running(sim)
        finally:
            client.cleanup()


if __name__ == "__main__":
    raise SystemExit(main())
