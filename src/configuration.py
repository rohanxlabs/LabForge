"""Load and validate the prototype's YAML configuration files."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parents[1]
SIMULATION_PLACEMENT_TRANSLATION_TOLERANCE_M = 0.005


def _mapping(value: Any, label: str) -> dict:
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be a mapping")
    return value


def _number(value: Any, label: str, *, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{label} must be finite")
    if positive and result <= 0:
        raise ValueError(f"{label} must be greater than zero")
    return result


def _vector3(value: Any, label: str, *, positive: bool = False) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{label} must contain exactly three numbers")
    return [_number(part, f"{label}[{index}]", positive=positive)
            for index, part in enumerate(value)]


def load_yaml(name: str) -> dict:
    path = ROOT / "config" / name
    try:
        with path.open("r", encoding="utf-8") as handle:
            value = yaml.safe_load(handle)
    except OSError as exc:
        raise ValueError(f"Could not read configuration {path}: {exc}") from exc
    except yaml.YAMLError as exc:
        raise ValueError(f"Invalid YAML in {path}: {exc}") from exc
    return _mapping(value, f"Configuration {path}")


def load_configuration() -> dict:
    project = load_yaml("project.yaml")
    workspace = load_yaml("workspace.yaml")
    tube = load_yaml("test_tube.yaml")
    robot = load_yaml("robot_config.yaml")
    scene = load_yaml("scene_contract.yaml")
    task = load_yaml("task.yaml")
    models = load_yaml("models.yaml")

    project_values = _mapping(project.get("project"), "project")
    development = _mapping(project.get("development"), "development")
    if project_values.get("name") != "LabForge":
        raise ValueError("project.name must be LabForge")
    scene_file = development.get("scene_file")
    if not isinstance(scene_file, str) or not scene_file.strip():
        raise ValueError("development.scene_file must be a non-empty path")
    if not isinstance(development.get("scene_name"), str) or not development["scene_name"].strip():
        raise ValueError("development.scene_name must be a non-empty string")
    remote_api = _mapping(project.get("remote_api"), "remote_api")
    if not isinstance(remote_api.get("default_host"), str) or not remote_api["default_host"].strip():
        raise ValueError("remote_api.default_host must be a non-empty string")
    port = remote_api.get("default_port")
    if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
        raise ValueError("remote_api.default_port must be an integer from 1 to 65535")

    if workspace.get("units") != "metres":
        raise ValueError("workspace.units must be 'metres'")
    if tube.get("units") != "metres":
        raise ValueError("test_tube.units must be 'metres'")
    expected_task_units = {
        "length": "metres", "jaw_position": "metres", "time": "seconds",
        "joint_speed": "radians_per_second", "candidate_tool_yaws": "degrees",
    }
    if task.get("units") != expected_task_units:
        raise ValueError("task.units must explicitly define the configured length, time, speed, and angle units")
    world = _mapping(workspace.get("world"), "workspace.world")
    if world.get("up_axis") != "z":
        raise ValueError("workspace.world.up_axis must be z for the current controller")
    origin = _vector3(world.get("origin"), "workspace.world.origin")
    if origin != [0.0, 0.0, 0.0]:
        raise ValueError("workspace.world.origin must be [0, 0, 0] for the current controller")
    table = _mapping(workspace.get("table"), "workspace.table")
    _vector3(table.get("size"), "workspace.table.size", positive=True)
    _vector3(table.get("position"), "workspace.table.position")
    _vector3(_mapping(workspace.get("robot"), "workspace.robot").get("base_position"),
             "workspace.robot.base_position")
    racks = _mapping(workspace.get("racks"), "workspace.racks")
    for name in ("source", "destination"):
        _vector3(_mapping(racks.get(name), f"workspace.racks.{name}").get("position"),
                 f"workspace.racks.{name}.position")
    targets = _mapping(workspace.get("targets"), "workspace.targets")
    for name in ("home", "pick", "place"):
        _vector3(targets.get(name), f"workspace.targets.{name}")

    tube_values = _mapping(tube.get("test_tube"), "test_tube")
    for name in ("length", "outer_diameter", "mass"):
        _number(tube_values.get(name), f"test_tube.{name}", positive=True)
    if not isinstance(tube_values.get("orientation"), str):
        raise ValueError("test_tube.orientation must be a string")
    grasp_values = _mapping(tube.get("grasp"), "test_tube.grasp")
    if grasp_values.get("initial_grasp_model") != "physics_contact":
        raise ValueError("test_tube.grasp.initial_grasp_model must be 'physics_contact'")
    for name in ("contact_region", "approach_axis"):
        value = grasp_values.get(name)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"test_tube.grasp.{name} must be a non-empty string")

    robot_values = _mapping(robot.get("robot"), "robot_config.robot")
    if not isinstance(robot_values.get("model_name"), str) or not robot_values["model_name"].strip():
        raise ValueError("robot_config.robot.model_name must be a non-empty string")
    dof = robot_values.get("degrees_of_freedom")
    if isinstance(dof, bool) or not isinstance(dof, int) or dof <= 0:
        raise ValueError("robot_config.robot.degrees_of_freedom must be a positive integer")
    joint_paths = robot_values.get("joint_paths")
    if not isinstance(joint_paths, list) or len(joint_paths) != dof:
        raise ValueError("robot_config.robot.joint_paths must match degrees_of_freedom")
    if any(not isinstance(path, str) or not path.startswith("/") for path in joint_paths):
        raise ValueError("robot_config.robot.joint_paths must contain absolute paths")
    if len(set(joint_paths)) != dof:
        raise ValueError("robot_config.robot.joint_paths must not contain duplicates")
    if robot_values.get("selection_status") not in ("provisional", "approved"):
        raise ValueError("robot_config.robot.selection_status must be provisional or approved")
    joint_types = robot_values.get("joint_types")
    if not isinstance(joint_types, list) or len(joint_types) != dof or any(
        not isinstance(value, str) for value in joint_types
    ):
        raise ValueError("robot_config.robot.joint_types must contain one type per joint")
    limits = robot_values.get("joint_limits_rad")
    if not isinstance(limits, list) or len(limits) != dof:
        raise ValueError("robot_config.robot.joint_limits_rad must contain one pair per joint")
    for index, pair in enumerate(limits):
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise ValueError(f"robot_config.robot.joint_limits_rad[{index}] must be a lower/upper pair")
        lower = _number(pair[0], f"robot_config.robot.joint_limits_rad[{index}][0]")
        upper = _number(pair[1], f"robot_config.robot.joint_limits_rad[{index}][1]")
        if lower >= upper:
            raise ValueError(f"robot_config.robot.joint_limits_rad[{index}] lower bound must be below upper")
    velocity_limits = robot_values.get("maximum_joint_velocity_rad_s")
    if not isinstance(velocity_limits, list) or len(velocity_limits) != dof:
        raise ValueError("robot_config.robot.maximum_joint_velocity_rad_s must contain one value per joint")
    for index, velocity in enumerate(velocity_limits):
        _number(velocity, f"robot_config.robot.maximum_joint_velocity_rad_s[{index}]", positive=True)
    acceleration_limits = robot_values.get("maximum_joint_acceleration_rad_s2")
    if not isinstance(acceleration_limits, list) or len(acceleration_limits) != dof:
        raise ValueError(
            "robot_config.robot.maximum_joint_acceleration_rad_s2 must contain one value per joint"
        )
    for index, acceleration in enumerate(acceleration_limits):
        _number(acceleration,
                f"robot_config.robot.maximum_joint_acceleration_rad_s2[{index}]", positive=True)
    _number(robot_values.get("audit_comparison_tolerance"),
            "robot_config.robot.audit_comparison_tolerance", positive=True)
    _number(robot_values.get("base_position_tolerance_m"),
            "robot_config.robot.base_position_tolerance_m", positive=True)
    for frame_name in ("base_frame", "flange_candidate_frame", "tool_tip_candidate_frame"):
        frame = robot_values.get(frame_name)
        if not isinstance(frame, str) or not frame.startswith("/"):
            raise ValueError(f"robot_config.robot.{frame_name} must be an absolute scene path")
    scene_objects = _mapping(scene.get("objects"), "scene_contract.objects")
    if joint_paths != scene_objects.get("robot_joint_paths"):
        raise ValueError("robot_config joint order must match scene_contract.objects.robot_joint_paths")
    for frame_name, object_name in (
        ("base_frame", "robot_root"),
        ("flange_candidate_frame", "flange"),
        ("tool_tip_candidate_frame", "gripper_tcp"),
    ):
        if robot_values[frame_name] != scene_objects.get(object_name):
            raise ValueError(
                f"robot_config.robot.{frame_name} must match scene_contract.objects.{object_name}"
            )

    objects = _mapping(scene.get("objects"), "scene_contract.objects")
    required_names = (
        "robot_root", "robot_script", "robot_joint_paths", "flange",
        "gripper_root", "gripper_script", "gripper_jaw", "gripper_tcp",
        "left_finger_contact", "right_finger_contact",
        "world_anchor", "table", "source_fixture", "destination_fixture", "test_tube",
    )
    for name in required_names:
        if name not in objects:
            raise ValueError(f"scene_contract.objects.{name} is required")
    if not isinstance(objects["robot_joint_paths"], list):
        raise ValueError("scene_contract.objects.robot_joint_paths must be a list")
    paths = []
    for name in required_names:
        value = objects[name]
        values = value if name == "robot_joint_paths" else [value]
        if not values or any(not isinstance(path, str) or not path.startswith("/") for path in values):
            raise ValueError(f"scene_contract.objects.{name} must contain absolute scene paths")
        paths.extend(values)
    if len(objects["robot_joint_paths"]) != dof:
        raise ValueError("scene_contract robot joint count must match robot_config degrees_of_freedom")
    if len(set(paths)) != len(paths):
        raise ValueError("scene_contract object paths must be unique")

    task_values = _mapping(task.get("task"), "task")
    positive_task_values = (
        "approach_height", "grasp_height", "home_clearance", "joint_speed",
        "minimum_joint_move_duration", "cartesian_step_time", "cartesian_spacing",
        "maximum_ik_branch_jump",
        "minimum_table_clearance", "tcp_settle_tolerance", "jaw_settle_tolerance",
        "placement_check_tolerance",
    )
    for name in positive_task_values:
        _number(task_values.get(name), f"task.{name}", positive=True)
    for name in ("jaw_open_position", "jaw_hold_position"):
        _number(task_values.get(name), f"task.{name}")
    if not isinstance(task_values.get("jaw_open_signal"), str) or not task_values["jaw_open_signal"].strip():
        raise ValueError("task.jaw_open_signal must be a non-empty string")
    for name in ("tcp_settle_max_steps", "jaw_settle_max_steps"):
        value = task_values.get(name)
        if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
            raise ValueError(f"task.{name} must be a positive integer")
    yaws = task_values.get("candidate_tool_yaws_degrees")
    if not isinstance(yaws, list) or not yaws:
        raise ValueError("task.candidate_tool_yaws_degrees must be a non-empty list")
    for index, yaw in enumerate(yaws):
        _number(yaw, f"task.candidate_tool_yaws_degrees[{index}]")
    acceptance = _mapping(task_values.get("acceptance"), "task.acceptance")
    reference = acceptance.get("placement_reference")
    if reference != "world/generated_cylinder_geometric_center_object_origin":
        raise ValueError(
            "task.acceptance.placement_reference must identify the simulation cylinder "
            "geometric centre/object origin in world coordinates"
        )
    for name in ("reference_frame_approved", "translation_tolerance_approved",
                 "orientation_scored"):
        if not isinstance(acceptance.get(name), bool):
            raise ValueError(f"task.acceptance.{name} must be a boolean")
    tolerance = _number(
        acceptance.get("translation_tolerance_m"),
        "task.acceptance.translation_tolerance_m",
        positive=True,
    )
    if tolerance != float(task_values["placement_check_tolerance"]):
        raise ValueError(
            "task.acceptance.translation_tolerance_m must equal "
            "task.placement_check_tolerance"
        )
    if tolerance != SIMULATION_PLACEMENT_TRANSLATION_TOLERANCE_M:
        raise ValueError(
            "simulation placement translation tolerance must remain the specified 0.005 metres"
        )
    approval_source = acceptance.get("approval_source")
    if (acceptance["reference_frame_approved"] or acceptance["translation_tolerance_approved"]):
        if not isinstance(approval_source, str) or not approval_source.strip():
            raise ValueError(
                "approved placement metadata requires task.acceptance.approval_source"
            )
    orientation_tolerance = acceptance.get("orientation_tolerance_degrees")
    if acceptance["orientation_scored"]:
        _number(
            orientation_tolerance,
            "task.acceptance.orientation_tolerance_degrees",
            positive=True,
        )
    elif orientation_tolerance is not None:
        raise ValueError(
            "task.acceptance.orientation_tolerance_degrees must be null when orientation is unscored"
        )
    _number(task_values.get("home_x_offset"), "task.home_x_offset")
    geometry = _mapping(task.get("scene_geometry"), "task.scene_geometry")
    for name in ("table_radius", "table_height", "fixture_radius", "fixture_height"):
        _number(geometry.get(name), f"scene_geometry.{name}", positive=True)
    _number(geometry.get("table_z_offset_from_robot_base"),
            "scene_geometry.table_z_offset_from_robot_base")
    _number(geometry.get("fixture_z_offset"), "scene_geometry.fixture_z_offset")
    _number(geometry.get("world_anchor_size"), "scene_geometry.world_anchor_size", positive=True)

    robot_model = _mapping(models.get("robot"), "models.robot")
    for name in ("install_root_env", "default_install_root", "relative_path"):
        if not isinstance(robot_model.get(name), str) or not robot_model[name].strip():
            raise ValueError(f"models.robot.{name} must be a non-empty string")
    project_model_path = robot_model.get("project_relative_path")
    if project_model_path is not None:
        if not isinstance(project_model_path, str) or not project_model_path.strip():
            raise ValueError("models.robot.project_relative_path must be null or a non-empty relative path")
        if Path(project_model_path).is_absolute() or ".." in Path(project_model_path).parts:
            raise ValueError("models.robot.project_relative_path must stay inside the LabForge root")
    gripper_model = _mapping(models.get("gripper"), "models.gripper")
    if not isinstance(gripper_model.get("project_relative_path"), str) or not gripper_model["project_relative_path"].strip():
        raise ValueError("models.gripper.project_relative_path must be a non-empty path")
    return {
        "project": project,
        "workspace": workspace,
        "tube": tube,
        "robot": robot,
        "scene": scene,
        "task": task,
        "models": models,
    }
