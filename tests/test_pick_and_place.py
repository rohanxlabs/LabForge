"""Offline test: runs the whole task against a fake simulator (no physics)."""

from contextlib import redirect_stderr
from contextlib import redirect_stdout
from copy import deepcopy
import json
from io import StringIO
from pathlib import Path
import sys
import tempfile
import types
from unittest.mock import patch

import numpy as np

from src.kinematics import Arm, rotation_error_degrees
import src.configuration as configuration_module
import src.pick_and_place as pick_and_place
from src.robot_validation import validate_joint_snapshot
from src.robot_control import (
    collect_joint_control_diagnostics,
    require_model_file,
    resolve_robot_model_path,
    validate_joint_control_diagnostics,
    validate_robot_script_quiescent,
)
from src.pick_and_place import (
    BUILD_OBJECT_PATHS,
    REQUIRED_OBJECT_PATHS,
    Cell,
    parse_args,
    resolve_required_objects,
    stop_if_running,
)
from src.task_controller.state_machine import TaskState, TaskStateMachine
from src.task_controller.contact_grasp import (
    ContactEvidence,
    ContactGraspError,
    GRASP_ORIENTATION_TOLERANCE_DEGREES,
    read_contact_evidence,
    verify_contact_grasp,
    verify_grasp_pose,
    verify_released,
)
from src.trial_results import (
    RESET_ORIENTATION_TOLERANCE_DEGREES,
    RESET_POSITION_TOLERANCE_M,
    TrialRecorder,
    aggregate_trials,
    finalize_trial,
    load_trial_batch,
    load_trial_records,
    new_trial_record,
    orientation_error_degrees,
    record_collision_event,
    record_stage_duration,
    record_tube_measurement,
    save_trial_record,
    sha256_file,
    sha256_paths,
    translation_error_m,
    validate_trial_record,
    validate_trial_batch,
    verify_reset_start_pose,
)


def make_arm():
    # Approximate UR5 joint layout, upright at zero, base on the table
    base = np.array([0.0, -0.15, 0.775])
    points = base + np.array([[0, 0, .089], [0, 0, .089], [0, 0, .514],
                              [0, 0, .906], [0, .109, .906], [0, .109, 1.001]])
    axes = [[0, 0, 1], [0, 1, 0], [0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 1, 0]]
    tcp = base + [0, .336, 1.001]
    tool = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])  # tool z along world +y
    return Arm(points, axes, tcp, tool, np.zeros(6), [-6.28] * 6, [6.28] * 6)


class Fake:
    def __init__(self, pose):
        self.pose = list(pose)

    def getPose(self):
        return list(self.pose)


class FakeScene:
    def __init__(self, paths=REQUIRED_OBJECT_PATHS):
        self.objects = {path: object() for path in paths}

    def getObject(self, path):
        if path not in self.objects:
            raise Exception(
                f"object was not found, or name/path ('{path}') is ill formatted"
            )
        return self.objects[path]


class FakeCell(Cell):
    def __init__(self):
        super().__init__(sim=type("S", (), {"scene": type("Sc", (), {})()})())
        self.scene.simulation = type("T", (), {"timeStep": 0.05})()
        self.arm, self.q = make_arm(), np.zeros(6)
        self.bounds = np.column_stack(([-6.283185482] * 6, [6.283185482] * 6))
        self.source = np.array(self.workspace["racks"]["source"]["position"], float)
        self.dest = np.array(self.workspace["racks"]["destination"]["position"], float)
        half = self.tube_cfg["length"] / 2
        self.tube = Fake([*(self.source + [0, 0, half]), 0, 0, 0, 1])
        self.tcp = self
        self.gripper = "gripper"
        self.events = []

    def getPose(self):
        return [*self.arm.chain(self.q_now)[0], 0, 0, 0, 1]

    q_now = np.zeros(6)

    def command(self, q):
        self.q_now = np.array(q)

    def step(self):
        pass

    def check_collisions(self):
        return []

    def set_jaw(self, target, label):
        self.events.append(("jaw", label))

    def move_to(self, label, position):
        self.events.append(("move", label))

    def move_line(self, label, start, end):
        self.events.append(("line", label))

    def verify_grasp(self):
        self.events.append(("verify", "grasp"))
        raise ContactGraspError("Bilateral finger contact is missing: left, right")

    def close_until_contact(self):
        self.events.append(("close", "until contact"))
        return self.verify_grasp()

    def verify_release(self):
        self.events.append(("verify", "release"))


def test_task_stops_when_bilateral_contact_is_missing():
    cell = FakeCell()
    cell.validated_targets = cell.configured_targets()
    cell.validated_target_joints = {"home": np.zeros(6)}
    cell.move_joints = lambda *_args, **_kwargs: None
    cell.settle = lambda _position: {"position_error_m": 0.0}
    cell.tool_down = np.eye(3)
    try:
        cell.run()
    except ContactGraspError as exc:
        assert "Bilateral finger contact is missing" in str(exc)
    else:
        raise AssertionError("task proceeded without bilateral physical contact")
    assert ("verify", "grasp") in cell.events
    assert not any(event == ("line", "lift") for event in cell.events)
    assert TaskState.LIFT not in cell.task_state.history
    assert cell.task_state.state is TaskState.FAILED


def test_task_code_has_no_parenting_or_tube_pose_shortcut():
    import inspect

    source = inspect.getsource(Cell)
    assert "reparent(" not in source
    assert "self.tube.setPose(" not in source
    assert "self.tube.parent =" not in source


def test_contact_grasp_requires_dynamic_respondable_bilateral_evidence():
    valid = ContactEvidence(True, True, None, 99, True, True, True)
    assert verify_contact_grasp(valid) is valid
    for evidence, expected in (
        (ContactEvidence(False, True, None, 99, True, True, True), "not dynamically"),
        (ContactEvidence(True, False, None, 99, True, True, True), "not respondable"),
        (ContactEvidence(True, True, None, 99, True, False, True), "right"),
        (ContactEvidence(True, True, 99, 99, True, True, True), "has a parent"),
        (ContactEvidence(True, True, 123, 99, True, True, True), "has a parent"),
        (ContactEvidence(True, True, None, 99, True, True, False), "collidable and respondable"),
    ):
        try:
            verify_contact_grasp(evidence)
        except ContactGraspError as exc:
            assert expected in str(exc)
        else:
            raise AssertionError(f"invalid grasp evidence was accepted: {evidence}")


def test_contact_evidence_uses_dynamic_tube_pairs_for_bilateral_finger_contact():
    class TubeDynamics:
        dynamic = True
        respondable = True

        def __init__(self):
            self.queries = 0

        def getContacts(self):
            self.queries += 1
            return [[11, 100], [100, 12]], [], [], []

    dynamics = TubeDynamics()
    tube = type(
        "Tube",
        (),
        {"handle": 100, "parent": None, "dynamics": dynamics},
    )()
    gripper = type("Gripper", (), {"handle": 50})()
    finger_dynamics = type("Dynamics", (), {"respondable": True})()
    left_finger = type(
        "Finger", (), {"handle": 11, "collidable": True, "dynamics": finger_dynamics}
    )()
    right_finger = type(
        "Finger", (), {"handle": 12, "collidable": True, "dynamics": finger_dynamics}
    )()

    evidence = read_contact_evidence(tube, gripper, left_finger, right_finger)

    assert evidence.bilateral_contact
    assert evidence.tube_dynamic and evidence.tube_respondable
    assert evidence.finger_surfaces_ready
    assert dynamics.queries == 1

    right_finger.collidable = False
    evidence = read_contact_evidence(tube, gripper, left_finger, right_finger)
    assert not evidence.finger_surfaces_ready
    with np.testing.assert_raises_regex(
        ContactGraspError, "collidable and respondable"
    ):
        verify_contact_grasp(evidence)


def _relative_pose_verification_cell(current_pose):
    class Tube:
        def getPose(self, options):
            assert options == {"relativeToObject": 99}
            return current_pose

    cell = Cell.__new__(Cell)
    cell.task_state = TaskStateMachine()
    for state in (
        TaskState.VALIDATING, TaskState.READY, TaskState.HOME,
        TaskState.GRIPPER_OPEN, TaskState.SOURCE_APPROACH, TaskState.APPROACH,
        TaskState.GRASP, TaskState.LIFT,
    ):
        cell.task_state.transition(state)
    cell.grasp_reference_relative_pose = [0, 0, 0, 0, 0, 0, 1]
    cell.tube = Tube()
    cell.tcp = type("TCP", (), {"handle": 99})()
    cell.grasp_observations = [{}]
    cell.grasp_evidence = lambda: ContactEvidence(True, True, None, 50, True, True, True)
    return cell


def test_grasp_verification_rejects_sliding_tube_with_contacts_present():
    cell = _relative_pose_verification_cell([0.005, 0, 0, 0, 0, 0, 1])

    try:
        cell.verify_grasp()
    except ContactGraspError as exc:
        assert "translation drift 5.000 mm exceeds 3.000 mm" in str(exc)
        observation = cell.grasp_observations[-1]
        assert observation["tube_pose_tcp_xyzw"] == [0.005, 0, 0, 0, 0, 0, 1]
        assert observation["verification_error"] == str(exc)
    else:
        raise AssertionError("sliding tube passed grasp verification despite bilateral contact")


def test_grasp_verification_accepts_stable_pose_with_one_mm_drift():
    cell = _relative_pose_verification_cell([0.001, 0, 0, 0, 0, 0, 1])

    evidence = cell.verify_grasp()

    assert evidence.bilateral_contact
    assert np.isclose(cell.grasp_observations[-1]["translation_drift_mm"], 1.0)
    assert np.isclose(cell.grasp_observations[-1]["rotation_drift_degrees"], 0.0)


def test_grasp_pose_rotation_limit_is_five_degrees():
    rotation = np.radians(GRASP_ORIENTATION_TOLERANCE_DEGREES + 1)
    current_pose = [0, 0, 0, 0, 0, np.sin(rotation / 2), np.cos(rotation / 2)]

    try:
        verify_grasp_pose([0, 0, 0, 0, 0, 0, 1], current_pose)
    except ContactGraspError as exc:
        assert "rotation drift 6.000 degrees exceeds 5.000 degrees" in str(exc)
    else:
        raise AssertionError("grasp rotation drift exceeded the documented limit")


def test_gripper_closure_stops_at_contact_and_fails_at_step_limit():
    class ClosingCell(Cell):
        def __init__(self, evidence):
            self.task_cfg = {"jaw_hold_position": -0.03, "jaw_settle_max_steps": 3}
            self.evidence = iter(evidence)
            self.steps = 0
            self.task_state = TaskStateMachine()
            for state in (
                TaskState.VALIDATING, TaskState.READY, TaskState.HOME,
                TaskState.GRIPPER_OPEN, TaskState.SOURCE_APPROACH,
                TaskState.APPROACH, TaskState.GRASP,
            ):
                self.task_state.transition(state)
            self.grasp_reference_relative_pose = None
            self.grasp_observations = []
            self.tube = type(
                "Tube", (), {"getPose": lambda _, options: [0, 0, 0, 0, 0, 0, 1]}
            )()
            self.tcp = type("TCP", (), {"handle": 99})()

        def step(self):
            self.steps += 1

        def grasp_evidence(self):
            evidence = next(self.evidence)
            self.grasp_observations.append({"step": self.steps})
            return evidence

    no_contact = ContactEvidence(True, True, None, 99, False, False, True)
    contact = ContactEvidence(True, True, None, 99, True, True, True)
    cell = ClosingCell([no_contact, contact])
    assert cell.close_until_contact() is contact
    assert cell.steps == 2
    assert cell.jaw_target == -0.03
    assert np.array_equal(
        cell.grasp_reference_relative_pose, [0, 0, 0, 0, 0, 0, 1]
    )

    cell = ClosingCell([no_contact] * 3)
    try:
        cell.close_until_contact()
    except RuntimeError as exc:
        assert "without bilateral tube contact" in str(exc)
    else:
        raise AssertionError("gripper closure continued beyond its configured step limit")
    assert cell.steps == 3


def test_rg2_signal_mapping_keeps_embedded_script_as_joint_writer():
    calls = []
    simulation = type("Simulation", (), {"state": 17})()

    class Scene:
        handle = 1

        def _call(self, *args):
            calls.append(args)

    class Stepping:
        def step(self):
            pass

    cell = Cell.__new__(Cell)
    cell.scene = Scene()
    cell.scene.simulation = simulation
    cell.sim = type("Sim", (), {"self": Stepping()})()
    cell.jaw = type("Jaw", (), {"joint": type("Joint", (), {"position": -0.02})()})()
    cell.jaw_target = 0.0
    cell.task_cfg = {
        "jaw_open_signal": "signal.RG2_open",
        "jaw_open_position": 0.0,
        "jaw_hold_position": -0.031,
    }
    cell.task_state = TaskStateMachine()
    cell.step_index = 0
    cell.collision_observations = []
    cell.check_collisions = lambda: []

    output = StringIO()
    with redirect_stdout(output):
        cell.step()
        cell.jaw.joint.position = 0.0
        cell.jaw_target = -0.031
        cell.step()

    assert calls[-2] == (1, "setIntProperty", "signal.RG2_open", 1)
    assert calls[-1] == (1, "setIntProperty", "signal.RG2_open", 0)
    assert cell.step_index == 2
    assert "[rg2-signal] name=signal.RG2_open value=1 action=open" in output.getvalue()
    assert "[rg2-signal] name=signal.RG2_open value=0 action=close" in output.getvalue()


def test_release_requires_contacts_to_end_without_parenting():
    released = ContactEvidence(True, True, None, 99, False, False, True)
    assert verify_released(released) is released
    for evidence in (
        ContactEvidence(True, True, None, 99, True, False, True),
        ContactEvidence(True, True, 99, 99, False, False, True),
        ContactEvidence(True, True, 123, 99, False, False, True),
        ContactEvidence(False, True, None, 99, False, False, True),
    ):
        with np.testing.assert_raises(ContactGraspError):
            verify_released(evidence)


def _release_verification_cell(poses, contacts=None, max_steps=6):
    task_config = configuration_module.load_configuration()["task"]["task"]
    cell = Cell.__new__(Cell)
    cell.task_cfg = {
        "tcp_settle_max_steps": max_steps,
        "placement_check_tolerance": task_config["placement_check_tolerance"],
    }
    cell.tube_cfg = {"length": 0.1}
    cell.dest = np.array([0.2, 0.15, 0.775])
    cell.task_state = TaskStateMachine()
    for state in (
        TaskState.VALIDATING, TaskState.READY, TaskState.HOME,
        TaskState.GRIPPER_OPEN, TaskState.SOURCE_APPROACH, TaskState.APPROACH,
        TaskState.GRASP, TaskState.LIFT, TaskState.DESTINATION_APPROACH,
        TaskState.LOWER, TaskState.RELEASE,
    ):
        cell.task_state.transition(state)
    cell.grasp_observations = []
    pose_iter = iter(poses)
    contact_iter = iter(
        contacts or [ContactEvidence(True, True, None, 99, False, False, True)] * len(poses)
    )
    cell.step_index = 0
    steps = []

    def step():
        steps.append("step")
        cell.step_index += 1

    def grasp_evidence():
        pose = list(next(pose_iter))
        cell.grasp_observations.append({
            "step": cell.step_index,
            "task_state": cell.task_state.state.value,
            "tube_dynamic": True,
            "tube_respondable": True,
            "tube_parent_handle": None,
            "left_contact": False,
            "right_contact": False,
            "tube_pose_world_xyzw": pose,
        })
        return next(contact_iter)

    cell.step = step
    cell.grasp_evidence = grasp_evidence
    return cell, steps


def test_release_requires_contact_loss_and_three_stable_destination_samples():
    destination_pose = [0.2, 0.15, 0.825, 0, 0, 0, 1]
    cell, steps = _release_verification_cell([destination_pose] * 3)

    evidence = Cell.verify_release(cell)

    assert not evidence.left_contact and not evidence.right_contact
    assert len(steps) == 2
    assert cell.grasp_observations[-1]["release_stable_samples"] == 3
    assert np.isclose(cell.grasp_observations[-1]["destination_position_error_m"], 0.0)


def test_release_requires_strictly_under_the_configured_translation_tolerance():
    boundary_pose = [0.205, 0.15, 0.825, 0, 0, 0, 1]
    cell, _steps = _release_verification_cell([boundary_pose] * 3, max_steps=3)
    with np.testing.assert_raises_regex(ContactGraspError, "configured tolerance"):
        Cell.verify_release(cell)

    within_pose = [0.204999, 0.15, 0.825, 0, 0, 0, 1]
    cell, _steps = _release_verification_cell([within_pose] * 3, max_steps=3)
    assert Cell.verify_release(cell)


def test_release_fails_when_tube_drifts_while_settling_on_destination():
    destination_pose = [0.2, 0.15, 0.825, 0, 0, 0, 1]
    drifted_pose = [0.204, 0.15, 0.825, 0, 0, 0, 1]
    cell, _steps = _release_verification_cell([destination_pose, drifted_pose])

    try:
        Cell.verify_release(cell)
    except ContactGraspError as exc:
        assert "translation drift 4.000 mm exceeds 3.000 mm" in str(exc)
    else:
        raise AssertionError("moving released tube passed the destination stability gate")


def test_release_fails_closed_if_finger_contact_remains():
    destination_pose = [0.2, 0.15, 0.825, 0, 0, 0, 1]
    cell, steps = _release_verification_cell(
        [destination_pose],
        contacts=[ContactEvidence(True, True, None, 99, True, False, True)],
    )

    with np.testing.assert_raises_regex(ContactGraspError, "Finger contact remains"):
        Cell.verify_release(cell)
    assert not steps


def test_trial_record_retains_contact_observations():
    record = new_trial_record()
    observation = {
        "task_state": "grasp",
        "left_contact": True,
        "right_contact": True,
        "tube_pose_world_xyzw": [0, 0, 0, 0, 0, 0, 1],
    }
    with tempfile.TemporaryDirectory() as directory:
        recorder = TrialRecorder(record, directory)
        recorder.record_contact_observation(observation)
        recorder.finish("failed", failure_stage="grasp", failure_message="test failure")
        stored = json.loads(Path(recorder.path).read_text(encoding="utf-8"))

    assert stored["contact_observations"] == [observation]


def test_contact_reader_uses_dynamics_pairs_and_fails_closed():
    class Shape:
        collidable = True
        dynamics = type("Dynamics", (), {"respondable": True})()

        def __init__(self, handle):
            self.handle = handle

    class Tube:
        handle = 100
        parent = None

        class Dynamics:
            dynamic = True
            respondable = True

            def getContacts(self):
                return ([[100, 31], [32, 100]], np.zeros((3, 1)),
                        np.zeros((3, 1)), np.zeros((3, 1)))

        dynamics = Dynamics()

    class Gripper:
        handle = 99

    evidence = read_contact_evidence(
        Tube(), Gripper(), Shape(31), Shape(32)
    )
    assert evidence.bilateral_contact

    class BrokenTube(Tube):
        class Dynamics(Tube.Dynamics):
            def getContacts(self):
                raise OSError("query failed")

        dynamics = Dynamics()

    with np.testing.assert_raises_regex(ContactGraspError, "contact query failed"):
        read_contact_evidence(BrokenTube(), Gripper(), Shape(31), Shape(32))


def test_contact_geometry_configuration_enables_dynamic_contact_surfaces():
    class Dynamics:
        dynamic = False
        respondable = False
        mass = 1.0

    tube = type("Tube", (), {"collidable": False, "dynamics": Dynamics()})()
    left = type("Finger", (), {"collidable": False, "dynamics": Dynamics()})()
    right = type("Finger", (), {"collidable": False, "dynamics": Dynamics()})()
    cell = Cell.__new__(Cell)
    cell.tube = tube
    cell.left_finger = left
    cell.right_finger = right
    cell.tube_cfg = {"mass": 0.010}

    cell.configure_contact_geometry()

    assert tube.dynamics.dynamic and tube.dynamics.respondable
    assert tube.collidable
    assert np.isclose(tube.dynamics.mass, 0.010)
    assert left.collidable and right.collidable
    assert left.dynamics.respondable and right.dynamics.respondable


def _verified_reset_verification():
    return {
        "expected_tube_pose_xyzw": [0, 0, 0, 0, 0, 0, 1],
        "observed_tube_pose_xyzw": [0, 0, 0, 0, 0, 0, 1],
        "position_error_m": 0.0,
        "orientation_error_degrees": 0.0,
        "position_tolerance_m": RESET_POSITION_TOLERANCE_M,
        "orientation_tolerance_degrees": RESET_ORIENTATION_TOLERANCE_DEGREES,
        "verified": True,
    }


def _successful_trial(*, final_position=(0.001, 0.0, 0.0), translation_limit=0.005,
                      orientation_limit=None, batch_id=None, trial_index=None):
    record = new_trial_record(
        code_id="code-sha256:test", config_id="config-sha256:test",
        scene_id="scene-sha256:test", simulator_version="CoppeliaSim test",
        translation_tolerance_m=translation_limit,
        orientation_tolerance_degrees=orientation_limit,
        reference_frame="world/tube-centre",
        reference_frame_approved=True,
        translation_tolerance_approved=True,
        approval_source="offline test",
        orientation_scored=False,
        batch_id=batch_id,
        trial_index=trial_index,
    )
    record["reset_verification"] = _verified_reset_verification()
    record_stage_duration(record, "approach", 1.25)
    record_tube_measurement(
        record,
        reference_frame="world/tube-centre",
        start_pose_xyzw=[0, 0, 0, 0, 0, 0, 1],
        expected_pose_xyzw=[0, 0, 0, 0, 0, 0, 1],
        final_pose_xyzw=[*final_position, 0, 0, 0, 1],
    )
    return finalize_trial(record, "success", total_duration_seconds=4.5)


def test_trial_error_calculations_use_metres_and_degrees():
    assert np.isclose(translation_error_m([0, 0, 0], [0.003, 0.004, 0]), 0.005)
    quarter_turn = [0, 0, np.sqrt(0.5), np.sqrt(0.5)]
    assert np.isclose(orientation_error_degrees([0, 0, 0, 1], quarter_turn), 90.0)


def test_simulation_acceptance_config_has_one_approved_strict_translation_limit():
    configuration = configuration_module.load_configuration()
    task_values = configuration["task"]["task"]
    acceptance = task_values["acceptance"]
    assert task_values["placement_check_tolerance"] == 0.005
    assert acceptance["translation_tolerance_m"] == task_values["placement_check_tolerance"]
    assert acceptance["reference_frame_approved"] is True
    assert acceptance["translation_tolerance_approved"] is True
    assert acceptance["orientation_scored"] is False
    assert acceptance["orientation_tolerance_degrees"] is None

    loaded = {
        "project.yaml": configuration["project"],
        "workspace.yaml": configuration["workspace"],
        "test_tube.yaml": configuration["tube"],
        "robot_config.yaml": configuration["robot"],
        "scene_contract.yaml": configuration["scene"],
        "task.yaml": deepcopy(configuration["task"]),
        "models.yaml": configuration["models"],
    }
    loaded["task.yaml"]["task"]["acceptance"]["translation_tolerance_m"] = 0.015
    with patch.object(
        configuration_module, "load_yaml", side_effect=lambda name: loaded[name]
    ):
        with np.testing.assert_raises_regex(ValueError, "must equal"):
            configuration_module.load_configuration()

    loaded["task.yaml"] = deepcopy(configuration["task"])
    loaded["task.yaml"]["task"]["placement_check_tolerance"] = 0.015
    loaded["task.yaml"]["task"]["acceptance"]["translation_tolerance_m"] = 0.015
    with patch.object(
        configuration_module, "load_yaml", side_effect=lambda name: loaded[name]
    ):
        with np.testing.assert_raises_regex(ValueError, "specified 0.005 metres"):
            configuration_module.load_configuration()


def test_trial_schema_and_ids_are_unique_and_keep_stage_durations():
    first = new_trial_record()
    second = new_trial_record()
    assert first["run_id"] != second["run_id"]
    record_stage_duration(first, "approach", 1.25)
    assert validate_trial_record(first)
    assert first["stage_durations_seconds"] == {"approach": 1.25}
    with np.testing.assert_raises_regex(ValueError, "already recorded"):
        record_stage_duration(first, "approach", 0.5)


def test_reset_pose_verification_and_trial_series_isolation():
    expected = [0, 0, 0, 0, 0, 0, 1]
    report = verify_reset_start_pose(
        [0.001, 0, 0, 0, 0, 0, 1], expected,
        position_tolerance_m=0.001, orientation_tolerance_degrees=0.1,
    )
    assert np.isclose(report["position_error_m"], 0.001)
    with np.testing.assert_raises_regex(ValueError, "reset pose"):
        verify_reset_start_pose(
            [0.0011, 0, 0, 0, 0, 0, 1], expected,
            position_tolerance_m=0.001, orientation_tolerance_degrees=0.1,
        )

    first = _successful_trial()
    second = _successful_trial()
    assert aggregate_trials([first, second])["trials"] == 2
    second["identifiers"]["scene"] = "different-scene"
    with np.testing.assert_raises_regex(ValueError, "mixed scene identifiers"):
        aggregate_trials([first, second])
    second["run_id"] = first["run_id"]
    with np.testing.assert_raises_regex(ValueError, "duplicate run IDs"):
        aggregate_trials([first, second])


def test_batch_validation_rejects_mixed_batches_duplicate_and_missing_indexes():
    batch_id = "batch-integrity-test"
    records = [
        _successful_trial(batch_id=batch_id, trial_index=index)
        for index in range(1, 31)
    ]
    assert validate_trial_batch(records, expected_batch_id=batch_id) == records

    mixed = list(records)
    mixed[-1] = dict(mixed[-1], batch_id="another-batch")
    with np.testing.assert_raises_regex(ValueError, "mixed batch IDs"):
        aggregate_trials(mixed)

    duplicate = [dict(record) for record in records]
    duplicate[-1]["trial_index"] = 29
    with np.testing.assert_raises_regex(ValueError, "duplicate trial indexes"):
        validate_trial_batch(duplicate, expected_batch_id=batch_id)

    missing = list(records[:-1]) + [
        dict(records[-1], trial_index=31),
    ]
    with np.testing.assert_raises_regex(ValueError, "indexes must be unique and ordered"):
        validate_trial_batch(missing, expected_batch_id=batch_id)

    with np.testing.assert_raises_regex(ValueError, "exactly 30 records"):
        validate_trial_batch(records[:-1], expected_batch_id=batch_id)


def test_batch_loader_filters_historical_standalone_records_by_batch_id():
    batch_id = "current-batch"
    old_record = new_trial_record()
    finalize_trial(
        old_record, "aborted", total_duration_seconds=0.1,
        failure_stage="historical", failure_message="preserved legacy record",
    )
    current_record = _successful_trial(batch_id=batch_id, trial_index=1)
    with tempfile.TemporaryDirectory() as directory:
        save_trial_record(old_record, directory)
        save_trial_record(current_record, directory)
        loaded = load_trial_batch(directory, batch_id, expected_count=1)
        assert [record["run_id"] for record in loaded] == [current_record["run_id"]]
        with np.testing.assert_raises_regex(ValueError, "mixes batch and standalone"):
            load_trial_records(directory)


def test_trial_success_rejects_exact_boundary_and_just_outside_tolerance():
    for final_x in (0.005, 0.005001):
        outside = new_trial_record(
            code_id="code", config_id="config", scene_id="scene", simulator_version="sim",
            translation_tolerance_m=0.005, reference_frame="world/tube-centre",
            reference_frame_approved=True, translation_tolerance_approved=True,
            approval_source="test", orientation_scored=False,
        )
        outside["reset_verification"] = _verified_reset_verification()
        record_tube_measurement(
            outside, reference_frame="world/tube-centre",
            start_pose_xyzw=[0, 0, 0, 0, 0, 0, 1],
            expected_pose_xyzw=[0, 0, 0, 0, 0, 0, 1],
            final_pose_xyzw=[final_x, 0, 0, 0, 0, 0, 1],
        )
        try:
            finalize_trial(outside, "success", total_duration_seconds=1.0)
        except ValueError as exc:
            assert "under the accepted tolerance" in str(exc)
        else:
            raise AssertionError("trial at or outside the threshold was successful")


def test_trial_success_rejects_missing_metrics_and_unapproved_tolerance():
    missing = new_trial_record(
        code_id="code", config_id="config", scene_id="scene", simulator_version="sim",
        translation_tolerance_m=None, reference_frame=None,
    )
    try:
        finalize_trial(missing, "success", total_duration_seconds=1.0)
    except ValueError as exc:
        assert "reference frame" in str(exc)
    else:
        raise AssertionError("trial with missing measurement was successful")
    assert missing["outcome"] == "running"

    no_limit = new_trial_record(
        code_id="code", config_id="config", scene_id="scene", simulator_version="sim",
        translation_tolerance_m=None, reference_frame="world/tube-centre",
        reference_frame_approved=True,
        translation_tolerance_approved=True,
        approval_source="test",
        orientation_scored=False,
    )
    record_tube_measurement(
        no_limit, reference_frame="world/tube-centre",
        start_pose_xyzw=[0, 0, 0, 0, 0, 0, 1],
        expected_pose_xyzw=[0, 0, 0, 0, 0, 0, 1],
        final_pose_xyzw=[0, 0, 0, 0, 0, 0, 1],
    )
    no_limit["reset_verification"] = _verified_reset_verification()
    try:
        finalize_trial(no_limit, "success", total_duration_seconds=1.0)
    except ValueError as exc:
        assert "accepted translation tolerance" in str(exc)
    else:
        raise AssertionError("trial without an approved tolerance was successful")


def test_trial_success_requires_explicit_reference_and_tolerance_approval():
    for approval_field in ("reference_frame_approved", "translation_tolerance_approved"):
        record = _successful_trial()
        record["acceptance"][approval_field] = False
        with np.testing.assert_raises_regex(ValueError, "requires owner approval|requires approval"):
            validate_trial_record(record)


def test_collision_trial_cannot_be_successful():
    record = _successful_trial()
    record_collision_event(record, {"pair": ["finger", "tube"], "expected": False})
    try:
        validate_trial_record(record)
    except ValueError as exc:
        assert "collision events" in str(exc)
    else:
        raise AssertionError("trial with a collision event was successful")


def test_failed_and_aborted_records_preserve_partial_data_on_disk():
    failed = new_trial_record(code_id="code")
    record_collision_event(failed, {"pair": ["robot", "table"], "expected": False})
    finalize_trial(failed, "failed", total_duration_seconds=0.2,
                   failure_stage="home", failure_message="unexpected collision")
    aborted = new_trial_record(code_id="code")
    finalize_trial(aborted, "aborted", total_duration_seconds=0.1,
                   failure_stage="approach", failure_message="external stop")

    with tempfile.TemporaryDirectory() as directory:
        first_path = save_trial_record(failed, directory)
        second_path = save_trial_record(aborted, directory)
        assert first_path != second_path
        with np.testing.assert_raises(FileExistsError):
            save_trial_record(failed, directory)
        first = json.loads(first_path.read_text(encoding="utf-8"))
        second = json.loads(second_path.read_text(encoding="utf-8"))
        assert first["outcome"] == "failed" and len(first["collision_events"]) == 1
        assert first["measurement"]["final_tube_pose_xyzw"] is None
        assert second["outcome"] == "aborted" and second["failure_stage"] == "approach"


def test_trial_recorder_times_stages_and_saves_unscored_completion():
    record = new_trial_record(code_id="code")
    with tempfile.TemporaryDirectory() as directory:
        recorder = TrialRecorder(record, directory)
        recorder.begin_stage("home")
        with np.testing.assert_raises_regex(RuntimeError, "still active"):
            recorder.begin_stage("approach")
        recorder.end_stage()
        path = recorder.finish(
            "unscored", failure_stage="acceptance_definition",
            failure_message="frame and tolerance not approved",
        )
        assert path.exists()
        loaded = json.loads(path.read_text(encoding="utf-8"))
        assert loaded["outcome"] == "unscored"
        assert loaded["stage_durations_seconds"]["home"] >= 0
        assert aggregate_trials([loaded])["unscored"] == 1
        with np.testing.assert_raises_regex(RuntimeError, "already finalized"):
            recorder.finish("failed", failure_stage="home", failure_message="retry")


def test_file_hashes_are_stable_and_distinguish_changed_inputs():
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        config = root / "config.yaml"
        code = root / "code.py"
        config.write_text("value: 1\n", encoding="utf-8")
        code.write_text("pass\n", encoding="utf-8")
        initial = sha256_paths([config, code], root)
        assert initial == sha256_paths([code, config], root)
        assert sha256_file(config) != sha256_file(code)
        config.write_text("value: 2\n", encoding="utf-8")
        assert sha256_paths([config, code], root) != initial


def test_saved_trial_loader_validates_records_and_identity():
    with tempfile.TemporaryDirectory() as directory:
        record = new_trial_record()
        finalize_trial(record, "aborted", total_duration_seconds=0.1,
                       failure_stage="reset", failure_message="reset mismatch")
        path = save_trial_record(record, directory)
        loaded = load_trial_records(directory)
        assert [item["run_id"] for item in loaded] == [record["run_id"]]
        path.rename(Path(directory) / "trial-wrong.json")
        with np.testing.assert_raises_regex(ValueError, "filename does not match"):
            load_trial_records(directory)


def test_legacy_unscored_trial_loads_without_being_converted():
    record = new_trial_record()
    finalize_trial(
        record, "unscored", total_duration_seconds=0.1,
        failure_stage="acceptance_definition",
        failure_message="historical record had no approved measurement reference",
    )
    record["schema_version"] = 1
    for field in ("batch_id", "trial_index", "reset_verification", "safety_stop",
                  "safety_stop_reason"):
        record.pop(field, None)
    for field in (
        "placement_reference", "translation_tolerance_approved",
        "approval_source", "orientation_scored",
    ):
        record["acceptance"].pop(field, None)

    with tempfile.TemporaryDirectory() as directory:
        save_trial_record(record, directory)
        loaded = load_trial_records(directory)[0]

    assert loaded["schema_version"] == 1
    assert loaded["outcome"] == "unscored"
    assert loaded["acceptance"]["reference_frame_approved"] is False


def test_trial_aggregate_counts_exactly_27_of_30_but_collision_blocks_gate():
    batch_id = "batch-collision-test"
    records = [
        _successful_trial(batch_id=batch_id, trial_index=index)
        for index in range(1, 28)
    ]
    for index, outcome in enumerate(("failed", "failed", "failed"), start=28):
        record = new_trial_record(
            code_id="code-sha256:test", config_id="config-sha256:test",
            scene_id="scene-sha256:test", simulator_version="CoppeliaSim test",
            batch_id=batch_id, trial_index=index,
        )
        record["reset_verification"] = _verified_reset_verification()
        if index == 28:
            record_collision_event(record, {"pair": ["robot", "table"], "expected": False})
        finalize_trial(record, outcome, total_duration_seconds=0.5,
                       failure_stage="transfer", failure_message=outcome)
        records.append(record)

    result = aggregate_trials(records)
    assert result["trials"] == 30
    assert result["successes"] == 27
    assert result["failures"] == 3
    assert result["collision_trials"] == 1
    assert result["batch_id"] == batch_id
    assert result["batch_ordered"] and result["reset_verified"]
    assert result["identifiers_complete"] and result["identifiers_consistent"]
    assert result["meets_27_of_30_gate"] is False


def test_trial_aggregate_passes_27_of_30_only_without_collisions():
    batch_id = "batch-pass-test"
    records = [
        _successful_trial(batch_id=batch_id, trial_index=index)
        for index in range(1, 28)
    ]
    for index in range(28, 31):
        record = new_trial_record(
            code_id="code-sha256:test", config_id="config-sha256:test",
            scene_id="scene-sha256:test", simulator_version="CoppeliaSim test",
            batch_id=batch_id, trial_index=index,
        )
        record["reset_verification"] = _verified_reset_verification()
        finalize_trial(record, "failed", total_duration_seconds=0.5,
                       failure_stage="transfer", failure_message="transfer failed")
        records.append(record)
    result = aggregate_trials(records)
    assert result["successes"] == 27
    assert result["success_rate"] == 0.9
    assert result["collision_trials"] == 0
    assert result["identifiers_complete"] and result["identifiers_consistent"]
    assert result["batch_identity_complete"] and result["batch_ordered"]
    assert result["reset_verified"] and result["outcomes_complete"]
    assert result["meets_27_of_30_gate"] is True


def test_repeatability_gate_rejects_unscored_running_and_aborted_records():
    batch_id = "batch-outcome-test"
    for final_outcome in ("unscored", "running", "aborted"):
        records = [
            _successful_trial(batch_id=batch_id, trial_index=index)
            for index in range(1, 28)
        ]
        for index in (28, 29):
            record = new_trial_record(
                code_id="code-sha256:test", config_id="config-sha256:test",
                scene_id="scene-sha256:test", simulator_version="CoppeliaSim test",
                batch_id=batch_id, trial_index=index,
            )
            record["reset_verification"] = _verified_reset_verification()
            finalize_trial(
                record, "failed", total_duration_seconds=0.5,
                failure_stage="transfer", failure_message="ordinary transfer failure",
            )
            records.append(record)
        last = new_trial_record(
            code_id="code-sha256:test", config_id="config-sha256:test",
            scene_id="scene-sha256:test", simulator_version="CoppeliaSim test",
            batch_id=batch_id, trial_index=30,
        )
        last["reset_verification"] = _verified_reset_verification()
        if final_outcome != "running":
            finalize_trial(
                last, final_outcome, total_duration_seconds=0.5,
                failure_stage="transfer", failure_message=final_outcome,
            )
        records.append(last)

        result = aggregate_trials(records)
        assert result["successes"] == 27
        assert result["meets_27_of_30_gate"] is False


def test_fake_three_trial_batch_injects_one_failure_and_aggregates_two_successes():
    class FakeSimulation:
        def __init__(self):
            self.loads = 0
            self.starts = 0
            self.stops = 0
            self.state = 0

        def reload(self):
            assert self.state == 0
            self.loads += 1

        def start(self):
            assert self.state == 0
            self.state = 1
            self.starts += 1

        def stop(self):
            self.state = 0
            self.stops += 1

    fake_sim = FakeSimulation()
    parsed = parse_args([
        "--trials", "3", "--inject-failure", "unreachable-target",
    ])
    injected_modes = []

    with tempfile.TemporaryDirectory() as directory:
        def execute_fake_trial(trial_number, injected_mode, batch_id):
            fake_sim.reload()
            fake_sim.start()
            injected_modes.append(injected_mode)
            try:
                if injected_mode:
                    recorder = TrialRecorder(
                        new_trial_record(
                            code_id="code-sha256:test",
                            config_id="config-sha256:test",
                            scene_id="scene-sha256:test",
                            simulator_version="CoppeliaSim test",
                            batch_id=batch_id,
                            trial_index=trial_number,
                        ),
                        directory,
                    )
                    return_record = recorder.record
                    recorder.finish(
                        "failed",
                        failure_stage="transfer",
                        failure_message="Injected ordinary trial failure.",
                    )
                    return return_record
                record = _successful_trial(
                    final_position=(0.001, 0.0, 0.0),
                    batch_id=batch_id,
                    trial_index=trial_number,
                )
                save_trial_record(record, directory)
                return record
            finally:
                fake_sim.stop()

        with redirect_stdout(StringIO()) as output:
            summary, records = pick_and_place.run_trial_batch(
                parsed.trials, execute_fake_trial, parsed.inject_failure
            )

        assert summary["trials"] == 3
        assert summary["successes"] == 2
        assert summary["failures"] == 1
        assert summary["collision_trials"] == 0
        assert summary["meets_27_of_30_gate"] is False
        assert [record["failure_stage"] for record in records] == [
            None, "transfer", None,
        ]
        assert injected_modes == [None, "unreachable-target", None]
        assert (fake_sim.loads, fake_sim.starts, fake_sim.stops) == (3, 3, 3)
        assert fake_sim.state == 0
        assert len(load_trial_records(directory)) == 3
        assert "Scored successes / N: 2 / 3" in output.getvalue()
        assert "transfer=1" in output.getvalue()


def test_fake_thirty_trial_batch_passes_only_at_27_successes_and_zero_collisions():
    executed_indexes = []
    with tempfile.TemporaryDirectory() as directory:
        def execute_fake_trial(index, injection, batch_id):
            assert injection is None
            executed_indexes.append(index)
            if index <= 27:
                record = _successful_trial(batch_id=batch_id, trial_index=index)
            else:
                record = new_trial_record(
                    code_id="code-sha256:test", config_id="config-sha256:test",
                    scene_id="scene-sha256:test", simulator_version="CoppeliaSim test",
                    batch_id=batch_id, trial_index=index,
                )
                record["reset_verification"] = _verified_reset_verification()
                finalize_trial(
                    record, "failed", total_duration_seconds=0.5,
                    failure_stage="transfer", failure_message="ordinary transfer failure",
                )
            save_trial_record(record, directory)
            return record

        with redirect_stdout(StringIO()) as output:
            summary, records = pick_and_place.run_trial_batch(30, execute_fake_trial)

        batch_id = summary["batch_id"]
        loaded = load_trial_batch(directory, batch_id)
        assert executed_indexes == list(range(1, 31))
        assert len(records) == len(loaded) == 30
        assert summary["successes"] == 27
        assert summary["failures"] == 3
        assert summary["collision_trials"] == 0
        assert summary["batch_ordered"] and summary["reset_verified"]
        assert summary["meets_27_of_30_gate"] is True
        assert "Gate result: PASS" in output.getvalue()


def test_trial_batch_stops_after_a_collision_safety_stop():
    calls = []

    with tempfile.TemporaryDirectory() as directory:
        def execute_trial(index, _injection, batch_id):
            calls.append(index)
            record = new_trial_record(
                code_id="code", config_id="config", scene_id="scene",
                simulator_version="CoppeliaSim test", batch_id=batch_id, trial_index=index,
            )
            record_collision_event(record, {"pair": ["ur5", "table"], "expected": False})
            record["safety_stop"] = True
            record["safety_stop_reason"] = "unexpected_collision"
            recorder = TrialRecorder(record, directory)
            recorder.finish(
                "failed", failure_stage="home", failure_message="unexpected collision",
            )
            return record

        with redirect_stdout(StringIO()) as output:
            summary, records = pick_and_place.run_trial_batch(30, execute_trial)

    assert calls == [1]
    assert len(records) == 1
    assert summary["trials"] == 1
    assert summary["collision_trials"] == 1
    assert summary["meets_27_of_30_gate"] is False
    assert "SAFETY STOP: unexpected_collision" in output.getvalue()


def test_offline_failure_modes_finalize_and_leave_fake_simulator_stopped():
    events = []

    class FakeSimulation:
        def __init__(self):
            self.state = 0
            self.loads = 0
            self.starts = 0
            self.stops = 0
            self.scene = types.SimpleNamespace(simulation=self)
            self.app = types.SimpleNamespace(loadScene=self.load_scene)
            self.self = types.SimpleNamespace(setStepping=lambda enabled: None)

        def load_scene(self, scene_path):
            assert self.state == 0
            self.loads += 1
            events.append("reload")

        def start(self):
            self.state = 1
            self.starts += 1
            events.append("start")

        def stop(self):
            self.state = 0
            self.stops += 1
            events.append("stop")

    class FakeTube:
        def __init__(self, pose):
            self.pose = pose

        def getPose(self):
            return self.pose

    class FakeTrialCell:
        pose_offset_m = 0.0
        completion_pose = None

        def __init__(self, sim, configuration):
            self.sim = sim
            source = configuration["workspace"]["racks"]["source"]["position"]
            tube_length = configuration["tube"]["test_tube"]["length"]
            self.tube = FakeTube([
                source[0] + self.pose_offset_m,
                source[1],
                source[2] + tube_length / 2,
                0, 0, 0, 1,
            ])
            self.dest = configuration["workspace"]["racks"]["destination"]["position"]
            self.tube_cfg = {"length": tube_length}
            self.collision_observations = []
            self.task_state = TaskStateMachine()

        def bind(self):
            events.append("bind")

        def build_arm(self):
            events.append("build")

        def validate_targets(self):
            events.append("validate")

        def report_robot_binding(self):
            events.append("report")

        def validate_startup_control_configuration(self):
            events.append("validate-control")

        def configure_contact_geometry(self):
            events.append("configure")

        def initialize_runtime_motion(self):
            events.append("initialize")

        def run(self):
            events.append("run")
            if self.completion_pose is not None:
                self.tube.pose = list(self.completion_pose)
            self.task_state.state = TaskState.COMPLETE

    sim = FakeSimulation()
    configuration = configuration_module.load_configuration()
    identity = {
        "code_id": "code-sha256:test",
        "config_id": "config-sha256:test",
        "scene_id": "scene-sha256:test",
        "simulator_version": "CoppeliaSim test",
    }
    with tempfile.TemporaryDirectory() as directory:
        with patch.object(pick_and_place, "Cell", FakeTrialCell):
            records = [
                pick_and_place.execute_trial(
                    sim,
                    configuration,
                    Path("offline-fake-scene.ttt"),
                    identity,
                    index,
                    inject_failure=mode,
                    results_directory=directory,
                )
                for index, mode in enumerate(
                    ("missing-object", "unreachable-target", "timeout"), start=1
                )
            ]

        assert [record["outcome"] for record in records] == ["failed"] * 3
        assert [record["failure_stage"] for record in records] == [
            "scene_bind", "target_validation", "runtime_initialization",
        ]
        assert sim.loads == 3
        assert sim.starts == 1
        assert sim.stops == 1
        assert sim.state == 0
        assert len(load_trial_records(directory)) == 3

        events.clear()
        unapproved_configuration = deepcopy(configuration)
        unapproved_configuration["task"]["task"]["acceptance"][
            "reference_frame_approved"
        ] = False
        unapproved_configuration["task"]["task"]["acceptance"][
            "translation_tolerance_approved"
        ] = False
        with patch.object(pick_and_place, "Cell", FakeTrialCell):
            completed_record = pick_and_place.execute_trial(
                sim,
                unapproved_configuration,
                Path("offline-fake-scene.ttt"),
                identity,
                4,
                results_directory=directory,
            )
        assert completed_record["outcome"] == "unscored", completed_record["failure_message"]
        assert events.index("reload") < events.index("bind")
        assert events.index("start") < events.index("initialize") < events.index("run")
        assert events.index("run") < events.index("stop")
        assert sim.state == 0

        destination = configuration["workspace"]["racks"]["destination"]["position"]
        tube_length = configuration["tube"]["test_tube"]["length"]
        FakeTrialCell.completion_pose = [
            destination[0], destination[1], destination[2] + tube_length / 2,
            0, 0, 0, 1,
        ]
        with patch.object(pick_and_place, "Cell", FakeTrialCell):
            scored_record = pick_and_place.execute_trial(
                sim,
                configuration,
                Path("offline-fake-scene.ttt"),
                identity,
                5,
                results_directory=directory,
            )
        assert scored_record["outcome"] == "success"
        assert scored_record["acceptance"]["reference_frame_approved"] is True
        assert scored_record["acceptance"]["translation_tolerance_approved"] is True
        assert (
            scored_record["measurement"]["reference_frame"]
            == "world/generated_cylinder_geometric_center_object_origin"
        )
        assert scored_record["measurement"]["placement_translation_error_m"] == 0.0
        assert scored_record["measurement"]["placement_orientation_error_degrees"] == 0.0
        FakeTrialCell.completion_pose = None

        FakeTrialCell.pose_offset_m = RESET_POSITION_TOLERANCE_M * 2
        starts_before_reset_failure = sim.starts
        with patch.object(pick_and_place, "Cell", FakeTrialCell):
            reset_failure = pick_and_place.execute_trial(
                sim,
                configuration,
                Path("offline-fake-scene.ttt"),
                identity,
                6,
                results_directory=directory,
            )
        assert reset_failure["outcome"] == "failed"
        assert reset_failure["failure_stage"] == "task_start"
        assert reset_failure["reset_verification"]["verified"] is False
        assert reset_failure["safety_stop"] is True
        assert sim.starts == starts_before_reset_failure
        assert sim.state == 0


def test_empty_trial_aggregate_does_not_pass_gate():
    assert aggregate_trials([])["meets_27_of_30_gate"] is False


def test_incomplete_trial_identifiers_block_repeatability_gate():
    records = [_successful_trial() for _ in range(27)]
    for outcome in ("failed", "failed", "aborted"):
        record = new_trial_record()
        finalize_trial(record, outcome, total_duration_seconds=0.5,
                       failure_stage="transfer", failure_message=outcome)
        records.append(record)
    result = aggregate_trials(records)
    assert result["successes"] == 27
    assert result["identifiers_complete"] is False
    assert result["meets_27_of_30_gate"] is False


def test_empty_tool_path_check_keeps_gripper_and_tube_stationary():
    cell = FakeCell()
    cell.solve = lambda _position, seed=None, enforce_branch=False: np.asarray(seed).copy()
    cell.settle = lambda _expected: {"position_error_m": 0.0}
    initial_tube_pose = list(cell.tube.pose)
    cell.run_path_check()
    assert cell.task_state.state is TaskState.COMPLETE
    assert cell.tube.pose == initial_tube_pose


def test_verbose_motion_diagnostics_print_for_one_fake_move():
    cell = FakeCell()
    cell.verbose_motion = True
    cell.tool_down = np.eye(3)
    q_goal = np.array([0.1, -0.1, 0.1, 0.0, 0.05, -0.05])
    target = cell.arm.chain(q_goal)[0]
    cell.solve = lambda position, seed=None, enforce_branch=False: q_goal.copy()

    class Joint:
        def __init__(self, position):
            self.joint = self
            self.position = float(position)
            self.targetPosition = float(position)

    cell.joints = [Joint(0.0) for _ in range(6)]

    def command(q):
        cell.q_now = np.asarray(q, float)
        for joint, value in zip(cell.joints, cell.q_now):
            joint.joint.position = float(value)
            joint.targetPosition = float(value)

    cell.command = command

    output = StringIO()
    with redirect_stdout(output):
        result = Cell.move_to(cell, "diagnostic test move", target)

    text = output.getvalue()
    assert result["position_error_m"] < cell.task_cfg["tcp_settle_tolerance"]
    assert "[verbose-motion] label: diagnostic test move" in text
    assert "[verbose-motion] q_seed:" in text
    assert "[verbose-motion] q_goal:" in text
    assert "[verbose-motion] max|q_goal - q_seed|" in text
    assert "[verbose-motion] predicted TCP:" in text
    assert "[verbose-motion] requested target position:" in text
    assert "[verbose-motion] measured joint positions:" in text
    assert "[verbose-motion] per-joint tracking error measured-commanded:" in text
    assert "[verbose-motion] final: PASS" in text
    assert "q_seed: [0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000]" in text
    assert "q_goal: [0.100000, -0.100000, 0.100000, 0.000000, 0.050000, -0.050000]" in text
    assert not any(event[0] == "jaw" for event in cell.events)


def test_verbose_motion_off_has_no_diagnostic_lines():
    cell = FakeCell()
    cell.verbose_motion = False
    cell.tool_down = np.eye(3)
    q_goal = np.array([0.1, -0.1, 0.1, 0.0, 0.05, -0.05])
    target = cell.arm.chain(q_goal)[0]
    cell.solve = lambda position, seed=None, enforce_branch=False: q_goal.copy()

    class Joint:
        def __init__(self):
            self.joint = self
            self.position = 0.0
            self.targetPosition = 0.0

    cell.joints = [Joint() for _ in range(6)]

    def command(q):
        cell.q_now = np.asarray(q, float)
        for joint, value in zip(cell.joints, cell.q_now):
            joint.joint.position = float(value)
            joint.targetPosition = float(value)

    cell.command = command

    output = StringIO()
    with redirect_stdout(output):
        Cell.move_to(cell, "diagnostic test move", target)

    assert "[verbose-motion]" not in output.getvalue()


def test_preflight_resolves_required_scene_objects():
    objects = resolve_required_objects(FakeScene())

    assert set(objects) == set(REQUIRED_OBJECT_PATHS)


def test_preflight_reports_missing_scene_objects():
    scene = FakeScene()
    del scene.objects["/RG2"]

    try:
        resolve_required_objects(scene)
    except RuntimeError as exc:
        assert "/RG2" in str(exc)
    else:
        raise AssertionError("preflight accepted a scene missing /RG2")


def test_preflight_surfaces_unexpected_api_errors():
    class DisconnectedScene:
        def getObject(self, path):
            raise Exception("Remote API connection lost")

    try:
        resolve_required_objects(DisconnectedScene())
    except RuntimeError as exc:
        assert "Remote API connection lost" in str(exc)
    else:
        raise AssertionError("preflight hid a Remote API failure")


def test_preflight_rejects_duplicate_robot_or_gripper_roots():
    aliases = ["/UR5[0]", "/UR5[1]", "/RG2"]
    try:
        resolve_required_objects(FakeScene(), aliases=aliases)
    except RuntimeError as exc:
        assert "duplicate required objects" in str(exc)
        assert "/UR5[0]" in str(exc) and "/UR5[1]" in str(exc)
    else:
        raise AssertionError("preflight accepted duplicate robot roots")


def test_preflight_rejects_duplicate_required_joint_path():
    path = pick_and_place.JOINT_PATHS[0]
    aliases = [path + "[0]", path + "[1]"]
    try:
        resolve_required_objects(FakeScene(), aliases=aliases, required_paths=(path,))
    except RuntimeError as exc:
        assert path in str(exc)
    else:
        raise AssertionError("preflight accepted a duplicate required joint")


def test_scene_alias_enumeration_surfaces_api_errors():
    class BrokenScene:
        @property
        def orphans(self):
            raise RuntimeError("scene enumeration unavailable")

    try:
        pick_and_place.enumerate_scene_aliases(BrokenScene())
    except RuntimeError as exc:
        assert "scene enumeration unavailable" in str(exc)
    else:
        raise AssertionError("preflight hid scene enumeration failure")


def test_scene_alias_enumeration_walks_object_tree():
    class Node:
        def __init__(self, name, children=()):
            self.name = name
            self.children = list(children)

    scene = type("Scene", (), {"orphans": [
        Node("UR5", [Node("joint")]), Node("RG2"),
    ]})()
    assert pick_and_place.enumerate_scene_aliases(scene) == [
        "/UR5", "/UR5/joint", "/RG2",
    ]


def test_build_rejects_existing_workcell_objects_before_modifying_scene():
    scene = FakeScene(paths=("/TestTube",))
    sim = type("Sim", (), {"scene": scene})()
    cell = Cell(sim)

    try:
        cell.build()
    except RuntimeError as exc:
        assert "/TestTube" in str(exc)
    else:
        raise AssertionError("builder accepted a conflicting workcell object")

    assert set(scene.objects) == {"/TestTube"}
    assert "/TestTube" in BUILD_OBJECT_PATHS


def test_cli_modes_are_mutually_exclusive():
    assert parse_args(["--preflight"]).preflight
    assert parse_args(["--build-scene"]).build_scene
    assert parse_args(["--home-only"]).home_only
    assert parse_args(["--path-check"]).path_check
    assert parse_args(["--trials", "30"]).trials == 30
    assert parse_args(["--verbose-motion"]).verbose_motion
    assert parse_args([]).verbose_motion is False
    assert parse_args(["--preflight", "--scene-file", "results/check.ttt"]).scene_file == Path("results/check.ttt")

    with redirect_stderr(StringIO()):
        try:
            parse_args(["--preflight", "--build-scene"])
        except SystemExit as exc:
            assert exc.code == 2
        else:
            raise AssertionError("CLI accepted mutually exclusive scene modes")

    with redirect_stderr(StringIO()):
        try:
            parse_args(["--preflight", "--home-only"])
        except SystemExit as exc:
            assert exc.code == 2
        else:
            raise AssertionError("CLI accepted preflight and home-only together")

    with redirect_stderr(StringIO()):
        try:
            parse_args(["--inject-failure", "timeout"])
        except SystemExit as exc:
            assert exc.code == 2
        else:
            raise AssertionError("CLI accepted failure injection without --trials")
    with redirect_stderr(StringIO()):
        try:
            parse_args(["--trials", "0"])
        except SystemExit as exc:
            assert exc.code == 2
        else:
            raise AssertionError("CLI accepted a zero-trial batch")

    try:
        pick_and_place.main(["--trials", "3", "--inject-failure", "timeout"])
    except RuntimeError as exc:
        assert "offline test hook" in str(exc)
    else:
        raise AssertionError("live CLI accepted offline failure injection")


def _configuration_with_patch(config_name, mutate):
    config = deepcopy(configuration_module.load_configuration())
    key = {
        "project.yaml": "project", "workspace.yaml": "workspace",
        "test_tube.yaml": "tube", "robot_config.yaml": "robot",
        "scene_contract.yaml": "scene", "task.yaml": "task", "models.yaml": "models",
    }[config_name]
    mutate(config[key])
    return config


def _assert_configuration_rejected(config):
    files = {
        "project.yaml": config["project"], "workspace.yaml": config["workspace"],
        "test_tube.yaml": config["tube"], "robot_config.yaml": config["robot"],
        "scene_contract.yaml": config["scene"], "task.yaml": config["task"],
        "models.yaml": config["models"],
    }
    with patch.object(configuration_module, "load_yaml", side_effect=lambda name: files[name]):
        try:
            configuration_module.load_configuration()
        except ValueError:
            return
    raise AssertionError("invalid configuration was accepted")


def test_configuration_loads_all_project_files():
    config = configuration_module.load_configuration()
    assert set(config) == {"project", "workspace", "tube", "robot", "scene", "task", "models"}


def test_configured_home_target_matches_workspace_home():
    cell = FakeCell()
    runtime_home = np.asarray(cell.configured_targets()["home"], float)
    configured_home = np.asarray(cell.workspace["targets"]["home"], float)

    assert np.allclose(runtime_home, configured_home, rtol=0, atol=1e-12)


def test_configured_home_target_does_not_rederive_from_rack_or_offsets():
    cell = FakeCell()
    cell.workspace["targets"]["home"] = [0.30, -0.20, 1.10]
    cell.source = np.array([-0.50, 0.40, 0.775], float)
    cell.task_cfg["home_x_offset"] = 9.0
    cell.task_cfg["home_clearance"] = 9.0

    assert np.allclose(
        cell.configured_targets()["home"],
        np.array([0.30, -0.20, 1.10]),
        rtol=0,
        atol=1e-12,
    )


def test_configuration_rejects_attachment_grasp_model():
    config = _configuration_with_patch(
        "test_tube.yaml",
        lambda value: value["grasp"].update(initial_grasp_model="simplified_attachment"),
    )
    _assert_configuration_rejected(config)


def test_configuration_rejects_missing_required_scene_path():
    config = _configuration_with_patch(
        "scene_contract.yaml", lambda value: value["objects"].pop("gripper_tcp"))
    _assert_configuration_rejected(config)


def test_configuration_rejects_wrong_units_and_types():
    config = _configuration_with_patch("workspace.yaml", lambda value: value.update(units="mm"))
    _assert_configuration_rejected(config)
    config = _configuration_with_patch(
        "workspace.yaml", lambda value: value["table"].update(size="large"))
    _assert_configuration_rejected(config)


def test_configuration_rejects_nonfinite_and_nonpositive_dimensions():
    config = _configuration_with_patch(
        "task.yaml", lambda value: value["task"].update(approach_height=float("nan")))
    _assert_configuration_rejected(config)
    config = _configuration_with_patch(
        "test_tube.yaml", lambda value: value["test_tube"].update(outer_diameter=0))
    _assert_configuration_rejected(config)


def test_configuration_rejects_invalid_or_duplicate_scene_contract_paths():
    config = _configuration_with_patch(
        "scene_contract.yaml", lambda value: value["objects"].update(table="Table"))
    _assert_configuration_rejected(config)


def test_configuration_rejects_joint_order_and_candidate_frame_mismatch():
    config = _configuration_with_patch(
        "scene_contract.yaml",
        lambda value: value["objects"]["robot_joint_paths"].reverse(),
    )
    _assert_configuration_rejected(config)
    config = _configuration_with_patch(
        "scene_contract.yaml",
        lambda value: value["objects"].update(flange="/UR5/OtherFlange"),
    )
    _assert_configuration_rejected(config)
    config = _configuration_with_patch(
        "scene_contract.yaml", lambda value: value["objects"].update(table="/UR5"))
    _assert_configuration_rejected(config)


def test_motion_uses_configured_joint_speed():
    config = configuration_module.load_configuration()
    config["task"]["task"]["joint_speed"] = 2.0

    class MotionCell(Cell):
        def __init__(self):
            sim = type("Sim", (), {"scene": type("Scene", (), {
                "simulation": type("Simulation", (), {"timeStep": 1.0})(),
            })()})()
            super().__init__(sim, config)
            self.q = np.zeros(6)
            self.bounds = np.column_stack(([-6.283185482] * 6, [6.283185482] * 6))
            self.steps = 0

        def command(self, q):
            pass

        def step(self):
            self.steps += 1

    cell = MotionCell()
    cell.move_joints(np.ones(6), speed=0.5)
    assert cell.steps >= 4


def test_task_state_machine_accepts_sequence_and_rejects_illegal_transition():
    machine = TaskStateMachine()
    machine.transition(TaskState.VALIDATING)
    machine.transition(TaskState.READY)
    machine.transition(TaskState.HOME)
    try:
        machine.transition(TaskState.RELEASE)
    except RuntimeError as exc:
        assert "Illegal task transition" in str(exc)
    else:
        raise AssertionError("illegal task transition was accepted")
    machine.fail(RuntimeError("collision"))
    assert machine.state is TaskState.FAILED
    assert machine.failure == "RuntimeError: collision"


def test_failed_task_does_not_run_later_stages():
    cell = FakeCell()
    events = []

    def fail_home(label, position):
        events.append(label)
        raise RuntimeError("injected home failure")

    cell.validated_targets = cell.configured_targets()
    cell.validated_target_joints = {"home": np.zeros(6)}
    cell.move_to_validated_joint_target = lambda _label: fail_home("home", cell.validated_targets["home"])
    cell.tool_down = np.eye(3)
    try:
        cell.run()
    except RuntimeError as exc:
        assert "injected home failure" in str(exc)
    else:
        raise AssertionError("injected task failure was ignored")
    assert events == ["home"]
    assert cell.task_state.state is TaskState.FAILED
    assert TaskState.GRIPPER_OPEN not in cell.task_state.history


def _collision_test_cell():
    class CollisionObject:
        def __init__(self, handle):
            self.handle = handle
            self.results = {}

        def checkCollision(self, other_handle):
            return self.results.get(int(other_handle), (False, []))

    cell = Cell.__new__(Cell)
    cell.objects = {
        "robot_root": "/UR5",
        "gripper_root": "/RG2",
        "table": "/Table",
        "test_tube": "/TestTube",
    }
    cell.robot_link_paths = ("/UR5/link1_visible",)
    cell.ur5 = CollisionObject(1)
    cell.gripper = CollisionObject(2)
    table = CollisionObject(3)
    tube = CollisionObject(4)
    cell.collision_objects = [("/Table", table), ("/TestTube", tube)]
    cell.scene = type("Scene", (), {
        "getObject": lambda self, path: {"/Table": table, "/TestTube": tube}[path],
    })()
    cell.ur5_link_shapes = []
    cell.expected_contact_pairs = {frozenset((11, 4)), frozenset((12, 4))}
    cell.task_state = TaskStateMachine()
    cell.collision_observations = []
    return cell, table, tube, CollisionObject


def _transition_task_to_grasp(machine):
    for state in (
        TaskState.VALIDATING, TaskState.READY, TaskState.HOME,
        TaskState.GRIPPER_OPEN, TaskState.SOURCE_APPROACH, TaskState.APPROACH,
        TaskState.GRASP,
    ):
        machine.transition(state)


def test_collision_detected_and_query_failure_stop_motion():
    cell, table, tube, CollisionObject = _collision_test_cell()
    cell.ur5.results[2] = (True, [1, 2])
    try:
        cell.check_collisions()
    except RuntimeError as exc:
        assert "UR5/RG2 inter-model collision" in str(exc)
    else:
        raise AssertionError("inter-model collision was ignored")
    assert cell.collision_observations[0]["collided"] is True

    cell, table, tube, CollisionObject = _collision_test_cell()

    class BrokenObject(CollisionObject):
        def checkCollision(self, other_handle):
            raise OSError("remote query unavailable")

    cell.ur5 = BrokenObject(1)
    try:
        cell.check_collisions()
    except RuntimeError as exc:
        assert "Collision query failed" in str(exc)
    else:
        raise AssertionError("unavailable collision query was treated as clear")


def test_non_adjacent_ur5_link_collision_raises():
    cell, _table, _tube, CollisionObject = _collision_test_cell()
    first = CollisionObject(20)
    second = CollisionObject(22)
    first.results[22] = (True, [20, 22])
    cell.ur5_link_shapes = [
        (1, "/UR5/link1_visible", first),
        (3, "/UR5/joint/link/joint/link3_visible", second),
    ]

    try:
        cell.check_collisions()
    except RuntimeError as exc:
        assert "UR5 non-adjacent self-collision" in str(exc)
    else:
        raise AssertionError("non-adjacent UR5 self-collision was ignored")


def test_ur5_rg2_inter_model_collision_raises():
    cell, _table, _tube, _CollisionObject = _collision_test_cell()
    cell.ur5.results[cell.gripper.handle] = (True, [cell.ur5.handle, cell.gripper.handle])

    try:
        cell.check_collisions()
    except RuntimeError as exc:
        assert "UR5/RG2 inter-model collision" in str(exc)
    else:
        raise AssertionError("UR5/RG2 inter-model collision was ignored")


def test_finger_tube_contact_is_allowed_in_grasp_state():
    cell, _table, tube, _CollisionObject = _collision_test_cell()
    _transition_task_to_grasp(cell.task_state)
    cell.gripper.results[tube.handle] = (True, [11, tube.handle])

    observations = cell.check_collisions()

    contact = next(
        event for event in observations
        if event["moving_model"] == "/RG2" and event["obstacle"] == "/TestTube"
    )
    assert contact["expected_contact"] is True
    assert contact["whitelist_entry"] == "rg2_finger_test_tube_contact"


def test_finger_tube_contact_in_home_state_raises():
    cell, _table, tube, _CollisionObject = _collision_test_cell()
    cell.task_state.transition(TaskState.VALIDATING)
    cell.task_state.transition(TaskState.READY)
    cell.task_state.transition(TaskState.HOME)
    cell.gripper.results[tube.handle] = (True, [11, tube.handle])

    try:
        cell.check_collisions()
    except RuntimeError as exc:
        assert "Unexpected collision" in str(exc)
        assert "/RG2 and /TestTube" in str(exc)
    else:
        raise AssertionError("finger/tube contact was allowed in HOME")


def test_ur5_base_table_mounting_pair_is_whitelisted():
    cell, table, _tube, _CollisionObject = _collision_test_cell()
    cell.ur5.results[table.handle] = (
        True, [cell.ur5.handle, table.handle]
    )

    observations = cell.check_collisions()

    mount = next(
        event for event in observations
        if event["moving_model"] == "/UR5" and event["obstacle"] == "/Table"
    )
    assert mount["collided"] is True
    assert mount["expected_contact"] is True
    assert mount["whitelist_entry"] == "ur5_base_table_mount"

    base_shape = _CollisionObject(17)
    base_shape.results[table.handle] = (True, [base_shape.handle, table.handle])
    cell.ur5_link_shapes = [(1, cell.robot_link_paths[0], base_shape)]
    observations = cell.check_collisions()
    mount = next(
        event for event in observations
        if event["moving_model"] == cell.robot_link_paths[0]
        and event["obstacle"] == "/Table"
    )
    assert mount["expected_contact"] is True
    assert mount["whitelist_entry"] == "ur5_base_table_mount"


def test_runtime_startup_holds_measured_nonzero_joint_pose_not_stale_cache():
    measured = np.array([0.2, -0.4, 1.926, -0.2, 1.4, 0.8])
    stale = measured.copy()
    stale[2] = 1.256

    class Joint:
        def __init__(self, position):
            self.joint = self
            self.position = float(position)
            self.targetPosition = None

    cell = Cell.__new__(Cell)
    cell.joints = [Joint(position) for position in measured]
    cell.q = stale
    cell.robot_cfg = {
        "degrees_of_freedom": 6,
        "audit_comparison_tolerance": 1e-5,
    }
    cell.task_cfg = {"tcp_settle_max_steps": 10}
    steps = []
    cell.step = lambda: steps.append("step")

    settled = cell.hold_joints_until_stable()

    assert np.allclose(settled, measured)
    assert np.allclose(cell.q, measured)
    assert np.allclose(
        [joint.targetPosition for joint in cell.joints], measured
    )
    assert not np.allclose(stale, measured)
    assert len(steps) == 3


def test_runtime_startup_joint_hold_fails_on_stability_timeout():
    class Joint:
        def __init__(self):
            self.joint = self
            self.position = 0.2
            self.targetPosition = None

    cell = Cell.__new__(Cell)
    cell.joints = [Joint() for _ in range(6)]
    cell.q = np.zeros(6)
    cell.robot_cfg = {"degrees_of_freedom": 6, "audit_comparison_tolerance": 1e-5}
    cell.task_cfg = {"tcp_settle_max_steps": 4}
    steps = []

    def moving_step():
        steps.append("step")
        for joint in cell.joints:
            joint.position += 0.01

    cell.step = moving_step
    try:
        cell.hold_joints_until_stable()
    except RuntimeError as exc:
        assert "drifted from the commanded hold target" in str(exc)
    else:
        raise AssertionError("unstable joints passed startup settling")
    assert len(steps) == 1


def test_runtime_startup_joint_hold_fails_when_joints_settle_away_from_target():
    class Joint:
        def __init__(self):
            self.joint = self
            self.position = 0.0
            self.targetPosition = None

    cell = Cell.__new__(Cell)
    cell.joints = [Joint() for _ in range(6)]
    cell.robot_cfg = {"degrees_of_freedom": 6, "audit_comparison_tolerance": 1e-5}
    cell.task_cfg = {"tcp_settle_max_steps": 8}

    def settle_at_offset():
        for joint in cell.joints:
            joint.position = 0.02

    cell.step = settle_at_offset
    try:
        cell.hold_joints_until_stable(stage="startup test")
    except RuntimeError as exc:
        assert "drifted from the commanded hold target" in str(exc)
        assert "allowed 1e-05 rad" in str(exc)
    else:
        raise AssertionError("stable but displaced joints passed startup hold")


def test_target_validation_rejects_invalid_pose_coordinates():
    cell = FakeCell()
    previous_home = cell.workspace["targets"]["home"]
    cell.workspace["targets"]["home"] = [0.0, float("nan"), 1.07]
    try:
        cell.validate_targets()
    except RuntimeError as exc:
        assert "target 'home'" in str(exc)
        assert "three finite coordinates" in str(exc)
    else:
        raise AssertionError("non-finite target pose was accepted")
    finally:
        cell.workspace["targets"]["home"] = previous_home


def test_collision_whitelist_allows_only_exact_grasp_contact_pairs():
    cell = Cell.__new__(Cell)
    cell.objects = {"gripper_root": "/RG2", "test_tube": "/TestTube"}
    cell.task_state = TaskStateMachine()
    for state in (TaskState.VALIDATING, TaskState.READY, TaskState.HOME,
                  TaskState.GRIPPER_OPEN, TaskState.SOURCE_APPROACH, TaskState.APPROACH,
                  TaskState.GRASP):
        cell.task_state.transition(state)
    cell.expected_contact_pairs = {frozenset((11, 7)), frozenset((12, 7))}

    assert cell.is_expected_grasp_contact("/RG2", "/TestTube", [11, 7])
    assert not cell.is_expected_grasp_contact("/RG2", "/TestTube", [13, 7])
    assert not cell.is_expected_grasp_contact("/UR5", "/TestTube", [11, 7])
    cell.task_state.transition(TaskState.LIFT)
    assert cell.is_expected_grasp_contact("/RG2", "/TestTube", [12, 7])


def test_motion_rejects_joint_limit_and_ik_branch_jump():
    class MotionCell(Cell):
        def __init__(self):
            sim = type("Sim", (), {"scene": type("Scene", (), {
                "simulation": type("Simulation", (), {"timeStep": 0.05})(),
            })()})()
            super().__init__(sim)
            self.q = np.zeros(6)
            self.bounds = np.column_stack(([-1.0] * 6, [1.0] * 6))

        def step(self):
            raise AssertionError("out-of-bounds goal should fail before stepping")

    cell = MotionCell()
    try:
        cell.move_joints(np.array([1.1, 0, 0, 0, 0, 0]))
    except RuntimeError as exc:
        assert "outside configured joint limits" in str(exc)
    else:
        raise AssertionError("out-of-bounds joint goal was accepted")

    arm = make_arm()
    seed = np.zeros(6)
    arm._solve_from = lambda *args, **kwargs: np.array([1.0, 0, 0, 0, 0, 0])
    unrestricted = arm.solve(
        arm.chain(seed)[0], arm.chain(seed)[1], seed, min_z=-10,
        random_seeds=0, max_branch_jump=None,
    )
    assert np.array_equal(unrestricted, [1.0, 0, 0, 0, 0, 0])
    try:
        arm.solve(arm.chain(seed)[0], arm.chain(seed)[1], seed, min_z=-10,
                  random_seeds=0, max_branch_jump=0.5)
    except RuntimeError as exc:
        assert "No continuous IK solution within 0.5 rad per-joint branch limit" in str(exc)
        assert "seed=" in str(exc) and "candidate=" in str(exc)
    else:
        raise AssertionError("discontinuous IK solution was accepted")


def test_ik_solver_selects_a_continuous_candidate_before_nearest_unrestricted_candidate():
    arm = make_arm()
    seed = np.zeros(6)
    candidates = iter((
        np.array([0.51, 0, 0, 0, 0, 0]),
        np.array([0.51, 0, 0, 0, 0, 0]),
        np.array([0.49, 0.49, 0, 0, 0, 0]),
    ))
    arm._solve_from = lambda *args, **kwargs: next(candidates)

    selected = arm.solve(
        arm.chain(seed)[0], arm.chain(seed)[1], seed, min_z=-10,
        random_seeds=2, max_branch_jump=0.5,
    )

    assert np.array_equal(selected, [0.49, 0.49, 0, 0, 0, 0])
    assert np.max(np.abs(selected - seed)) <= 0.5


def test_move_to_rejects_ik_branch_jump_from_far_home_seed():
    cell = FakeCell()
    cell.q = np.zeros(6)
    calls = []
    cell.solve = lambda position, seed=None, enforce_branch=False: (
        calls.append((np.asarray(seed).copy(), enforce_branch))
        or np.array([3.517, -1.31, 1.925, -2.186, 1.569, 1.946])
    )
    cell.move_joints = lambda q_goal: (_ for _ in ()).throw(
        AssertionError("a large branch jump must be rejected before motion")
    )

    try:
        Cell.move_to(cell, "home", cell.configured_targets()["home"])
    except RuntimeError as exc:
        assert "IK branch jump exceeds 0.5 rad during home" in str(exc)
        assert "3.517" in str(exc)
    else:
        raise AssertionError("move_to accepted a distant IK solution")

    assert len(calls) == 2
    assert np.array_equal(calls[0][0], np.zeros(6))
    assert calls[0][1] is True
    assert np.array_equal(calls[1][0], np.zeros(6))
    assert calls[1][1] is False


def test_move_to_accepts_adjacent_ik_solution():
    cell = FakeCell()
    cell.q = np.zeros(6)
    goal = np.array([0.25, -0.1, 0.2, 0.0, 0.1, -0.15])
    calls = []
    moves = []
    cell.solve = lambda position, seed=None, enforce_branch=False: (
        calls.append((np.asarray(seed).copy(), enforce_branch)) or goal.copy()
    )
    cell.move_joints = lambda q_goal: moves.append(np.asarray(q_goal).copy())
    expected_result = {"position_error_m": 0.001, "orientation_error_degrees": 0.1}
    cell.settle = lambda position: expected_result

    result = Cell.move_to(cell, "home", cell.configured_targets()["home"])

    assert result is expected_result
    assert len(calls) == 1 and calls[0][1] is True
    assert len(moves) == 1 and np.array_equal(moves[0], goal)


def test_each_stepping_loop_aborts_when_step_raises():
    class StoppingCell(Cell):
        def __init__(self):
            super().__init__(type("Sim", (), {"scene": type("Scene", (), {
                "simulation": type("Simulation", (), {"timeStep": 0.05})(),
            })()})())
            self.q = np.zeros(6)
            self.bounds = np.column_stack(([-6.3] * 6, [6.3] * 6))
            self.robot_cfg = configuration_module.load_configuration()["robot"]["robot"]
            self.calls = 0
            self.tcp = type("TCP", (), {"getPose": lambda _: [0, 0, 0, 0, 0, 0, 1]})()
            self.jaw = type("Jaw", (), {"joint": type("Joint", (), {"position": 0.0})()})()

        def step(self):
            self.calls += 1
            raise RuntimeError("external stop")

        def command(self, q):
            pass

    config = configuration_module.load_configuration()["task"]["task"]
    cases = (
        lambda c: c.move_joints(np.ones(6) * 0.1),
        lambda c: c.follow(np.ones(6) * 0.1),
        lambda c: c.settle(np.ones(3)),
        lambda c: c.set_jaw(-0.01, "close"),
    )
    for action in cases:
        cell = StoppingCell()
        cell.task_cfg = config
        try:
            action(cell)
        except RuntimeError as exc:
            assert "external stop" in str(exc)
        else:
            raise AssertionError("stepping loop ignored an external stop")
        assert cell.calls == 1


def _audited_joint_snapshot():
    robot = configuration_module.load_configuration()["robot"]["robot"]
    count = robot["degrees_of_freedom"]
    paths = robot["joint_paths"]
    return robot, paths, ["revolute"] * count, robot["joint_limits_rad"], \
        robot["maximum_joint_velocity_rad_s"], [0.0] * count


def test_robot_joint_snapshot_accepts_audit_match():
    snapshot = _audited_joint_snapshot()
    bounds, positions = validate_joint_snapshot(*snapshot)
    assert bounds.shape == (6, 2)
    assert np.allclose(positions, np.zeros(6))


def test_robot_joint_snapshot_rejects_reordered_paths_and_wrong_types():
    snapshot = list(_audited_joint_snapshot())
    snapshot[1] = list(snapshot[1])
    snapshot[1][0], snapshot[1][1] = snapshot[1][1], snapshot[1][0]
    try:
        validate_joint_snapshot(*snapshot)
    except RuntimeError as exc:
        assert "joint order mismatch" in str(exc)
    else:
        raise AssertionError("robot joint order mismatch was accepted")

    snapshot = list(_audited_joint_snapshot())
    snapshot[2] = ["prismatic"] + snapshot[2][1:]
    try:
        validate_joint_snapshot(*snapshot)
    except RuntimeError as exc:
        assert "expected revolute" in str(exc)
    else:
        raise AssertionError("wrong robot joint type was accepted")


def test_robot_joint_snapshot_rejects_runtime_limit_and_position_mismatch():
    snapshot = list(_audited_joint_snapshot())
    snapshot[3] = [list(pair) for pair in snapshot[3]]
    snapshot[3][2][0] += 0.01
    try:
        validate_joint_snapshot(*snapshot)
    except RuntimeError as exc:
        assert "Joint limit mismatch" in str(exc) and snapshot[1][2] in str(exc)
    else:
        raise AssertionError("runtime joint limit mismatch was accepted")

    snapshot = list(_audited_joint_snapshot())
    snapshot[5] = [0.0] * 5 + [7.0]
    try:
        validate_joint_snapshot(*snapshot)
    except RuntimeError as exc:
        assert "outside its runtime bounds" in str(exc)
    else:
        raise AssertionError("out-of-range joint position was accepted")

    snapshot = _audited_joint_snapshot()
    try:
        validate_joint_snapshot(*snapshot, accelerations=[6.0] * 6)
    except RuntimeError as exc:
        assert "Joint max acceleration mismatch" in str(exc)
    else:
        raise AssertionError("runtime acceleration mismatch was accepted")


def test_arm_rejects_invalid_kinematic_shapes_and_frames():
    points = np.zeros((2, 3))
    axes = np.array([[0, 0, 1], [0, 0, 1]], float)
    with np.testing.assert_raises_regex(ValueError, "joint points must have shape"):
        Arm(points[:1], axes, [0, 0, 0], np.eye(3), [0, 0], [-1, -1], [1, 1])
    with np.testing.assert_raises_regex(ValueError, "joint axes must be normalized"):
        Arm(points, [[0, 0, 2], [0, 0, 1]], [0, 0, 0], np.eye(3),
            [0, 0], [-1, -1], [1, 1])
    with np.testing.assert_raises_regex(ValueError, "Quaternion norm"):
        from src.kinematics import quat_to_matrix
        quat_to_matrix([0, 0, 0, 0])


def test_rotation_error_reports_known_orientation_difference():
    assert rotation_error_degrees(np.eye(3), np.eye(3)) == 0.0
    quarter_turn = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float)
    assert np.isclose(rotation_error_degrees(np.eye(3), quarter_turn), 90.0)


def test_target_validation_reports_unreachable_target():
    cell = FakeCell()

    def fail_solve(position, seed=None, enforce_branch=False):
        raise RuntimeError("unreachable in offline fixture")

    cell.solve = fail_solve
    try:
        cell.validate_targets()
    except RuntimeError as exc:
        assert "home" in str(exc) and "unreachable in offline fixture" in str(exc)
    else:
        raise AssertionError("unreachable configured targets were accepted")


def test_target_prevalidation_allows_initial_home_solution_then_checks_continuity():
    cell = FakeCell()
    calls = []

    def candidate_solution(position, seed=None, enforce_branch=False):
        calls.append((np.asarray(seed).copy(), enforce_branch))
        if enforce_branch:
            raise RuntimeError("no continuous IK candidate for following target")
        return np.asarray(seed, float) + np.array([1.0, 0, 0, 0, 0, 0])

    cell.solve = candidate_solution
    try:
        cell.validate_targets()
    except RuntimeError as exc:
        assert "bounded home move and continuous sampled IK branches thereafter" in str(exc)
        assert "source_approach: no continuous IK candidate" in str(exc)
    else:
        raise AssertionError("prevalidation accepted a discontinuous later target")

    assert len(calls) == 2 * len(cell.task_cfg["candidate_tool_yaws_degrees"])
    assert all(not calls[index][1] for index in range(0, len(calls), 2))
    assert all(calls[index][1] for index in range(1, len(calls), 2))
    assert not hasattr(cell, "validated_target_joints")


def test_target_prevalidation_retains_large_home_solution_for_bounded_joint_move():
    cell = FakeCell()
    calls = []

    def adjacent_solution(position, seed=None, enforce_branch=False):
        calls.append((np.asarray(position).copy(), enforce_branch))
        delta = 1.0 if len(calls) == 1 else 0.01
        return np.asarray(seed, float) + np.array([delta, 0, 0, 0, 0, 0])

    cell.solve = adjacent_solution
    validated = cell.validate_targets()
    branch_limit = cell.task_cfg["maximum_ik_branch_jump"]
    assert np.max(np.abs(validated["home"] - cell.q)) > branch_limit
    validation_call_count = len(calls)
    motion_goals = []
    cell.move_joints = lambda q_goal, diagnostic_label=None: motion_goals.append(
        (np.asarray(q_goal).copy(), diagnostic_label)
    )
    cell.settle = lambda _position: {"position_error_m": 0.0}

    Cell.move_to_validated_joint_target(cell, "home")

    assert calls[0][1] is False
    assert all(enforce_branch for _position, enforce_branch in calls[1:])
    assert np.isclose(np.max(np.abs(validated["home"] - np.zeros(6))), 1.0)
    assert np.allclose(motion_goals[0][0], validated["home"])
    assert motion_goals[0][1] == "home validated joint-space path"
    assert len(calls) == validation_call_count


def test_cell_solver_applies_branch_limit_only_to_continuous_ik():
    class Solver:
        def __init__(self):
            self.max_branch_jumps = []

        def solve(self, _position, _rotation, _seed, min_z, max_branch_jump):
            self.max_branch_jumps.append((min_z, max_branch_jump))
            return np.zeros(6)

    cell = Cell.__new__(Cell)
    cell.arm = Solver()
    cell.q = np.zeros(6)
    cell.tool_down = np.eye(3)
    cell.table_z = 0.775
    cell.task_cfg = {
        "minimum_table_clearance": 0.05,
        "maximum_ik_branch_jump": 0.5,
    }

    cell.solve([0.0, 0.15, 1.07], seed=np.zeros(6), enforce_branch=False)
    cell.solve([0.0, 0.15, 1.07], seed=np.zeros(6), enforce_branch=True)

    assert [limit for _min_z, limit in cell.arm.max_branch_jumps] == [None, 0.5]
    assert all(
        np.isclose(min_z, 0.825) for min_z, _limit in cell.arm.max_branch_jumps
    )


def test_cartesian_path_sampling_allows_large_total_move_with_small_branch_steps():
    cell = FakeCell()
    calls = []
    sample_count = 10
    per_sample = 0.06

    def sampled_solution(position, seed=None, enforce_branch=False):
        calls.append((np.asarray(position).copy(), enforce_branch))
        assert enforce_branch
        return np.asarray(seed, float) + np.array([per_sample, 0, 0, 0, 0, 0])

    cell.solve = sampled_solution
    solutions = cell.solve_cartesian_path(
        np.zeros(3), np.array([0.1, 0, 0]), seed=np.zeros(6),
        spacing=0.01, label="focused continuity test",
    )

    assert len(solutions) == sample_count
    assert len(calls) == sample_count
    assert np.isclose(solutions[-1][0], sample_count * per_sample)
    assert solutions[-1][0] > cell.task_cfg["maximum_ik_branch_jump"]
    deltas = np.diff(np.vstack([np.zeros(6), solutions]), axis=0)
    assert np.max(np.abs(deltas)) <= cell.task_cfg["maximum_ik_branch_jump"]


def test_cleanup_stops_simulation_after_partial_start():
    class Simulation:
        state = 17  # Running, despite start() potentially having raised to the client.
        stopped = False

        def stop(self):
            self.stopped = True
            self.state = 0

    simulation = Simulation()
    sim = type("Sim", (), {"scene": type("Scene", (), {"simulation": simulation})()})()
    stop_if_running(sim)

    assert simulation.stopped
    assert simulation.state == 0


def test_cleanup_leaves_stopped_simulation_alone():
    class Simulation:
        state = 0

        def stop(self):
            raise AssertionError("stop should not be called for a stopped simulation")

    sim = type("Sim", (), {"scene": type("Scene", (), {"simulation": Simulation()})()})()
    stop_if_running(sim)


def test_task_aborts_when_simulation_stops_during_step():
    class Simulation:
        state = 17

    simulation = Simulation()

    class Scene:
        handle = 1

        def __init__(self, simulation):
            self.simulation = simulation

        def _call(self, *args):
            pass

    class SteppingSelf:
        def step(self):
            simulation.state = 0

    cell = Cell.__new__(Cell)
    cell.scene = Scene(simulation)
    cell.sim = type("Sim", (), {"self": SteppingSelf()})()
    cell.jaw = type("Jaw", (), {"joint": type("Joint", (), {"position": 0.0})()})()
    cell.jaw_target = 0.0
    cell.task_cfg = configuration_module.load_configuration()["task"]["task"]
    cell.step_index = 0

    try:
        cell.step()
    except RuntimeError as exc:
        assert "stopped during task execution" in str(exc)
    else:
        raise AssertionError("task continued after CoppeliaSim stopped")


def test_runtime_failure_classification_distinguishes_remote_and_sim_errors():
    assert pick_and_place.classify_runtime_failure(TimeoutError("request timed out")) == (
        "ZMQ/Remote API timeout"
    )
    assert pick_and_place.classify_runtime_failure(
        RuntimeError("Lua script error")
    ) == "CoppeliaSim Lua/script error"
    assert pick_and_place.classify_runtime_failure(
        RuntimeError("CoppeliaSim stopped during task execution."), 0
    ) == "CoppeliaSim already stopped"
    assert "possible blocked/disconnected call" in pick_and_place.classify_runtime_failure(
        RuntimeError("Remote API connection closed")
    )


def test_kinematic_probe_step_logs_joint_pose_tcp_and_collision_state():
    cell = Cell.__new__(Cell)
    cell.q = np.zeros(6)
    cell.bounds = np.column_stack(([-1.0] * 6, [1.0] * 6))
    cell.task_cfg = {
        "joint_speed": 1.0,
        "minimum_joint_move_duration": 0.1,
    }
    cell.robot_cfg = {
        "maximum_joint_velocity_rad_s": [1.0] * 6,
        "maximum_joint_acceleration_rad_s2": [10.0] * 6,
    }
    cell.scene = type(
        "Scene", (), {"simulation": type("Simulation", (), {"timeStep": 0.1})()}
    )()
    cell.arm = type(
        "Arm",
        (),
        {"chain": lambda self, q: (np.asarray(q[:3], float), None)},
    )()
    cell.tcp = Fake([0, 0, 0, 0, 0, 0, 1])
    commanded = []
    cell.command = lambda q: commanded.append(np.asarray(q, float).copy())
    cell.measured_joint_positions = lambda: commanded[-1].copy()
    cell.step = lambda: None
    cell._last_collision_result = {"status": "checked", "collisions": [], "query_count": 4}
    output = StringIO()
    goal = np.array([0.01, 0, 0, 0, 0, 0])

    with redirect_stdout(output):
        Cell.move_joints(cell, goal, diagnostic_label="kinematic probe")

    diagnostics = output.getvalue()
    assert "kinematic probe step 1/1" in diagnostics
    assert "q_seed=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]" in diagnostics
    assert "q_goal=[0.01, 0.0, 0.0, 0.0, 0.0, 0.0]" in diagnostics
    assert "tracking_error_rad=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]" in diagnostics
    assert "predicted_TCP_commanded_m" in diagnostics
    assert "measured_TCP_m" in diagnostics
    assert "collision_result={'status': 'checked'" in diagnostics


def test_main_cleans_up_after_external_simulation_stop():
    class Simulation:
        state = 0
        stop_calls = 0

        def start(self):
            self.state = 17

        def stop(self):
            self.stop_calls += 1
            self.state = 0

    simulation = Simulation()
    sim = types.ModuleType("sim")
    sim.__path__ = []
    sim.scene = type("Scene", (), {"simulation": simulation})()
    sim.app = type("App", (), {"loadScene": lambda self, path: None, "version": "test-sim"})()
    sim.self = type(
        "Self",
        (),
        {"setStepping": lambda self, enabled: None, "step": lambda self: None},
    )()
    sim.Object = type("Object", (), {})

    clients = []

    class Remote:
        def __init__(self, **kwargs):
            self.cleaned = False
            clients.append(self)

        def call(self, *args):
            pass

        def cleanup(self):
            self.cleaned = True

    remote_module = types.ModuleType("sim.zmqremoteapi")
    remote_module.ZMQRemoteAPI = Remote

    class StoppingCell:
        def __init__(self, sim, configuration=None):
            self.q = []
            self.required_object_paths = REQUIRED_OBJECT_PATHS
            config = configuration_module.load_configuration()
            self.robot_cfg = config["robot"]["robot"]
            self.tube_cfg = config["tube"]["test_tube"]
            self.dest = np.asarray(config["workspace"]["racks"]["destination"]["position"], float)
            source = config["workspace"]["racks"]["source"]["position"]
            tube_length = self.tube_cfg["length"]
            self.tube = Fake([
                source[0], source[1], source[2] + tube_length / 2, 0, 0, 0, 1,
            ])
            self.collision_observations = []
            self.current_task_stage = "task_setup"
            self.task_state = TaskStateMachine()

        def bind(self):
            pass

        def disable_script(self, path):
            pass

        def configure_contact_geometry(self):
            pass

        def build_arm(self):
            self.frame_report = {
                "base_position_error_m": 0.0,
                "tool_tip_offset_from_flange_m": np.zeros(3),
            }

        def validate_targets(self):
            self.validated_tool_yaw_degrees = 0.0

        def report_robot_binding(self):
            pass

        def validate_startup_control_configuration(self):
            pass

        def initialize_runtime_motion(self):
            pass

        def command(self, joints):
            pass

        def run(self):
            simulation.state = 0
            raise RuntimeError("CoppeliaSim stopped during task execution.")

    output = StringIO()
    error_output = StringIO()
    with tempfile.TemporaryDirectory() as directory:
        with patch.dict(sys.modules, {"sim": sim, "sim.zmqremoteapi": remote_module}):
            with patch.object(pick_and_place, "Cell", StoppingCell):
                with patch.object(
                    pick_and_place, "TrialRecorder",
                    side_effect=lambda record, *_args: TrialRecorder(record, directory),
                ):
                    try:
                        with redirect_stdout(output):
                            with redirect_stderr(error_output):
                                exit_code = pick_and_place.main([])
                    except RuntimeError as exc:
                        raise AssertionError(f"main raised instead of reporting trial failure: {exc}")

        records = list(Path(directory).glob("trial-*.json"))
        assert len(records) == 1
        failed_trial = json.loads(records[0].read_text(encoding="utf-8"))
        assert failed_trial["outcome"] == "failed"
        assert failed_trial["failure_stage"] == "task_run"
        assert "stopped during task execution" in failed_trial["failure_message"]
        assert failed_trial["safety_stop"] is True
        assert failed_trial["identifiers"]["scene"]
        assert np.allclose(
            failed_trial["measurement"]["final_tube_pose_xyzw"],
            [-0.2, 0.15, 0.825, 0, 0, 0, 1],
        )

    assert exit_code == 1
    assert simulation.state == 0
    assert simulation.stop_calls == 0
    assert len(clients) == 1 and clients[0].cleaned
    report = output.getvalue()
    assert "Remote API endpoint: 127.0.0.1:24020" in report
    assert "Simulation state raw value: 0" in report
    assert "[cleanup] ZMQRemoteAPI.cleanup returned" in report
    assert "Scene: LabForge" in report
    assert "Required scene paths resolved:" in report
    assert "[cleanup] simulation was not started by this run" in report
    assert "[cleanup] ZMQRemoteAPI.cleanup returned" in report
    assert "failure_stage=task_run" in report
    assert "CoppeliaSim stopped during task execution." in report
    assert not error_output.getvalue()


def test_home_only_mode_starts_moves_home_and_stops_without_running_task():
    events = []

    class Simulation:
        state = 0

        def start(self):
            events.append("start")
            self.state = 17

        def stop(self):
            events.append("stop")
            self.state = 0

    simulation = Simulation()
    sim = types.ModuleType("sim")
    sim.__path__ = []
    sim.scene = type("Scene", (), {"simulation": simulation})()
    sim.app = type("App", (), {"loadScene": lambda self, path: events.append("load")})()
    sim.self = type(
        "Self", (), {
            "setStepping": lambda self, value: events.append(("stepping", value)),
            "step": lambda self: events.append("step"),
        },
    )()
    sim.Object = type("Object", (), {})

    class Remote:
        def __init__(self, **kwargs):
            pass

        def call(self, *args):
            pass

        def cleanup(self):
            events.append("cleanup")

    remote_module = types.ModuleType("sim.zmqremoteapi")
    remote_module.ZMQRemoteAPI = Remote

    class HomeCell:
        def __init__(self, sim, configuration=None):
            self.q = np.zeros(6)
            self.required_object_paths = REQUIRED_OBJECT_PATHS
            self.robot_cfg = configuration_module.load_configuration()["robot"]["robot"]
            self.validated_targets = {"home": np.array([0.0, 0.0, 1.0])}

        def bind(self):
            events.append("bind")

        def build_arm(self):
            self.frame_report = {
                "base_position_error_m": 0.0,
                "tool_tip_offset_from_flange_m": np.zeros(3),
            }

        def validate_targets(self):
            self.validated_tool_yaw_degrees = 0.0

        def report_robot_binding(self):
            events.append("report-robot-binding")

        def validate_startup_control_configuration(self):
            events.append("validate-control")

        def initialize_runtime_motion(self):
            events.append("initialize-runtime-motion")

        def command(self, joints):
            events.append("hold-current")

        def move_to(self, label, position):
            events.append(("move", label, np.asarray(position).tolist()))
            return {"position_error_m": 0.0002, "orientation_error_degrees": 0.1}

        def move_to_validated_joint_target(self, label):
            events.append(("validated-joint-move", label))
            return {"position_error_m": 0.0002, "orientation_error_degrees": 0.1}

    with patch.dict(sys.modules, {"sim": sim, "sim.zmqremoteapi": remote_module}):
        with patch.object(pick_and_place, "Cell", HomeCell):
            result = pick_and_place.main(["--home-only"])

    assert result == 0
    assert events.index("initialize-runtime-motion") < next(
        i for i, event in enumerate(events)
        if isinstance(event, tuple) and event[0] == "validated-joint-move"
    )
    assert [event for event in events if isinstance(event, tuple)
            and event[0] == "validated-joint-move"] == [
        ("validated-joint-move", "home"),
    ]
    assert events.count("start") == 1 and events.count("stop") == 1
    assert "cleanup" in events


def run_tests():
    tests = (
        test_task_stops_when_bilateral_contact_is_missing,
        test_task_code_has_no_parenting_or_tube_pose_shortcut,
        test_contact_grasp_requires_dynamic_respondable_bilateral_evidence,
        test_grasp_verification_rejects_sliding_tube_with_contacts_present,
        test_grasp_verification_accepts_stable_pose_with_one_mm_drift,
        test_grasp_pose_rotation_limit_is_five_degrees,
        test_gripper_closure_stops_at_contact_and_fails_at_step_limit,
        test_rg2_signal_mapping_keeps_embedded_script_as_joint_writer,
        test_release_requires_contacts_to_end_without_parenting,
        test_contact_reader_uses_dynamics_pairs_and_fails_closed,
        test_contact_geometry_configuration_enables_dynamic_contact_surfaces,
        test_empty_tool_path_check_keeps_gripper_and_tube_stationary,
        test_verbose_motion_diagnostics_print_for_one_fake_move,
        test_verbose_motion_off_has_no_diagnostic_lines,
        test_preflight_resolves_required_scene_objects,
        test_preflight_reports_missing_scene_objects,
        test_preflight_surfaces_unexpected_api_errors,
        test_preflight_rejects_duplicate_robot_or_gripper_roots,
        test_preflight_rejects_duplicate_required_joint_path,
        test_scene_alias_enumeration_surfaces_api_errors,
        test_scene_alias_enumeration_walks_object_tree,
        test_build_rejects_existing_workcell_objects_before_modifying_scene,
        test_cli_modes_are_mutually_exclusive,
        test_configuration_loads_all_project_files,
        test_configured_home_target_matches_workspace_home,
        test_configured_home_target_does_not_rederive_from_rack_or_offsets,
        test_configuration_rejects_attachment_grasp_model,
        test_configuration_rejects_missing_required_scene_path,
        test_configuration_rejects_wrong_units_and_types,
        test_configuration_rejects_nonfinite_and_nonpositive_dimensions,
        test_configuration_rejects_invalid_or_duplicate_scene_contract_paths,
        test_trial_error_calculations_use_metres_and_degrees,
        test_trial_schema_and_ids_are_unique_and_keep_stage_durations,
        test_reset_pose_verification_and_trial_series_isolation,
        test_trial_success_accepts_exact_boundary_and_rejects_outside_tolerance,
        test_trial_success_rejects_missing_metrics_and_unapproved_tolerance,
        test_collision_trial_cannot_be_successful,
        test_failed_and_aborted_records_preserve_partial_data_on_disk,
        test_trial_recorder_times_stages_and_saves_unscored_completion,
        test_file_hashes_are_stable_and_distinguish_changed_inputs,
        test_saved_trial_loader_validates_records_and_identity,
        test_trial_aggregate_counts_exactly_27_of_30_but_collision_blocks_gate,
        test_trial_aggregate_passes_27_of_30_only_without_collisions,
        test_fake_three_trial_batch_injects_one_failure_and_aggregates_two_successes,
        test_offline_failure_modes_finalize_and_leave_fake_simulator_stopped,
        test_incomplete_trial_identifiers_block_repeatability_gate,
        test_empty_trial_aggregate_does_not_pass_gate,
        test_motion_uses_configured_joint_speed,
        test_task_state_machine_accepts_sequence_and_rejects_illegal_transition,
        test_failed_task_does_not_run_later_stages,
        test_collision_detected_and_query_failure_stop_motion,
        test_non_adjacent_ur5_link_collision_raises,
        test_ur5_rg2_inter_model_collision_raises,
        test_finger_tube_contact_is_allowed_in_grasp_state,
        test_finger_tube_contact_in_home_state_raises,
        test_ur5_base_table_mounting_pair_is_whitelisted,
        test_runtime_startup_holds_measured_nonzero_joint_pose_not_stale_cache,
        test_runtime_startup_joint_hold_fails_on_stability_timeout,
        test_collision_whitelist_allows_only_exact_grasp_contact_pairs,
        test_motion_rejects_joint_limit_and_ik_branch_jump,
        test_move_to_rejects_ik_branch_jump_from_far_home_seed,
        test_move_to_accepts_adjacent_ik_solution,
        test_each_stepping_loop_aborts_when_step_raises,
        test_robot_joint_snapshot_accepts_audit_match,
        test_robot_joint_snapshot_rejects_reordered_paths_and_wrong_types,
        test_robot_joint_snapshot_rejects_runtime_limit_and_position_mismatch,
        test_arm_rejects_invalid_kinematic_shapes_and_frames,
        test_rotation_error_reports_known_orientation_difference,
        test_target_validation_reports_unreachable_target,
        test_cleanup_stops_simulation_after_partial_start,
        test_cleanup_leaves_stopped_simulation_alone,
        test_task_aborts_when_simulation_stops_during_step,
        test_runtime_failure_classification_distinguishes_remote_and_sim_errors,
        test_kinematic_probe_step_logs_joint_pose_tcp_and_collision_state,
        test_main_cleans_up_after_external_simulation_stop,
        test_home_only_mode_starts_moves_home_and_stops_without_running_task,
    )
    for test in tests:
        test()
        print(f"PASS {test.__name__}")


def test_finger_tube_contact_is_expected_during_release_but_not_retreat():
    from types import SimpleNamespace
    from src.pick_and_place import Cell, TaskState
    fake = SimpleNamespace(
        objects={"test_tube": "/TestTube", "gripper_root": "/RG2"},
        task_state=SimpleNamespace(state=TaskState.RELEASE),
        expected_contact_pairs={frozenset((1, 2))},
    )
    args = ("/RG2", "/TestTube", [1, 2])
    assert Cell.is_expected_grasp_contact(fake, *args)
    fake.task_state.state = TaskState.RETREAT
    assert not Cell.is_expected_grasp_contact(fake, *args)


def _fake_joint_control_object(values, info_names=None):
    if info_names is None:
        info_names = set(values)
    infos = {
        name: {"flags": {"readable": True, "writable": name in {
            "mode", "dynamics.ctrlMode", "targetPosition", "dynamics.targetForce",
        }}}
        for name in info_names
    }

    class JointObject:
        handle = 24

        def getProperties(self, options):
            assert options == {"skipLarge": True}
            return dict(values)

        def getPropertiesInfos(self, options):
            assert options == {"noError": True}
            return dict(infos)

    return JointObject()


def test_joint_control_diagnostics_preserve_unavailable_as_unavailable():
    values = {
        "mode": 5,
        "dynamics.ctrlMode": 8,
        "targetPosition": 0.25,
        "targetVelocity": 0.0,
        "dynamics.targetForce": 200.0,
        "joint.position": 0.24,
        "velocity": 0.01,
        "dynamics.force": 12.0,
        "dynamics.averageForce": 11.0,
    }
    joint = _fake_joint_control_object(values)
    row = collect_joint_control_diagnostics(["/UR5/joint"], [joint])[0]

    assert row["path"] == "/UR5/joint"
    assert row["handle"] == 24
    assert row["mode"]["value"] == 5
    assert row["dynamics_ctrl_mode"]["value"] == 8
    assert row["target_position"]["value"] == 0.25
    assert row["measured_position"]["value"] == 0.24
    assert row["measured_velocity"]["value"] == 0.01
    assert row["target_force_or_torque"]["value"] == 200.0
    for name in ("motorEnabled", "controlLoop", "maxForceOrTorque", "targetTorque"):
        record = row["properties"][name]
        assert record["available"] is False
        assert record["readable"] is None
        assert record["value"] == "unavailable"

    assert validate_joint_control_diagnostics(
        [row], dynamic_mode=5, position_mode=8
    ) == []


def test_joint_control_preflight_names_unverifiable_required_property():
    values = {
        "mode": 5,
        "dynamics.ctrlMode": 8,
        "targetPosition": 0.0,
        "joint.position": 0.0,
        "velocity": 0.0,
    }
    joint = _fake_joint_control_object(values)
    row = collect_joint_control_diagnostics(["/UR5/joint"], [joint])[0]

    errors = validate_joint_control_diagnostics(
        [row], dynamic_mode=5, position_mode=8
    )
    assert any("dynamics.targetForce is unavailable" in error for error in errors)
    assert any("targetForce" in error for error in errors)


def test_joint_control_preflight_rejects_wrong_mode_and_zero_force():
    values = {
        "mode": 0,
        "dynamics.ctrlMode": 8,
        "targetPosition": 0.0,
        "dynamics.targetForce": 0.0,
        "joint.position": 0.0,
        "velocity": 0.0,
    }
    joint = _fake_joint_control_object(values)
    row = collect_joint_control_diagnostics(["/UR5/joint"], [joint])[0]

    errors = validate_joint_control_diagnostics(
        [row], dynamic_mode=5, position_mode=8
    )
    assert any("joint mode must be dynamic" in error for error in errors)
    assert any("dynamics.targetForce must be finite and positive" in error for error in errors)


def test_ur5_script_preflight_does_not_change_enabled_state():
    class ScriptObject:
        def __init__(self, enabled):
            self.enabled = enabled

        def getProperties(self, options):
            assert options == {"skipLarge": True}
            return {"enabled": self.enabled}

    enabled_script = ScriptObject(True)
    errors = validate_robot_script_quiescent("/UR5/Script", enabled_script)
    assert errors and "source/role is not present" in errors[0]
    assert enabled_script.enabled is True
    assert validate_robot_script_quiescent("/UR5/Script", ScriptObject(False)) == []


def test_robot_model_resolver_prefers_separate_project_copy():
    root = Path("E:/LabForge-test-root")
    result = resolve_robot_model_path(
        {
            "project_relative_path": "simulation/models/robots/UR5_LabForge.ttm",
            "install_root_env": "COPPELIASIM_ROOT",
            "default_install_root": "C:/CoppeliaSim",
            "relative_path": "models/robots/non-mobile/UR5.ttm",
        },
        project_root=root,
        environ={"COPPELIASIM_ROOT": "C:/Installed-Simulator"},
    )
    assert result == (root / "simulation/models/robots/UR5_LabForge.ttm").resolve()


def test_robot_model_resolver_rejects_project_path_escape():
    try:
        resolve_robot_model_path(
            {
                "project_relative_path": "../outside/UR5.ttm",
                "install_root_env": "COPPELIASIM_ROOT",
                "default_install_root": "C:/CoppeliaSim",
                "relative_path": "models/robots/non-mobile/UR5.ttm",
            },
            project_root=Path("E:/LabForge-test-root"),
            environ={},
        )
    except ValueError as exc:
        assert "stay inside" in str(exc)
    else:
        raise AssertionError("project model path escape was accepted")


def test_robot_model_path_validation_rejects_missing_or_stale_asset():
    with tempfile.TemporaryDirectory() as directory:
        stale_path = Path(directory) / "simulation/models/robots/UR5_LabForge.ttm"
        try:
            require_model_file(stale_path)
        except RuntimeError as exc:
            assert "Model not found" in str(exc)
            assert str(stale_path.resolve()) in str(exc)
        else:
            raise AssertionError("missing configured project model path was accepted")


def test_disc_sets_collidable_when_respondable():
    created = []

    class Dynamics:
        dynamic = False
        respondable = False
        mass = 0.0

    class Shape:
        def __init__(self):
            self.collidable = False
            self.dynamics = Dynamics()
            self.pose = None

        def setPose(self, pose):
            self.pose = pose

    class Scene:
        def createObject(self, spec):
            shape = Shape()
            created.append((spec, shape))
            return shape

    cell = Cell.__new__(Cell)
    cell.scene = Scene()

    table = cell.disc("Table", 0.55, 0.02, [0.0, 0.0, 0.76], dynamic=False, respondable=True)
    assert table.dynamics.dynamic is False
    assert table.dynamics.respondable is True
    assert table.collidable is True


def test_contact_geometry_configuration_enables_static_support_surfaces():
    class Dynamics:
        def __init__(self, dynamic=False):
            self.dynamic = dynamic
            self.respondable = False
            self.mass = 1.0

    def make_shape(dynamic=False):
        return type("Shape", (), {"collidable": False, "dynamics": Dynamics(dynamic)})()

    cell = Cell.__new__(Cell)
    cell.tube = make_shape(False)
    cell.left_finger = make_shape(False)
    cell.right_finger = make_shape(False)
    cell.table = make_shape(False)
    cell.source_fixture = make_shape(False)
    cell.destination_fixture = make_shape(False)
    cell.tube_cfg = {"mass": 0.010}

    cell.configure_contact_geometry()

    assert cell.tube.dynamics.dynamic and cell.tube.dynamics.respondable
    assert cell.left_finger.collidable and cell.left_finger.dynamics.respondable
    assert cell.right_finger.collidable and cell.right_finger.dynamics.respondable
    for support in (cell.table, cell.source_fixture, cell.destination_fixture):
        assert support.collidable is True
        assert support.dynamics.respondable is True
        assert support.dynamics.dynamic is False


def test_start_simulation_rejects_free_running_startup_time():
    def make_sim(startup_time):
        class Simulation:
            state = 0
            timeStep = 0.05
            time = 0.0

            def start(self):
                self.state = 17
                self.time = startup_time

        return type("Sim", (), {"scene": type("Scene", (), {"simulation": Simulation()})()})()

    pick_and_place.start_simulation(make_sim(0.0))
    pick_and_place.start_simulation(make_sim(0.05))
    try:
        pick_and_place.start_simulation(make_sim(0.6))
    except RuntimeError as exc:
        assert "already advanced before the first client step" in str(exc)
        assert "0.600000s" in str(exc)
    else:
        raise AssertionError("start_simulation accepted free-running startup time")


def test_step_rejects_multi_step_sim_dt_and_between_step_drift():
    def make_cell(step_dt, collision_dt):
        simulation = type("Simulation", (), {"state": 17, "timeStep": 0.05, "time": 0.0})()

        class Scene:
            handle = 1

            def _call(self, *args):
                pass

        class Stepping:
            def step(self):
                simulation.time += step_dt

        cell = Cell.__new__(Cell)
        cell.scene = Scene()
        cell.scene.simulation = simulation
        cell.sim = type("Sim", (), {"self": Stepping()})()
        cell.jaw = type("Jaw", (), {"joint": type("Joint", (), {"position": 0.0})()})()
        cell.jaw_target = 0.0
        cell.task_cfg = {
            "jaw_open_signal": "signal.RG2_open",
            "jaw_open_position": 0.0,
            "jaw_hold_position": -0.031,
            "jaw_settle_tolerance": 0.004,
        }
        cell.task_state = TaskStateMachine()
        cell.step_index = 0
        cell.collision_observations = []

        def check_collisions():
            simulation.time += collision_dt
            return []

        cell.check_collisions = check_collisions
        return cell

    ok_cell = make_cell(0.05, 0.0)
    ok_cell.step()
    assert ok_cell.step_index == 1

    multi_step_cell = make_cell(2.60, 0.0)
    try:
        multi_step_cell.step()
    except RuntimeError as exc:
        assert "Stepping synchronization lost during step 1" in str(exc)
        assert "2.600000s" in str(exc)
    else:
        raise AssertionError("step accepted multi-step free-running sim_dt")

    drift_cell = make_cell(0.05, 0.10)
    try:
        drift_cell.step()
    except RuntimeError as exc:
        assert "Stepping synchronization lost between steps" in str(exc)
        assert "0.100000s" in str(exc)
    else:
        raise AssertionError("step accepted simulation drift during collision queries")


def test_rg2_signal_tracks_configured_open_and_close_targets():
    cell = Cell.__new__(Cell)
    cell.task_cfg = {
        "jaw_open_position": 0.0,
        "jaw_hold_position": -0.031,
    }
    cell.jaw_target = 0.0
    assert cell._rg2_signal_for_target() == 1
    cell.jaw_target = -0.031
    assert cell._rg2_signal_for_target() == 0

    cell.jaw_target = -0.02
    try:
        cell._rg2_signal_for_target()
    except RuntimeError as exc:
        assert "does not match the configured RG2 open or close target" in str(exc)
    else:
        raise AssertionError("RG2 accepted a jaw target with no defined signal")


def test_read_simulator_version_prefers_product_version():
    sim_v2 = type("Sim", (), {"app": type("App", (), {"productVersion": "4.11.0.2"})()})()
    assert pick_and_place._read_simulator_version(sim_v2) == "4.11.0.2"
    sim_legacy = type("Sim", (), {"app": type("App", (), {"version": "4.10.0"})()})()
    assert pick_and_place._read_simulator_version(sim_legacy) == "4.10.0"


def test_run_in_stepping_thread_registers_syscall_thread_and_propagates_result():
    events = []

    class Client:
        def __init__(self):
            self.cb = None

        def registerCallback(self, name, func, sys_call=False):
            events.append(("register", name, sys_call))
            self.cb = func

        def spinSome(self, timeout=None):
            events.append(("spin", timeout))
            self.cb()

    sim = type("Sim", (), {"self": type("Self", (), {
        "setStepping": lambda self, enabled: events.append(("setStepping", enabled))
    })()})()
    client = Client()

    result = pick_and_place.run_in_stepping_thread(
        client,
        sim,
        lambda: ("ok", pick_and_place._IN_STEPPING_THREAD),
    )
    assert result == ("ok", True)
    assert pick_and_place._IN_STEPPING_THREAD is False
    assert events == [
        ("setStepping", True),
        ("register", "sysCall_thread", True),
        ("spin", 1.0),
    ]

    try:
        pick_and_place.run_in_stepping_thread(
            Client(),
            sim,
            lambda: (_ for _ in ()).throw(RuntimeError("boom")),
        )
    except RuntimeError as exc:
        assert str(exc) == "boom"
    else:
        raise AssertionError("run_in_stepping_thread swallowed exception")
    assert pick_and_place._IN_STEPPING_THREAD is False


if __name__ == "__main__":
    run_tests()
