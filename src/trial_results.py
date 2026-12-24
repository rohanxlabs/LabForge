"""Machine-readable per-trial records and conservative repeatability summaries."""

from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import time
import uuid

from .kinematics import quat_to_matrix, rotation_error_degrees


SCHEMA_VERSION = 1
OUTCOMES = {"running", "success", "unscored", "failed", "aborted"}


def _finite_number(value, label, *, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{label} must be a finite number")
    if positive and value <= 0:
        raise ValueError(f"{label} must be positive")
    return float(value)


def _vector(values, count, label):
    if not isinstance(values, (list, tuple)) or len(values) != count:
        raise ValueError(f"{label} must contain {count} values")
    result = [_finite_number(value, f"{label}[{index}]") for index, value in enumerate(values)]
    return result


def translation_error_m(expected_xyz, measured_xyz):
    expected = _vector(expected_xyz, 3, "expected position")
    measured = _vector(measured_xyz, 3, "measured position")
    return math.sqrt(sum((actual - target) ** 2 for target, actual in zip(expected, measured)))


def orientation_error_degrees(expected_xyzw, measured_xyzw):
    expected = quat_to_matrix(_vector(expected_xyzw, 4, "expected quaternion"))
    measured = quat_to_matrix(_vector(measured_xyzw, 4, "measured quaternion"))
    return rotation_error_degrees(expected, measured)


def new_trial_record(*, code_id=None, config_id=None, scene_id=None, simulator_version=None,
                     translation_tolerance_m=None, orientation_tolerance_degrees=None,
                     reference_frame=None, reference_frame_approved=False):
    now = datetime.now(timezone.utc).isoformat()
    return {
        "schema_version": SCHEMA_VERSION,
        "run_id": uuid.uuid4().hex,
        "started_at_utc": now,
        "finished_at_utc": None,
        "identifiers": {
            "code": code_id,
            "config": config_id,
            "scene": scene_id,
            "simulator_version": simulator_version,
        },
        "outcome": "running",
        "failure_stage": None,
        "failure_message": None,
        "total_duration_seconds": None,
        "stage_durations_seconds": {},
        "measurement": {
            "reference_frame": reference_frame,
            "start_tube_pose_xyzw": None,
            "expected_tube_pose_xyzw": None,
            "final_tube_pose_xyzw": None,
            "placement_translation_error_m": None,
            "placement_orientation_error_degrees": None,
        },
        "acceptance": {
            "translation_tolerance_m": translation_tolerance_m,
            "orientation_tolerance_degrees": orientation_tolerance_degrees,
            "reference_frame_approved": bool(reference_frame_approved),
        },
        "collision_events": [],
    }


def record_stage_duration(record, stage, duration_seconds):
    if not isinstance(stage, str) or not stage.strip():
        raise ValueError("stage must be a non-empty string")
    durations = record["stage_durations_seconds"]
    if stage in durations:
        raise ValueError(f"stage duration already recorded: {stage}")
    duration = _finite_number(duration_seconds, "stage duration", positive=False)
    if duration < 0:
        raise ValueError("stage duration cannot be negative")
    durations[stage] = duration


def record_tube_measurement(record, *, reference_frame, start_pose_xyzw,
                            expected_pose_xyzw, final_pose_xyzw):
    if not isinstance(reference_frame, str) or not reference_frame.strip():
        raise ValueError("measurement reference frame must be a non-empty string")
    start = _vector(start_pose_xyzw, 7, "start tube pose")
    expected = _vector(expected_pose_xyzw, 7, "expected tube pose")
    final = _vector(final_pose_xyzw, 7, "final tube pose")
    translation = translation_error_m(expected[:3], final[:3])
    orientation = orientation_error_degrees(expected[3:], final[3:])
    record["measurement"] = {
        "reference_frame": reference_frame,
        "start_tube_pose_xyzw": start,
        "expected_tube_pose_xyzw": expected,
        "final_tube_pose_xyzw": final,
        "placement_translation_error_m": translation,
        "placement_orientation_error_degrees": orientation,
    }


def verify_reset_start_pose(actual_pose_xyzw, expected_pose_xyzw, *,
                            position_tolerance_m, orientation_tolerance_degrees):
    actual = _vector(actual_pose_xyzw, 7, "actual reset pose")
    expected = _vector(expected_pose_xyzw, 7, "expected reset pose")
    position_limit = _finite_number(position_tolerance_m, "reset position tolerance", positive=True)
    orientation_limit = _finite_number(
        orientation_tolerance_degrees, "reset orientation tolerance", positive=True
    )
    position_error = translation_error_m(expected[:3], actual[:3])
    orientation_error = orientation_error_degrees(expected[3:], actual[3:])
    if position_error > position_limit:
        raise ValueError("trial start position does not match the configured reset pose")
    if orientation_error > orientation_limit:
        raise ValueError("trial start orientation does not match the configured reset pose")
    return {
        "position_error_m": position_error,
        "orientation_error_degrees": orientation_error,
    }


def record_collision_event(record, event):
    if not isinstance(event, dict) or not event:
        raise ValueError("collision event must be a non-empty mapping")
    record["collision_events"].append(dict(event))


def finalize_trial(record, outcome, *, total_duration_seconds, failure_stage=None,
                   failure_message=None):
    if outcome not in {"success", "unscored", "failed", "aborted"}:
        raise ValueError("final outcome must be success, unscored, failed, or aborted")
    candidate = dict(record)
    candidate["outcome"] = outcome
    candidate["finished_at_utc"] = datetime.now(timezone.utc).isoformat()
    candidate["total_duration_seconds"] = _finite_number(
        total_duration_seconds, "total duration", positive=False
    )
    if candidate["total_duration_seconds"] < 0:
        raise ValueError("total duration cannot be negative")
    candidate["failure_stage"] = failure_stage
    candidate["failure_message"] = failure_message
    validate_trial_record(candidate)
    record.update(candidate)
    return record


def validate_trial_record(record):
    if not isinstance(record, dict) or record.get("schema_version") != SCHEMA_VERSION:
        raise ValueError(f"trial record schema_version must be {SCHEMA_VERSION}")
    if not isinstance(record.get("run_id"), str) or not record["run_id"].strip():
        raise ValueError("trial record run_id is required")
    if record.get("outcome") not in OUTCOMES:
        raise ValueError("trial record outcome is invalid")
    if not isinstance(record.get("collision_events"), list):
        raise ValueError("trial record collision_events must be a list")
    if any(not isinstance(event, dict) or not event for event in record["collision_events"]):
        raise ValueError("trial record collision events must be non-empty objects")
    try:
        started_at = datetime.fromisoformat(record["started_at_utc"])
    except (TypeError, ValueError) as exc:
        raise ValueError("trial record started_at_utc must be an ISO timestamp") from exc
    if started_at.tzinfo is None or started_at.utcoffset() != timezone.utc.utcoffset(started_at):
        raise ValueError("trial record started_at_utc must be timezone-aware UTC")
    durations = record.get("stage_durations_seconds")
    if not isinstance(durations, dict):
        raise ValueError("trial record stage_durations_seconds must be an object")
    for stage, seconds in durations.items():
        if not isinstance(stage, str) or not stage.strip():
            raise ValueError("trial record stage names must be non-empty strings")
        if _finite_number(seconds, f"stage duration {stage}") < 0:
            raise ValueError(f"stage duration {stage} cannot be negative")
    if record["outcome"] in {"success", "unscored", "failed", "aborted"}:
        try:
            finished_at = datetime.fromisoformat(record["finished_at_utc"])
        except (TypeError, ValueError) as exc:
            raise ValueError("finalized trial requires an ISO finished_at_utc") from exc
        if finished_at.tzinfo is None or finished_at.utcoffset() != timezone.utc.utcoffset(finished_at):
            raise ValueError("trial record finished_at_utc must be timezone-aware UTC")
        if _finite_number(record.get("total_duration_seconds"), "total duration") < 0:
            raise ValueError("total duration cannot be negative")
    if record["outcome"] in {"failed", "aborted"}:
        if not isinstance(record.get("failure_stage"), str) or not record["failure_stage"].strip():
            raise ValueError("failed or aborted trial requires a failure_stage")
        if not isinstance(record.get("failure_message"), str) or not record["failure_message"].strip():
            raise ValueError("failed or aborted trial requires a failure_message")
    if record["outcome"] == "unscored":
        if not isinstance(record.get("failure_stage"), str) or not record["failure_stage"].strip():
            raise ValueError("unscored trial requires a failure_stage explaining the missing acceptance inputs")
        if not isinstance(record.get("failure_message"), str) or not record["failure_message"].strip():
            raise ValueError("unscored trial requires an explanation")
    measurement = record.get("measurement")
    acceptance = record.get("acceptance")
    identifiers = record.get("identifiers")
    if not isinstance(measurement, dict) or not isinstance(acceptance, dict):
        raise ValueError("trial record measurement and acceptance objects are required")
    if not isinstance(identifiers, dict):
        raise ValueError("trial record identifiers object is required")

    if record["outcome"] == "success":
        required_ids = ("code", "config", "scene", "simulator_version")
        if any(not isinstance(identifiers.get(key), str) or not identifiers[key].strip()
               for key in required_ids):
            raise ValueError("successful trial requires code, config, scene, and simulator identifiers")
        if record.get("failure_stage") is not None or record.get("failure_message") is not None:
            raise ValueError("successful trial cannot contain a failure outcome")
        if record["collision_events"]:
            raise ValueError("trial with collision events cannot be successful")
        if not isinstance(measurement.get("reference_frame"), str) or not measurement["reference_frame"].strip():
            raise ValueError("successful trial requires an approved measurement reference frame")
        if acceptance.get("reference_frame_approved") is not True:
            raise ValueError("successful trial requires owner approval of its measurement reference frame")
        poses = {}
        for name in ("start_tube_pose_xyzw", "expected_tube_pose_xyzw", "final_tube_pose_xyzw"):
            poses[name] = _vector(measurement.get(name), 7, name)
            quat_to_matrix(poses[name][3:])
        translation = _finite_number(
            measurement.get("placement_translation_error_m"), "placement translation error"
        )
        orientation = _finite_number(
            measurement.get("placement_orientation_error_degrees"), "placement orientation error"
        )
        translation_limit = _finite_number(
            acceptance.get("translation_tolerance_m"), "accepted translation tolerance", positive=True
        )
        if translation > translation_limit:
            raise ValueError("placement translation error exceeds the accepted tolerance")
        calculated_translation = translation_error_m(
            poses["expected_tube_pose_xyzw"][:3], poses["final_tube_pose_xyzw"][:3]
        )
        calculated_orientation = orientation_error_degrees(
            poses["expected_tube_pose_xyzw"][3:], poses["final_tube_pose_xyzw"][3:]
        )
        if not math.isclose(translation, calculated_translation, rel_tol=0, abs_tol=1e-12):
            raise ValueError("recorded placement translation error does not match the stored poses")
        if not math.isclose(orientation, calculated_orientation, rel_tol=0, abs_tol=1e-9):
            raise ValueError("recorded orientation error does not match the stored poses")
        orientation_limit = acceptance.get("orientation_tolerance_degrees")
        if orientation_limit is not None:
            orientation_limit = _finite_number(
                orientation_limit, "accepted orientation tolerance", positive=True
            )
            if orientation > orientation_limit:
                raise ValueError("placement orientation error exceeds the accepted tolerance")
    return True


def save_trial_record(record, results_directory="results"):
    validate_trial_record(record)
    directory = Path(results_directory)
    directory.mkdir(parents=True, exist_ok=True)
    target = directory / f"trial-{record['run_id']}.json"
    if target.exists():
        raise FileExistsError(f"trial record already exists: {target}")
    temporary = directory / f".{record['run_id']}-{uuid.uuid4().hex}.tmp"
    payload = json.dumps(record, indent=2, sort_keys=True, allow_nan=False) + "\n"
    with temporary.open("x", encoding="utf-8", newline="\n") as stream:
        stream.write(payload)
        stream.flush()
        os.fsync(stream.fileno())
    try:
        temporary.rename(target)
    except Exception:
        temporary.unlink(missing_ok=True)
        raise
    return target


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def sha256_paths(paths, root):
    root = Path(root).resolve()
    digest = hashlib.sha256()
    normalized = sorted((Path(path).resolve() for path in paths), key=lambda p: p.as_posix())
    if not normalized:
        raise ValueError("cannot identify an empty file set")
    for path in normalized:
        if not path.is_file() or not path.is_relative_to(root):
            raise ValueError(f"identified file must exist under {root}: {path}")
        relative = path.relative_to(root).as_posix().encode("utf-8")
        digest.update(len(relative).to_bytes(8, "big"))
        digest.update(relative)
        with path.open("rb") as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(block)
    return digest.hexdigest()


class TrialRecorder:
    """One-trial writer with stage timing and failure-preserving finalization."""

    def __init__(self, record, results_directory="results"):
        validate_trial_record(record)
        if record["outcome"] != "running":
            raise ValueError("TrialRecorder requires a running trial record")
        self.record = record
        self.results_directory = results_directory
        self._started = time.monotonic()
        self._stage = None
        self._stage_started = None
        self.path = None

    def begin_stage(self, stage):
        if self._stage is not None:
            raise RuntimeError(f"cannot start {stage}; stage {self._stage} is still active")
        if not isinstance(stage, str) or not stage.strip():
            raise ValueError("stage must be a non-empty string")
        self._stage = stage
        self._stage_started = time.monotonic()

    def end_stage(self):
        if self._stage is None:
            return
        duration = time.monotonic() - self._stage_started
        record_stage_duration(self.record, self._stage, duration)
        self._stage = None
        self._stage_started = None

    def record_measurement(self, **measurement):
        record_tube_measurement(self.record, **measurement)

    def record_collision(self, event):
        record_collision_event(self.record, event)

    def finish(self, outcome, *, failure_stage=None, failure_message=None):
        if self.path is not None:
            raise RuntimeError("trial was already finalized and saved")
        self.end_stage()
        finalize_trial(
            self.record, outcome,
            total_duration_seconds=time.monotonic() - self._started,
            failure_stage=failure_stage,
            failure_message=failure_message,
        )
        self.path = save_trial_record(self.record, self.results_directory)
        return self.path


def validate_trial_series(records):
    records = list(records)
    for record in records:
        validate_trial_record(record)
    run_ids = [record["run_id"] for record in records]
    if len(set(run_ids)) != len(run_ids):
        raise ValueError("trial series contains duplicate run IDs")
    for field in ("code", "config", "scene", "simulator_version"):
        identifiers = {record["identifiers"].get(field) for record in records
                       if record["identifiers"].get(field) is not None}
        if len(identifiers) > 1:
            raise ValueError(f"trial series contains mixed {field} identifiers")
    return records


def load_trial_records(results_directory="results"):
    directory = Path(results_directory)
    if not directory.is_dir():
        return []
    records = []
    for path in sorted(directory.glob("trial-*.json")):
        try:
            with path.open("r", encoding="utf-8") as stream:
                record = json.load(stream)
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(f"could not load trial record {path}: {exc}") from exc
        try:
            validate_trial_record(record)
        except ValueError as exc:
            raise ValueError(f"invalid trial record {path}: {exc}") from exc
        if path.name != f"trial-{record['run_id']}.json":
            raise ValueError(f"trial filename does not match run_id: {path}")
        records.append(record)
    return validate_trial_series(records)


def aggregate_trials(records):
    records = validate_trial_series(records)
    successes = sum(record["outcome"] == "success" for record in records)
    total = len(records)
    required_identifiers = ("code", "config", "scene", "simulator_version")
    identifiers_complete = all(
        isinstance(record["identifiers"].get(field), str)
        and bool(record["identifiers"][field].strip())
        for record in records for field in required_identifiers
    )
    identifiers_consistent = identifiers_complete and all(
        len({record["identifiers"][field] for record in records}) == 1
        for field in required_identifiers
    )
    return {
        "trials": total,
        "successes": successes,
        "failures": sum(record["outcome"] == "failed" for record in records),
        "aborted": sum(record["outcome"] == "aborted" for record in records),
        "unscored": sum(record["outcome"] == "unscored" for record in records),
        "running": sum(record["outcome"] == "running" for record in records),
        "collision_trials": sum(bool(record["collision_events"]) for record in records),
        "success_rate": (successes / total) if total else 0.0,
        "identifiers_complete": identifiers_complete,
        "identifiers_consistent": identifiers_consistent,
        "meets_27_of_30_gate": (
            total == 30 and successes >= 27
            and identifiers_consistent
            and all(record["outcome"] in {"success", "failed", "aborted"} for record in records)
            and not any(record["collision_events"] for record in records)
        ),
    }
