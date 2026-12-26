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


SCHEMA_VERSION = 2
SUPPORTED_SCHEMA_VERSIONS = {1, SCHEMA_VERSION}
OUTCOMES = {"running", "success", "unscored", "failed", "aborted"}
RESET_POSITION_TOLERANCE_M = 1e-6
RESET_ORIENTATION_TOLERANCE_DEGREES = 1e-3
PLACEMENT_NUMERIC_GUARD_M = 1e-12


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


def strictly_under_tolerance(value, tolerance):
    value = _finite_number(value, "measured tolerance value")
    tolerance = _finite_number(tolerance, "tolerance", positive=True)
    if value < 0:
        raise ValueError("measured tolerance value cannot be negative")
    return value < tolerance and not math.isclose(
        value, tolerance, rel_tol=0.0, abs_tol=PLACEMENT_NUMERIC_GUARD_M
    )


def orientation_error_degrees(expected_xyzw, measured_xyzw):
    expected = quat_to_matrix(_vector(expected_xyzw, 4, "expected quaternion"))
    measured = quat_to_matrix(_vector(measured_xyzw, 4, "measured quaternion"))
    return rotation_error_degrees(expected, measured)


def new_trial_record(*, code_id=None, config_id=None, scene_id=None, simulator_version=None,
                     translation_tolerance_m=None, orientation_tolerance_degrees=None,
                     reference_frame=None, reference_frame_approved=False,
                     translation_tolerance_approved=False, orientation_scored=False,
                     approval_source=None, batch_id=None, trial_index=None):
    now = datetime.now(timezone.utc).isoformat()
    if (batch_id is None) != (trial_index is None):
        raise ValueError("batch_id and trial_index must be supplied together")
    if batch_id is not None:
        if not isinstance(batch_id, str) or not batch_id.strip():
            raise ValueError("batch_id must be a non-empty string")
        if isinstance(trial_index, bool) or not isinstance(trial_index, int) or trial_index < 1:
            raise ValueError("trial_index must be a positive integer")
    return {
        "schema_version": SCHEMA_VERSION,
        "run_id": uuid.uuid4().hex,
        "batch_id": batch_id,
        "trial_index": trial_index,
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
            "placement_reference": reference_frame,
            "translation_tolerance_m": translation_tolerance_m,
            "orientation_tolerance_degrees": orientation_tolerance_degrees,
            "reference_frame_approved": bool(reference_frame_approved),
            "translation_tolerance_approved": bool(translation_tolerance_approved),
            "approval_source": approval_source,
            "orientation_scored": bool(orientation_scored),
        },
        "reset_verification": None,
        "safety_stop": False,
        "safety_stop_reason": None,
        "collision_events": [],
        "contact_observations": [],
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
    if (not isinstance(record, dict)
            or record.get("schema_version") not in SUPPORTED_SCHEMA_VERSIONS):
        raise ValueError(
            f"trial record schema_version must be one of {sorted(SUPPORTED_SCHEMA_VERSIONS)}"
        )
    schema_version = record["schema_version"]
    if not isinstance(record.get("run_id"), str) or not record["run_id"].strip():
        raise ValueError("trial record run_id is required")
    if schema_version >= 2:
        batch_id = record.get("batch_id")
        trial_index = record.get("trial_index")
        if (batch_id is None) != (trial_index is None):
            raise ValueError("trial record batch_id and trial_index must be supplied together")
        if batch_id is not None:
            if not isinstance(batch_id, str) or not batch_id.strip():
                raise ValueError("trial record batch_id must be a non-empty string")
            if isinstance(trial_index, bool) or not isinstance(trial_index, int) or trial_index < 1:
                raise ValueError("trial record trial_index must be a positive integer")
        if not isinstance(record.get("safety_stop"), bool):
            raise ValueError("trial record safety_stop must be a boolean")
        if record["safety_stop"] and (
            not isinstance(record.get("safety_stop_reason"), str)
            or not record["safety_stop_reason"].strip()
        ):
            raise ValueError("safety-stop trial requires a safety_stop_reason")
    if record.get("outcome") not in OUTCOMES:
        raise ValueError("trial record outcome is invalid")
    if not isinstance(record.get("collision_events"), list):
        raise ValueError("trial record collision_events must be a list")
    if any(not isinstance(event, dict) or not event for event in record["collision_events"]):
        raise ValueError("trial record collision events must be non-empty objects")
    contact_observations = record.get("contact_observations", [])
    if not isinstance(contact_observations, list) or any(
        not isinstance(observation, dict) or not observation
        for observation in contact_observations
    ):
        raise ValueError("trial record contact_observations must be a list of non-empty objects")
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
    reset_verification = record.get("reset_verification")
    if reset_verification is not None:
        if not isinstance(reset_verification, dict):
            raise ValueError("trial record reset_verification must be an object or null")
        if not isinstance(reset_verification.get("verified"), bool):
            raise ValueError("reset_verification.verified must be a boolean")
        if schema_version >= 2:
            expected_reset_pose = _vector(
                reset_verification.get("expected_tube_pose_xyzw"), 7,
                "reset expected tube pose",
            )
            observed_reset_pose = _vector(
                reset_verification.get("observed_tube_pose_xyzw"), 7,
                "reset observed tube pose",
            )
            reset_position = _finite_number(
                reset_verification.get("position_error_m"), "reset position error"
            )
            reset_orientation = _finite_number(
                reset_verification.get("orientation_error_degrees"),
                "reset orientation error",
            )
            reset_position_limit = _finite_number(
                reset_verification.get("position_tolerance_m"),
                "reset position tolerance",
                positive=True,
            )
            reset_orientation_limit = _finite_number(
                reset_verification.get("orientation_tolerance_degrees"),
                "reset orientation tolerance",
                positive=True,
            )
            calculated_position = translation_error_m(
                expected_reset_pose[:3], observed_reset_pose[:3]
            )
            calculated_orientation = orientation_error_degrees(
                expected_reset_pose[3:], observed_reset_pose[3:]
            )
            if not math.isclose(reset_position, calculated_position, rel_tol=0, abs_tol=1e-12):
                raise ValueError("recorded reset position error does not match the stored poses")
            if not math.isclose(
                reset_orientation, calculated_orientation, rel_tol=0, abs_tol=1e-9
            ):
                raise ValueError("recorded reset orientation error does not match the stored poses")
            expected_verified = (
                reset_position <= reset_position_limit
                and reset_orientation <= reset_orientation_limit
            )
            if reset_verification["verified"] != expected_verified:
                raise ValueError("reset_verification.verified does not match its stored measurements")

    if record["outcome"] == "success":
        required_ids = ("code", "config", "scene", "simulator_version")
        if any(not isinstance(identifiers.get(key), str) or not identifiers[key].strip()
               for key in required_ids):
            raise ValueError("successful trial requires code, config, scene, and simulator identifiers")
        if record.get("failure_stage") is not None or record.get("failure_message") is not None:
            raise ValueError("successful trial cannot contain a failure outcome")
        if record["collision_events"]:
            raise ValueError("trial with collision events cannot be successful")
        if record.get("safety_stop") is True:
            raise ValueError("trial with a safety stop cannot be successful")
        if not isinstance(measurement.get("reference_frame"), str) or not measurement["reference_frame"].strip():
            raise ValueError("successful trial requires an approved measurement reference frame")
        if (schema_version >= 2
                and acceptance.get("placement_reference") != measurement["reference_frame"]):
            raise ValueError("successful trial reference must match its acceptance metadata")
        if acceptance.get("reference_frame_approved") is not True:
            raise ValueError("successful trial requires owner approval of its measurement reference frame")
        if schema_version >= 2:
            if acceptance.get("translation_tolerance_approved") is not True:
                raise ValueError("successful trial requires approval of its translation tolerance")
            if not isinstance(acceptance.get("approval_source"), str) or not acceptance["approval_source"].strip():
                raise ValueError("successful trial requires acceptance approval metadata")
            if acceptance.get("orientation_scored") is not False:
                raise ValueError("orientation must remain unscored until an orientation limit is approved")
            if not isinstance(reset_verification, dict) or reset_verification.get("verified") is not True:
                raise ValueError("successful trial requires a verified deterministic reset pose")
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
        if (not strictly_under_tolerance(translation, translation_limit)
                if schema_version >= 2 else translation > translation_limit):
            raise ValueError("placement translation error must be under the accepted tolerance")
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

    def record_contact_observation(self, observation):
        if not isinstance(observation, dict) or not observation:
            raise ValueError("contact observation must be a non-empty mapping")
        self.record.setdefault("contact_observations", []).append(observation)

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
    batch_ids = {record.get("batch_id") for record in records}
    if len(batch_ids) > 1:
        raise ValueError("trial series contains mixed batch IDs or mixes batch and standalone records")
    trial_indexes = [
        record.get("trial_index") for record in records if record.get("trial_index") is not None
    ]
    if len(set(trial_indexes)) != len(trial_indexes):
        raise ValueError("trial series contains duplicate trial indexes")
    for field in ("code", "config", "scene", "simulator_version"):
        identifiers = {record["identifiers"].get(field) for record in records
                       if record["identifiers"].get(field) is not None}
        if len(identifiers) > 1:
            raise ValueError(f"trial series contains mixed {field} identifiers")
    return records


def load_trial_records(results_directory="results", *, batch_id=None):
    directory = Path(results_directory)
    if not directory.is_dir():
        return []
    if batch_id is not None and (not isinstance(batch_id, str) or not batch_id.strip()):
        raise ValueError("batch_id filter must be a non-empty string")
    records = []
    for path in sorted(directory.glob("trial-*.json")):
        try:
            with path.open("r", encoding="utf-8") as stream:
                record = json.load(stream)
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(f"could not load trial record {path}: {exc}") from exc
        if batch_id is not None and record.get("batch_id") != batch_id:
            continue
        try:
            validate_trial_record(record)
        except ValueError as exc:
            raise ValueError(f"invalid trial record {path}: {exc}") from exc
        if path.name != f"trial-{record['run_id']}.json":
            raise ValueError(f"trial filename does not match run_id: {path}")
        records.append(record)
    if batch_id is not None:
        records.sort(key=lambda record: record["trial_index"])
    return validate_trial_series(records)


def validate_trial_batch(records, *, expected_batch_id=None, expected_count=30):
    records = validate_trial_series(records)
    if len(records) != expected_count:
        raise ValueError(f"batch requires exactly {expected_count} records; found {len(records)}")
    batch_ids = {record.get("batch_id") for record in records}
    if len(batch_ids) != 1 or None in batch_ids:
        raise ValueError("batch records must all contain one batch ID")
    batch_id = next(iter(batch_ids))
    if expected_batch_id is not None and batch_id != expected_batch_id:
        raise ValueError("batch records do not match the requested batch ID")
    indexes = [record.get("trial_index") for record in records]
    required_indexes = list(range(1, expected_count + 1))
    if indexes != required_indexes:
        raise ValueError("batch trial indexes must be unique and ordered from 1 through the expected count")
    start_times = [datetime.fromisoformat(record["started_at_utc"]) for record in records]
    if any(not isinstance(record.get("finished_at_utc"), str) for record in records):
        raise ValueError("batch records must be finalized before execution order is verified")
    finish_times = [datetime.fromisoformat(record["finished_at_utc"]) for record in records]
    if any(current < previous for previous, current in zip(start_times, start_times[1:])):
        raise ValueError("batch start timestamps do not follow trial index order")
    if any(finished > next_started for finished, next_started in zip(finish_times, start_times[1:])):
        raise ValueError("batch trial time intervals overlap or are out of execution order")
    return records


def load_trial_batch(results_directory, batch_id, *, expected_count=30):
    records = load_trial_records(results_directory, batch_id=batch_id)
    return validate_trial_batch(
        records,
        expected_batch_id=batch_id,
        expected_count=expected_count,
    )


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
    batch_ids = {record.get("batch_id") for record in records}
    batch_id = next(iter(batch_ids)) if len(batch_ids) == 1 else None
    batch_identity_complete = (
        total == 30
        and batch_id is not None
        and all(isinstance(record.get("trial_index"), int) for record in records)
    )
    batch_ordered = False
    if batch_identity_complete:
        try:
            validate_trial_batch(records, expected_batch_id=batch_id, expected_count=30)
            batch_ordered = True
        except ValueError:
            batch_ordered = False
    reset_verified = all(
        isinstance(record.get("reset_verification"), dict)
        and record["reset_verification"].get("verified") is True
        for record in records
    )
    outcomes_complete = all(record["outcome"] in {"success", "failed"} for record in records)
    collision_trials = sum(bool(record["collision_events"]) for record in records)
    safety_stop_trials = sum(record.get("safety_stop") is True for record in records)
    return {
        "batch_id": batch_id,
        "trials": total,
        "successes": successes,
        "failures": sum(record["outcome"] == "failed" for record in records),
        "aborted": sum(record["outcome"] == "aborted" for record in records),
        "unscored": sum(record["outcome"] == "unscored" for record in records),
        "running": sum(record["outcome"] == "running" for record in records),
        "collision_trials": collision_trials,
        "safety_stop_trials": safety_stop_trials,
        "success_rate": (successes / total) if total else 0.0,
        "identifiers_complete": identifiers_complete,
        "identifiers_consistent": identifiers_consistent,
        "batch_identity_complete": batch_identity_complete,
        "batch_ordered": batch_ordered,
        "reset_verified": reset_verified,
        "outcomes_complete": outcomes_complete,
        "meets_27_of_30_gate": (
            total == 30 and successes >= 27
            and batch_identity_complete and batch_ordered
            and identifiers_consistent
            and reset_verified and outcomes_complete
            and collision_trials == 0 and safety_stop_trials == 0
        ),
    }
