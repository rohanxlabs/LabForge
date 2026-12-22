"""Bounded RG2 supervisory controller using the supplied RG2 scene script.

Python owns motion sequencing and hard bounds. The original model script remains
the sole writer of openCloseJoint and centerJoint; this module only sets the
existing RG2_open direction signal and never sends competing joint commands.
"""

from __future__ import annotations

from statistics import mean, pstdev
from typing import Any

from .rg2_measurements import RG2MeasurementSystem, collision_pair_snapshot


LEFT_TOUCH_PATH = "/RG2/leftJoint/leftLink/leftJoint/leftLink/leftForceSensor/leftTouch"
RIGHT_TOUCH_PATH = "/RG2/rightJoint/rightLink/rightJoint/rightLink/rightForceSensor/rightTouch"
LEFT_LINK_PATH = "/RG2/leftJoint/leftLink/leftJoint/leftLink/leftLink1_visible"
RIGHT_LINK_PATH = "/RG2/rightJoint/rightLink/rightJoint/rightLink/rightLink1_visible"
TARGET_GAP_M = 0.016


class RG2ControllerError(RuntimeError):
    pass


class RG2BoundedController:
    def __init__(self, sim: Any, measurements: RG2MeasurementSystem, max_steps: int = 1200, cycles: int = 10):
        self.sim = sim
        self.measurements = measurements
        self.scene = sim.scene
        self.max_steps = max_steps
        self.cycles = cycles
        self.open_joint = measurements.open_joint
        self.base = self.scene.getObject("/RG2")
        self._base_pose = list(self.base.getPose())
        self._step_index = 0
        self.collision_log: list[dict[str, Any]] = []
        self.samples: list[dict[str, Any]] = []
        self.completed_cycle_summaries: list[dict[str, Any]] = []
        self.pre_run_sample: dict[str, Any] | None = None
        self.expected_collision_pairs = {
            frozenset((
                int(self.scene.getObject(LEFT_TOUCH_PATH).handle),
                int(self.scene.getObject(LEFT_LINK_PATH).handle),
            )),
            frozenset((
                int(self.scene.getObject(RIGHT_TOUCH_PATH).handle),
                int(self.scene.getObject(RIGHT_LINK_PATH).handle),
            )),
        }

    def _signal(self, opening: bool) -> None:
        self.scene._call(
            self.scene.handle,
            "setIntProperty",
            "signal.RG2_open",
            1 if opening else 0,
        )

    @staticmethod
    def _distance(a: list[float], b: list[float]) -> float:
        return sum((x - y) ** 2 for x, y in zip(a, b)) ** 0.5

    def _check_base_fixed(self, sample: dict[str, Any]) -> None:
        pose = sample["base"]["world_pose_xyzw"]
        if self._distance(pose[:3], self._base_pose[:3]) > 1e-6:
            raise RG2ControllerError("RG2 base translated during a supposedly fixed-base run")
        if self._distance(pose[3:], self._base_pose[3:]) > 1e-6:
            raise RG2ControllerError("RG2 base rotated during a supposedly fixed-base run")

    def _check_collision_state(self) -> dict[str, Any]:
        left = collision_pair_snapshot(self.scene, LEFT_TOUCH_PATH, LEFT_LINK_PATH)
        right = collision_pair_snapshot(self.scene, RIGHT_TOUCH_PATH, RIGHT_LINK_PATH)
        self.collision_log.append({"step": self._step_index, "left": left, "right": right})
        # These proxy/visible-link overlaps are documented expected pairs. Any
        # other object returned by a whole-scene proxy query is unexpected.
        unexpected: list[dict[str, Any]] = []
        for side, path in (("left", LEFT_TOUCH_PATH), ("right", RIGHT_TOUCH_PATH)):
            touch = self.scene.getObject(path)
            result, handles = touch.checkCollision()
            ids = [int(x.handle if hasattr(x, "handle") else x) for x in handles]
            if result and frozenset(ids) not in self.expected_collision_pairs:
                unexpected.append({"side": side, "handles": ids})
        if unexpected:
            raise RG2ControllerError(f"Unexpected collision query result: {unexpected}")
        return {"left_pair": left, "right_pair": right, "unexpected": unexpected}

    def _one_step(self, opening: bool, label: str) -> dict[str, Any]:
        before_joint = float(self.open_joint.jointPosition)
        before_gap = float(
            self.measurements.sample(f"{label}-before")["opening_gap_actual_mesh_projection_m"]
        )
        self._signal(opening)
        self.sim.self.step()
        self._step_index += 1
        sample = self.measurements.sample(label)
        self.samples.append(sample)
        self._check_base_fixed(sample)
        sample["collision_check"] = self._check_collision_state()
        bounds = sample["joints"]["openCloseJoint_bounds_m"]
        joint = sample["joints"]["openCloseJoint_position_m"]
        if joint < bounds[0] - 1e-6 or joint > bounds[1] + 1e-6:
            raise RG2ControllerError(f"openCloseJoint violated bounds: {joint} not in {bounds}")
        if (opening and joint < before_joint - 1e-9) or (not opening and joint > before_joint + 1e-9):
            raise RG2ControllerError(f"openCloseJoint moved in the wrong direction during {label}")
        gap_after = float(sample["opening_gap_actual_mesh_projection_m"])
        if (opening and gap_after < before_gap - 1e-6) or (not opening and gap_after > before_gap + 1e-6):
            raise RG2ControllerError(f"Measured proxy gap moved in the wrong direction during {label}")
        return sample

    def partial_snapshot(self) -> dict[str, Any]:
        gaps = [
            float(s["opening_gap_actual_mesh_projection_m"])
            for s in self.samples
            if "opening_gap_actual_mesh_projection_m" in s
        ]
        return {
            "simulation_steps_commanded": self._step_index,
            "pre_run_sample": self.pre_run_sample,
            "samples": self.samples,
            "completed_cycle_summaries": self.completed_cycle_summaries,
            "collision_observations": self.collision_log,
            "minimum_measured_mesh_gap_m": min(gaps) if gaps else None,
            "maximum_measured_mesh_gap_m": max(gaps) if gaps else None,
        }

    def _move_to_joint_target(
        self, target: float, opening: bool, label: str
    ) -> tuple[list[dict[str, Any]], bool]:
        samples: list[dict[str, Any]] = []
        for _ in range(self.max_steps):
            current = float(self.open_joint.jointPosition)
            if (opening and current >= target) or (not opening and current <= target):
                return samples, True
            sample = self._one_step(opening, label)
            samples.append(sample)
            after = sample["joints"]["openCloseJoint_position_m"]
            if abs(after - current) < 1e-9:
                raise RG2ControllerError(f"openCloseJoint stalled while moving {label}")
            if (opening and after < current - 1e-9) or (not opening and after > current + 1e-9):
                raise RG2ControllerError(f"openCloseJoint moved in the wrong direction while {label}")
        return samples, False

    def _close_to_gap(self, target_gap_m: float) -> tuple[list[dict[str, Any]], bool]:
        """Approach target using one-step prediction; stop before predicted crossing."""
        samples: list[dict[str, Any]] = []
        current = self.measurements.sample("close-approach-start")
        previous_gap: float | None = None
        for _ in range(self.max_steps):
            gap = float(current["opening_gap_actual_mesh_projection_m"])
            if gap <= target_gap_m:
                return samples, False
            if previous_gap is not None:
                predicted = gap + (gap - previous_gap)
                if predicted <= target_gap_m:
                    return samples, True
            previous_gap = gap
            nxt = self._one_step(False, "bounded-close-toward-16mm")
            samples.append(nxt)
            after_gap = float(nxt["opening_gap_actual_mesh_projection_m"])
            if after_gap < target_gap_m:
                return samples, False
            if nxt["joints"]["openCloseJoint_position_m"] <= nxt["joints"]["openCloseJoint_bounds_m"][0] + 1e-6:
                return samples, False
            current = nxt
        return samples, False

    def start(self) -> dict[str, Any]:
        bounds = [float(x) for x in self.open_joint.bounds]
        open_target = bounds[1] - 0.005
        if open_target <= float(self.open_joint.jointPosition):
            raise RG2ControllerError("Verified starting joint position is not below the bounded open target")

        self.sim.self.setStepping(True)
        self._signal(True)
        self.scene.simulation.start()
        try:
            # The first step establishes script startup and measurement baseline.
            startup = self._one_step(True, "startup-open-step")
            initial_joint = startup["joints"]["openCloseJoint_position_m"]
            if initial_joint <= bounds[0] or initial_joint >= bounds[1]:
                raise RG2ControllerError("Startup joint is at or outside a travel limit")

            progressive: list[dict[str, Any]] = []
            for count in (1, 2, 4):
                batch: list[dict[str, Any]] = []
                for _ in range(count):
                    batch.append(self._one_step(True, f"progressive-open-{count}"))
                progressive.append({"requested_steps": count, "samples": batch})
            if progressive[-1]["samples"][-1]["opening_gap_actual_mesh_projection_m"] <= startup["opening_gap_actual_mesh_projection_m"]:
                raise RG2ControllerError("Opening command did not increase the measured proxy gap")

            open_samples, reached_open = self._move_to_joint_target(open_target, True, "open-to-safe-target")
            if not reached_open:
                raise RG2ControllerError("Safe open joint target was not reached within step limit")

            initial_open_sample = self.measurements.sample("safe-open-start")
            cylinder_diameter = 0.016
            if initial_open_sample["opening_gap_actual_mesh_projection_m"] < cylinder_diameter:
                raise RG2ControllerError("16 mm reference does not fit at the measured safe-open gap")

            cycles: list[dict[str, Any]] = []
            # first close is bounded by one step, then the local observed gap
            # change predicts whether another step would cross the 16 mm target.
            for cycle_index in range(1, self.cycles + 1):
                cycle_start_time = float(self.scene.simulation.time)
                open_sample = self.measurements.sample(f"cycle-{cycle_index}-open-state")
                closing_samples, stopped_before_target = self._close_to_gap(TARGET_GAP_M)
                final = closing_samples[-1] if closing_samples else open_sample
                final_gap = float(final["opening_gap_actual_mesh_projection_m"])
                reached_position = final_gap >= TARGET_GAP_M and stopped_before_target
                cycle = {
                    "cycle": cycle_index,
                    "start_simulation_time_s": cycle_start_time,
                    "end_simulation_time_s": float(self.scene.simulation.time),
                    "duration_s": float(self.scene.simulation.time) - cycle_start_time,
                    "open_gap_m": float(open_sample["opening_gap_actual_mesh_projection_m"]),
                    "final_gap_m": final_gap,
                    "left_right_symmetry_error_m": float(final["opposing_displacement_difference_m"]),
                    "final_joint_position_m": float(final["joints"]["openCloseJoint_position_m"]),
                    "steps": len(closing_samples),
                    "stopped_before_16mm_crossing": reached_position,
                    "samples": closing_samples,
                }
                cycles.append(cycle)
                self.completed_cycle_summaries.append({
                    key: value for key, value in cycle.items() if key != "samples"
                })
                if not reached_position:
                    raise RG2ControllerError(
                        f"Cycle {cycle_index} failed to stop above the 16 mm proxy-gap target"
                    )
                _, reached_open_again = self._move_to_joint_target(open_target, True, f"cycle-{cycle_index}-reopen")
                if not reached_open_again:
                    raise RG2ControllerError(f"Cycle {cycle_index} did not return to safe-open target")

            gaps = [float(s["opening_gap_actual_mesh_projection_m"]) for s in self.samples]
            final_gaps = [float(c["final_gap_m"]) for c in cycles]
            durations = [float(c["duration_s"]) for c in cycles]
            symmetries = [float(c["left_right_symmetry_error_m"]) for c in cycles]
            return {
                "startup_sample": startup,
                "progressive_opening": progressive,
                "safe_open_samples": open_samples,
                "safe_open_sample": initial_open_sample,
                "cycles": cycles,
                "summary": {
                    "minimum_measured_mesh_gap_m": min(gaps) if gaps else None,
                    "maximum_measured_mesh_gap_m": max(gaps) if gaps else None,
                    "final_16mm_reference_gap_min_m": min(final_gaps) if final_gaps else None,
                    "final_16mm_reference_gap_max_m": max(final_gaps) if final_gaps else None,
                    "final_16mm_reference_gap_mean_m": mean(final_gaps) if final_gaps else None,
                    "final_16mm_reference_gap_population_sd_m": pstdev(final_gaps) if len(final_gaps) > 1 else 0.0,
                    "cycle_duration_min_s": min(durations) if durations else None,
                    "cycle_duration_max_s": max(durations) if durations else None,
                    "cycle_duration_mean_s": mean(durations) if durations else None,
                    "symmetry_error_max_m": max(symmetries) if symmetries else None,
                    "random_seed": None,
                    "acceptance_tolerances": "not set; measurement and tube/rack requirements are not established",
                },
                "collision_observations": self.collision_log,
                "target_gap_m": TARGET_GAP_M,
                "controller_architecture": "Python bounded supervisor sets RG2_open scene signal; supplied Lua script alone commands openCloseJoint and centerJoint.",
            }
        finally:
            # Synchronized mode is waiting after each self.step. Requesting stop
            # prevents another controller step, then wait for the state transition.
            try:
                self._signal(True)
                self.scene.simulation.stop()
            except Exception:
                pass\n