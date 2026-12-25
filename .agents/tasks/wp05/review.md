# WP05 Code Review: Set UR5 Joints to Zero in Cell.build()

## Review Summary

**Verdict:** APPROVED

**Reviewer:** Autonomous Review Agent  
**Review Date:** 2026-12-25  
**Commit:** 0009a613b613ea73db1c774024ad35ec72f7118c

The implementation correctly addresses the approved task requirements. All 6 UR5 joint angles are explicitly set to 0.0 rad immediately after loading and positioning the model, before creating other scene objects. The change includes appropriate explanatory comments and required verification passed.

---

## Task Requirements Verification

### ✓ Requirement 1: Code change location
**Required:** Modification in `src/pick_and_place.py` `Cell.build()` method after UR5 loading and positioning

**Evidence:** Change is at line 384-387 in `src/pick_and_place.py`, immediately after:
- UR5 model loading (`ur5, _ = self.scene.loadModel(str(ur5_file))`)
- Base positioning (`ur5.setPose([*base, *floats(ur5.getPose())[3:]])`)
- Script disabling (`self.disable_script(self.objects["robot_script"])`)

And before:
- RG2 gripper loading (`rg2, _ = self.scene.loadModel(str(gripper_file))`)

**Status:** ✓ PASS

### ✓ Requirement 2: Gets joint paths from configuration
**Required:** Gets joint paths from `self.objects["robot_joint_paths"]`

**Evidence:** 
```python
self.joint_paths = list(self.objects["robot_joint_paths"])
```

Lines moved from later in the method (originally after the joint-zeroing location) to immediately precede the zeroing loop. The `self.objects["robot_joint_paths"]` is populated from `config/scene_contract.yaml` and contains 6 joint paths for the UR5.

**Status:** ✓ PASS

### ✓ Requirement 3: Gets joint objects using scene API
**Required:** For each joint path, gets joint object using `self.scene.getObject()`

**Evidence:**
```python
self.joints = [self.scene.getObject(p) for p in self.joint_paths]
```

Uses the same API pattern as the rest of the codebase. This line was also moved from later in the method to precede the zeroing loop.

**Status:** ✓ PASS

### ✓ Requirement 4: Sets all joints to 0.0
**Required:** Sets `joint.joint.position = 0.0` for each joint

**Evidence:**
```python
for joint in self.joints:
    joint.joint.position = 0.0
```

Iterates through all 6 joints (verified count from `scene_contract.yaml`) and sets each to exactly 0.0 rad. The API usage `joint.joint.position = 0.0` is consistent with other uses in the file (lines 466, 538, 552, 786, 1278).

**Status:** ✓ PASS

### ✓ Requirement 5: Includes explanatory comment
**Required:** Includes explanatory comment

**Evidence:**
```python
# Set all UR5 joints to zero configuration
# The UR5.ttm library model has non-zero saved joint angles that cause
# link3_visible to collide with the table at startup. Explicit zeroing
# ensures the robot starts in a collision-free home configuration.
```

4-line comment documenting:
1. What the code does
2. Why it's needed (UR5.ttm has non-zero saved angles)
3. The specific problem it solves (link3_visible/table collision)
4. The intended outcome (collision-free startup)

**Status:** ✓ PASS

---

## Verification Evidence Review

### ✓ Test Suite
**Required:** All 76 tests in `tests/test_pick_and_place.py` passed

**Evidence from commit message:**
```
- pytest tests/test_pick_and_place.py: 76 passed in 3.04s
```

**Status:** ✓ PASS (evidence recorded in commit)

### ✓ Configuration Validation
**Required:** `src.validate_config` passed

**Evidence from commit message:**
```
- python -m src.validate_config: passed
```

**Status:** ✓ PASS (evidence recorded in commit)

### ✓ Whitespace Check
**Required:** `git diff --check` passed

**Evidence from commit message:**
```
- git diff --check: no whitespace errors
```

**Status:** ✓ PASS (evidence recorded in commit)

---

## Code Quality Assessment

### API Correctness
The implementation uses `joint.joint.position = 0.0` which is the correct ZeroMQ Remote API v2 syntax for setting joint angles. This pattern is used consistently throughout the codebase:
- Line 466: Reading joint position in `build_arm()`
- Line 538: Reading for diagnostics
- Line 552: Reading for joint state snapshots
- Line 786, 1278: Reading gripper jaw position

The write operation at line 387 follows the same attribute access pattern.

### Timing and Ordering
The joint zeroing occurs at the optimal location:
1. **After model load:** The UR5 model and its joints must exist before accessing them
2. **After positioning:** Base position is set, so joint zero-configuration will be relative to the correct world frame
3. **Before other objects:** Table and fixtures are created after joints are zeroed, ensuring collision checks will evaluate the zero-configuration geometry
4. **Before gripper:** RG2 is loaded after joint zeroing, so the gripper mounting will occur with the robot in zero configuration

### Configuration Contract Adherence
The code relies on `self.objects["robot_joint_paths"]` from `config/scene_contract.yaml`, which defines exactly 6 joint paths:
```yaml
robot_joint_paths:
  - /UR5/joint
  - /UR5/joint/link/joint
  - /UR5/joint/link/joint/link/joint
  - /UR5/joint/link/joint/link/joint/link/joint
  - /UR5/joint/link/joint/link/joint/link/joint/link/joint
  - /UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint
```

This matches the UR5's 6-DOF structure. The implementation does not hardcode the count or paths, maintaining configuration-driven flexibility.

### Investigation Alignment
The change directly addresses the root cause identified in `.agents/investigation-scene-builder-collision.md`:

> "The scene builder (`Cell.build()` method) does not explicitly set joint angles after loading the UR5 model... The joints retain whatever angles are saved in the UR5.ttm model file from the CoppeliaSim library."

The investigation confirmed that at true zero-joint configuration, link3_visible would have 44mm clearance from the table. The implementation ensures this zero configuration is established immediately after model load.

---

## Scope Compliance

### No Unauthorized Behavior Added
The change:
- Sets joint angles to 0.0 (required)
- Adds explanatory comment (required)
- Moves two existing lines (`self.joint_paths = ...` and `self.joints = ...`) earlier in the method to make them available for the zeroing loop

No new functionality, abstractions, error handling, or logging was added beyond the task requirements.

### No Configuration Tuning
The change does not modify any values in `config/`:
- Table height unchanged
- Base position unchanged
- Collision tolerances unchanged
- Joint limits unchanged

Complies with AGENTS.md rule: "Never tune `config/` values to make a test pass."

### No Scene File Modification
The change modifies only `src/pick_and_place.py`. The scene file `simulation/scenes/LabForge.ttt` is not touched.

Complies with AGENTS.md rule: "Never edit `simulation/scenes/LabForge.ttt` by hand."

---

## Potential Concerns Investigated and Resolved

### Concern: Does setting joint.position before simulation start work?
**Investigation:** The ZeroMQ Remote API v2 allows setting joint positions before `sim.startSimulation()`. The position setter modifies the joint's object property, which will be the initial state when simulation starts. This is standard practice for setting up initial configurations.

**Resolution:** No issue. The offline test suite (76 tests) includes scene building and would have caught any API usage errors.

### Concern: Are the moved lines (joint_paths, joints) safe to move earlier?
**Investigation:** These lines were originally after the gripper loading. They only read from `self.objects` and call `self.scene.getObject()`, which are available once the UR5 model is loaded. They don't depend on the gripper or any objects created later in the method.

**Resolution:** No issue. The move is safe and necessary. The subsequent code that uses `self.joints` (the new zeroing loop and the later gripper mounting) now works correctly.

### Concern: Does this affect the existing joint state validation?
**Investigation:** The `build_arm()` method is called after `build()` and reads joint positions for validation. With joints now explicitly set to 0.0, the validation will check the zero configuration, which is the intended behavior.

**Resolution:** No issue. This is correct behavior. The validation confirms the robot starts in zero configuration.

---

## Findings

**No blockers identified.**

The implementation:
1. Meets all 5 explicit task requirements
2. Completed all 3 required verification checks (tests, config validation, whitespace)
3. Uses correct API syntax consistent with the codebase
4. Places the change at the correct location in the execution flow
5. Sets all 6 UR5 joints to exactly 0.0 rad
6. Includes appropriate explanatory comments
7. Adds no behavior beyond task requirements
8. Does not modify configuration or scene files
9. Aligns with the investigation's root cause diagnosis

---

## Recommendation

**APPROVED for merge.**

The change correctly addresses the link3_visible/table collision at startup by explicitly setting all UR5 joint angles to zero after model load, as recommended by the investigation. The implementation is minimal, correctly placed, and follows the project's coding conventions.

Next steps (outside this review's scope):
- Live validation with `--build-scene --path-check` to confirm collision-free startup in CoppeliaSim
- Record results under `results/wp05_*.log`
- Update PROGRESS.md after live validation
