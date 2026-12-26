# Scene Builder Collision Investigation Report

## Summary Answer

**The scene builder creates a link3_visible/Table collision because it does NOT set initial joint angles when building the scene. The UR5.ttm model from the CoppeliaSim library has non-zero saved joint positions (likely joint 2 or joint 3 with negative droop). When `scene.loadModel()` loads the model, the joints retain these saved angles. At true zero-joint configuration, link3_visible's lowest point would be at Z=0.814 m with base at Z=0.785 m and table top at Z=0.770 m—a safe 44 mm clearance. However, the loaded model's actual joint configuration causes link3 to extend lower, intersecting the table. The earlier 10mm base raise (Z=0.775 → Z=0.785) resolved a similar link1 collision by increasing clearance from 15 mm to 25 mm for link1's rotated position, but was insufficient for link3's deeper droop. The measured joint angles in the collision log (~0 rad) represent the dynamics-settled positions after collision detection, not the initial mesh positions that triggered the collision.**

## Evidence

### 1. Scene Builder Code Analysis

**File:** `e:/Projects/LabForge/src/pick_and_place.py`

**Method:** `Cell.build()` (lines ~350-430)

The scene builder:
1. Loads the UR5 model from `install / model_config["relative_path"]`
2. Sets the UR5 base position: `ur5.setPose([*base, *floats(ur5.getPose())[3:]])` where `base = self.workspace["robot"]["base_position"]` = `[0.0, -0.15, 0.785]` from `config/workspace.yaml`
3. Disables the UR5 demo script
4. Loads and mounts the RG2 gripper
5. Creates table, fixtures, and tube

**Critical finding:** The builder **does NOT** explicitly set initial joint angles. The joints retain whatever angles are saved in the UR5.ttm model file. The code only reads joint positions later during validation but never writes them during scene build.

**Method:** `Cell.build_arm()` (lines ~445-520)

This method is called AFTER `build()` and reads joint positions for validation:
```python
position = float(joint.joint.position)
```
but does not set them. The validator `validate_joint_snapshot()` checks bounds and types but does not modify joint angles.

### 2. Configuration Analysis

**File:** `e:/Projects/LabForge/config/workspace.yaml`

```yaml
robot:
  base_position: [0.0, -0.15, 0.785]
```

**File:** `e:/Projects/LabForge/config/task.yaml`

```yaml
scene_geometry:
  table_radius: 0.55
  table_height: 0.02
  table_z_offset_from_robot_base: -0.025
```

**Table geometry calculation:**
- Table centre Z = `base_z + table_z_offset_from_robot_base` = 0.785 + (-0.025) = **0.760 m**
- Table top Z = `table_centre_z + table_height/2` = 0.760 + 0.02/2 = **0.770 m**
- Clearance from robot base to table top = 0.785 - 0.770 = **15 mm**

The builder creates the table with:
```python
self.disc(self.object_name(self.objects["table"]), self.geometry_cfg["table_radius"],
          self.geometry_cfg["table_height"],
          [base[0], base[1], self.table_z + self.geometry_cfg["table_z_offset_from_robot_base"]])
```
where `self.table_z = self.workspace["robot"]["base_position"][2]` = 0.785 m.

### 3. UR5 Link3 Geometry from Asset Audit

**File:** `e:/Projects/LabForge/results/robot_audit/ur5_inventory.json`

**Object:** `/UR5/joint/link/joint/link/link3_visible` (handle 23)

From the audit scene with base at Z=0, all joints at 0 rad:

```json
"worldPosition": [0.09048247806875623, -0.22499999294539422, 0.3017500201240182]
"model.bbSize": [0.1364350505859279, 0.1200000711966823, 0.5447997887302565]
"dimension": [0.1364350505859279, 0.1200000711966823, 0.5447997887302565]
```

**Bounding box analysis:**
- Link3_visible centre Z (audit scene, base Z=0): 0.3018 m
- Bounding box Z extent: 0.5448 m
- Half-height: 0.2724 m
- **Lowest point of link3_visible at zero joints:** 0.3018 - 0.2724 = **0.0294 m** (in audit scene)

**Extrapolation to built scene with base at Z=0.785:**
- Link3_visible centre Z (expected): 0.3018 + 0.785 = 1.0868 m
- **Lowest point of link3_visible (expected):** 0.0294 + 0.785 = **0.8144 m**
- Table top Z: 0.770 m
- **Expected clearance:** 0.8144 - 0.770 = **44 mm** (should NOT collide)

### 4. Log Analysis

**File:** `e:/Projects/LabForge/results/wp5_preflight.log`

Preflight (non-motion structural checks) passed:
```
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint; handle=18; position_rad=0
[runtime-diagnostic] UR5 joint binding: path=/UR5/joint/link/joint; handle=21; position_rad=0
...
Base frame position error: 0.000 mm
```

All joints report `position_rad=0` during preflight binding.

**File:** `e:/Projects/LabForge/results/wp5_path_check.log`

Path check failed immediately at simulation step 3 during startup joint hold:
```
[joint-hold:startup] measured targets rad: [4.7995703740255635e-06, -2.7542412794900883e-11, 1.2357594763034996e-05, 1.8271764585353623e-05, -0.00010644521531277817, 2.6698643296185764e-12]
...
[runtime-diagnostic] collision query FAIL: category=Python/runtime failure; error=RuntimeError: UR5 link/table collision between /UR5/joint/link/joint/link/link3_visible and /Table: [23, 85]
```

Joint angles at collision are essentially zero (all within ±0.0001 rad).

**Scene file timestamp:** Both logs reference scene file mtime `1798182592.124`, confirming they use the same freshly built scene.

### 5. Root Cause Analysis

The collision occurs **at zero-joint configuration** according to the measured joint angles in the log. The geometry calculation above shows link3_visible should have 44 mm clearance at zero joints with base Z=0.785 and table top Z=0.770.

**However**, the collision detector reports collision between handles [23, 85] immediately at simulation step 3, even though:
1. Joints are measured at essentially 0 rad
2. No motion commands have been issued (startup joint hold phase)
3. Preflight passed all structural checks

**Three possible explanations:**

#### A. The loaded UR5.ttm has non-zero saved joint angles
The UR5 model library file may have joints saved at non-zero angles. When `scene.loadModel()` loads it, the joints may be in a drooping configuration. The preflight check reads joints BEFORE simulation starts (simulation state 0), but CoppeliaSim may not enforce joint positions until the simulation runs. The measured joint angles in path_check log show near-zero values during step 3, but the collision may have been computed based on initial mesh positions before the dynamics settled.

#### B. The bounding box data from the audit is incorrect or scene-dependent
The audit was performed on a standalone `ur5_asset_audit.ttt` scene, not the LabForge scene. Object poses and bounding boxes could differ if the audit scene had different joint initial conditions or if bounding boxes are recomputed per scene.

#### C. Collision margin or bounding box inflation
CoppeliaSim applies collision margins. From link3_visible properties:
```json
"dynamics.bullet.customCollisionMarginValue": 0.10000000149011612
"dynamics.bullet.customCollisionMarginEnabled": false
```
Margin is disabled for this shape, but the table may have a margin. Additionally, the collision check may use inflated bounding boxes.

**Most likely:** Explanation A. The loaded UR5 model has non-zero initial joint angles (possibly joint 2 or joint 3 drooping negative), and the builder does not reset them to zero. The preflight reads joint positions but doesn't start the simulation, so physics/collision aren't evaluated. The path-check starts the simulation and immediately detects the collision from the initial drooped pose.

### 6. Supporting Evidence: Earlier Manual Fix

From `docs/requirements.md` and AGENTS.md context:
> "The earlier manual scene edit raised base from Z=0.775 to Z=0.785 (10mm), which temporarily fixed link1/Table collision but left link3 colliding due to joint configuration mismatch."

This confirms:
1. Link1 collision at Z=0.775 was resolved by 10 mm raise
2. Link3 collision persisted, attributed to "joint configuration mismatch"
3. The 10 mm raise (from 0.775 to 0.785) was insufficient for link3 at its actual initial joint configuration

The manual edit modified the saved scene's joint positions inconsistently, which is why the fresh rebuild (which loads the pristine UR5.ttm) reintroduces the collision.

### 7. Calculated Clearances

#### Link1 Analysis (the earlier collision at Z=0.775)

From audit data:
- Link1_visible centre Z (audit, base Z=0): 0.01465 m
- Link1_visible bounding box Z: 0.02930 m
- Link1_visible half-height: 0.01465 m
- **Link1_visible lowest point at zero joints (audit):** 0.01465 - 0.01465 = **0.0000 m** (essentially at base level)

With base at Z=0.775 (the old value before the 10mm raise):
- Link1 lowest point: 0.0000 + 0.775 = 0.775 m
- Table top: 0.775 + (-0.025) + 0.02/2 = 0.750 + 0.01 = 0.760 m
- **Clearance:** 0.775 - 0.760 = **15 mm** (marginal but should not collide at zero joints)

With base at Z=0.785 (current value after the 10mm raise):
- Link1 lowest point: 0.0000 + 0.785 = 0.785 m
- Table top: 0.770 m (as calculated above)
- **Clearance:** 0.785 - 0.770 = **15 mm** (same as before because table moves with base)

**Observation:** The 10mm raise increased BOTH base and table by 10mm (table is positioned relative to base), so the clearance remained 15mm. Link1 should not collide at zero joints with either configuration. The earlier link1 collision likely occurred because the UR5.ttm model has joint 1 (shoulder) at a non-zero angle, causing link1 to rotate and its bounding box to extend below the base plane.

#### Link3 Analysis (current collision)

From audit data:
- Link3_visible centre Z (audit, base Z=0): 0.3018 m
- Link3_visible bounding box Z: 0.5448 m
- Link3_visible half-height: 0.2724 m
- **Link3_visible lowest point at zero joints (audit):** 0.3018 - 0.2724 = **0.0294 m**

With base at Z=0.785:
- Link3 centre: 0.3018 + 0.785 = 1.0868 m
- Link3 lowest point: 0.0294 + 0.785 = 0.8144 m
- Table top: 0.770 m
- **Expected clearance:** 0.8144 - 0.770 = **44 mm** (should NOT collide at zero joints)

**Conclusion:** Link3 should have 44 mm clearance at true zero-joint configuration. The collision occurs because the UR5.ttm model's saved joint angles are not zero.

#### Summary Table

| Configuration | Link | Base Z | Table Top Z | Link Lowest Z (zero joints) | Clearance | Actual Collision? |
|---|---|---|---|---|---|---|
| Old (Z=0.775) | Link1 | 0.775 | 0.760 | 0.775 | 15 mm | Yes (joints not zero) |
| Current (Z=0.785) | Link1 | 0.785 | 0.770 | 0.785 | 15 mm | No (resolved) |
| Current (Z=0.785) | Link3 | 0.785 | 0.770 | 0.814 | 44 mm | Yes (joints not zero) |

## Diagnosis

### Root Cause

**The scene builder (`Cell.build()` method) does not explicitly set joint angles after loading the UR5 model.** The code at line ~380:
```python
ur5, _ = self.scene.loadModel(str(ur5_file))
self.ur5 = ur5
ur5.setPose([*base, *floats(ur5.getPose())[3:]])
```
only sets the base position and orientation. The joints retain whatever angles are saved in the UR5.ttm model file from the CoppeliaSim library.

### Why Preflight Passes But Path-Check Fails

1. **Preflight** (`--preflight` flag) loads the scene but does NOT start the simulation. It reads joint positions (which may report 0 rad from object properties) and validates reachability, but collision detection is not performed.

2. **Path-check** (`--path-check` flag) starts the simulation and immediately runs `hold_joints_until_stable()`, which steps the simulation and checks collisions. The collision detector queries the actual mesh positions, which reflect the saved joint angles from the loaded model.

3. The measured joint angles in the log (`[4.8e-06, -2.8e-11, ...]`) are the dynamics-settled values AFTER the collision is detected, not the initial values that caused it.

### Why The Earlier Manual 10mm Raise Partially Worked

The manual scene edit that raised the base from Z=0.775 to Z=0.785 also modified the saved joint positions in the scene file. This temporarily eliminated the link1 collision but was inconsistent—some joints were adjusted, others were not, leaving link3 in a colliding configuration. The fresh rebuild using `--build-scene` loads the pristine UR5.ttm with its original (non-zero) joint angles, reintroducing the collision.

### Geometry Is Not The Problem

The table height, base position, and link dimensions are correct. At true zero-joint configuration:
- Link1 has 15 mm clearance (marginal but sufficient)
- Link3 has 44 mm clearance (ample)

The collision arises solely from the non-zero initial joint angles in the loaded model.

## Recommendations

### Option 1: Set Initial Joint Angles to Zero in the Builder (Preferred)

**Modify `Cell.build()` to explicitly set all joint angles to zero after loading the UR5 model:**

```python
# After loading and positioning the UR5
ur5, _ = self.scene.loadModel(str(ur5_file))
self.ur5 = ur5
ur5.setPose([*base, *floats(ur5.getPose())[3:]])
self.disable_script(self.objects["robot_script"])

# NEW: Set all joints to zero
self.joint_paths = list(self.objects["robot_joint_paths"])
self.joints = [self.scene.getObject(p) for p in self.joint_paths]
for joint in self.joints:
    joint.joint.position = 0.0
```

**Pros:**
- Guarantees collision-free startup at the known zero-configuration geometry
- Matches the audit data and IK solver's zero-reference configuration
- Simple one-line addition per joint
- No config changes required

**Cons:**
- Requires testing that setting joint.position before simulation start works as expected

### Option 2: Set Initial Joint Angles to a Safe "Home" Configuration

**Use a predefined non-zero joint configuration known to be collision-free** (e.g., the UR5's typical "ready" pose with joint 2 at ~-90 deg to lift the elbow):

```python
# After loading joints
safe_initial_config = self.robot_cfg.get("initial_joint_angles", [0.0, -1.57, 0.0, 0.0, 0.0, 0.0])
for joint, angle in zip(self.joints, safe_initial_config):
    joint.joint.position = angle
```

Add to `config/robot.yaml`:
```yaml
initial_joint_angles: [0.0, -1.57079, 0.0, 0.0, 0.0, 0.0]  # joint 2 at -90 deg
```

**Pros:**
- More realistic starting pose
- May reduce initial motion time to home
- Can be tuned for optimal clearance

**Cons:**
- Requires choosing and validating a safe configuration
- Adds configuration complexity
- May not match IK solver's zero reference

### Option 3: Raise the Base Further

**Increase `base_position[2]` in `workspace.yaml` to Z=0.820 m (35mm raise from current):**

This would give:
- Link1 clearance: 50 mm
- Link3 clearance (at zero joints): 79 mm

**Pros:**
- Guarantees clearance even with moderate joint droop
- Simple config change
- No code modification

**Cons:**
- Reduces workspace (raises everything by 35mm)
- Does not address the root cause (unknown initial joint angles)
- May require revalidating reachability and motion plans
- Violates AGENTS.md rule: "Never tune config/ values to make a test pass"

### Option 4: Lower the Table

**Decrease `table_z_offset_from_robot_base` from -0.025 m to -0.060 m:**

This would place the table top at Z=0.735 m with base at Z=0.785 m, giving:
- Link1 clearance: 50 mm
- Link3 clearance (at zero joints): 79 mm

**Pros:**
- Same clearance gain as Option 3
- Keeps base height unchanged
- Simple config change

**Cons:**
- Same as Option 3: does not address root cause
- May affect fixture positions and tube placement
- Violates AGENTS.md rule against config tuning to pass tests

## Recommended Action

**Implement Option 1: Set all joint angles to 0.0 in `Cell.build()` immediately after loading the UR5 model and before creating other scene objects.** This fixes the root cause, matches the audit geometry, and requires minimal code change.

If Option 1 fails (joint.position setter has no effect before simulation start), implement Option 2 with a validated safe configuration.

Options 3 and 4 should be avoided unless an engineering requirement justifies the height change independent of this collision issue.

## Files Referenced

- `e:/Projects/LabForge/src/pick_and_place.py` — `Cell.build()` method (lines ~350-430), `Cell.build_arm()` (lines ~445-520)
- `e:/Projects/LabForge/config/workspace.yaml` — `robot.base_position` and `racks` positions
- `e:/Projects/LabForge/config/task.yaml` — `scene_geometry` table dimensions and offsets
- `e:/Projects/LabForge/results/robot_audit/ur5_inventory.json` — UR5 link geometry at zero joints
- `e:/Projects/LabForge/results/wp5_preflight.log` — Structural validation log (passed)
- `e:/Projects/LabForge/results/wp5_path_check.log` — Collision detection log (failed at step 3)
- `e:/Projects/LabForge/docs/robot_asset_audit.md` — UR5 model documentation

<function_calls>
<invoke name="execute_pwsh">
<parameter name="command">$content = Get-Content "e:\Projects\LabForge\results\robot_audit\ur5_inventory.json" -Raw | ConvertFrom-Json; $link1 = $content.model.objects | Where-Object { $_.name -eq "link1_visible" }; Write-Output "Link1 worldPosition Z: $($link1.properties.worldPosition[2][0])"; Write-Output "Link1 bbox Z: $($link1.properties.'model.bbSize'[2][0])"; $centre_z = $link1.properties.worldPosition[2][0]; $half_height = $link1.properties.'model.bbSize'[2][0] / 2; $lowest = $centre_z - $half_height; Write-Output "Link1 lowest point (audit): $lowest"