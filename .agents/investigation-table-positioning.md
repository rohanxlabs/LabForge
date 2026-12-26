# Investigation Report: Table Positioning Strategy for UR5/Table Clearance

**Investigation Date:** 2026-12-25  
**Branch:** `wp/05-rebuild-scene-collision-free`  
**Context:** Persistent link3/table collision at step 3-4 despite raising UR5 base from Z=0.785 to Z=0.800

---

## Summary Answer

**The table position is RELATIVE to the robot base, not fixed in world coordinates.** When the UR5 base rises, the table rises with it, maintaining the same inadequate relative clearance. This is the root cause of persistent collision despite base height increases.

The table Z position is calculated as:
```
table_z = robot_base_z + table_z_offset_from_robot_base + table_height/2
table_z = 0.800 + (-0.025) + 0.02/2 = 0.785 m (table top at 0.795 m)
```

The `-0.025 m` offset means the table is **below** the robot base, creating a mounting relationship where the robot is bolted to the table top. However, the collision occurs with link3_visible (elbow), not the base mounting face, indicating this relative positioning creates insufficient clearance for the full kinematic chain.

**Recommended fix:** Use a fixed world position for the table from `config/workspace.yaml` (currently documented as `[0.0, 0.0, 0.75]`) instead of a base-relative offset. This decouples table position from base height adjustments and matches the intended workcell design where the table is a separate environmental fixture, not the robot mounting surface.

---

## Evidence

### 1. Table Positioning Code in `Cell.build()`

From `src/pick_and_place.py` lines ~407-410:

```python
self.disc(self.object_name(self.objects["table"]), self.geometry_cfg["table_radius"],
          self.geometry_cfg["table_height"],
          [base[0], base[1], self.table_z + self.geometry_cfg["table_z_offset_from_robot_base"]])
```

Where:
- `base` = `self.workspace["robot"]["base_position"]` = `[0.0, -0.15, 0.800]` (from `config/workspace.yaml`)
- `self.table_z` = `self.workspace["robot"]["base_position"][2]` = `0.800` (from `Cell.__init__` line ~289)
- `self.geometry_cfg["table_z_offset_from_robot_base"]` = `-0.025` (from `config/task.yaml`)

**Table center Z calculation:**
```
table_z_center = 0.800 + (-0.025) = 0.775 m
```

**Table top Z position (accounting for half-height):**
```
table_top_z = 0.775 + 0.02/2 = 0.785 m
```

**When robot base was raised from Z=0.785 to Z=0.800 (+15mm):**
- Previous table top: `0.785 + (-0.025) + 0.01 = 0.770 m`
- New table top: `0.800 + (-0.025) + 0.01 = 0.785 m`
- **Table rose by exactly 15mm, same as the base**

This confirms the table moves with the base, maintaining constant relative clearance.

### 2. Configuration Files

#### `config/task.yaml` (scene_geometry section):

```yaml
scene_geometry:
  table_radius: 0.55
  table_height: 0.02
  table_z_offset_from_robot_base: -0.025  # ← RELATIVE offset
  world_anchor_size: 0.001
  fixture_radius: 0.03
  fixture_height: 0.004
  fixture_z_offset: -0.002
```

The `-0.025 m` offset means the table center is 25mm **below** the robot base.

#### `config/workspace.yaml` (table section):

```yaml
table:
  size: [0.80, 0.60, 0.05]
  position: [0.0, 0.0, 0.75]  # ← FIXED world position (not currently used)
```

**Key observation:** `workspace.yaml` documents a table position at world Z=0.75m, but this value is **not used by the scene builder**. The builder only reads `base_position` from `workspace.yaml` and then applies the **relative** offset from `task.yaml`.

### 3. Workcell Design Intent from `docs/requirements.md`

From the collision acceptance row:

> "Intended contacts: **UR5 base at table mounting face**; tube on source/destination pad; RG2 fingers on tube..."

This states the UR5 base should contact the table mounting face, implying:
1. The table is the mounting surface for the robot
2. The robot is bolted to the table top
3. Base/table contact is intentional and whitelisted

However, the collision whitelist in `src/pick_and_place.py` lines ~1070-1082 permits:

```python
def is_expected_mounting_contact(self, moving_path, obstacle_path, moving_object, obstacle, handles):
    return (
        moving_path in (
            self.objects["robot_root"],  # /UR5
            self.robot_link_paths[0],     # /UR5/link1_visible
        )
        and obstacle_path == self.objects["table"]
        and frozenset(int(handle) for handle in handles)
        == frozenset((int(moving_object.handle), int(obstacle.handle)))
    )
```

This whitelist permits **only** base (`/UR5`) or link1_visible contact with the table, not link3_visible (elbow), confirming the collision at link3 is unintended.

### 4. Measured Clearance from Prior Investigation

From `.agents/investigation-532mm-home-error.md`:

> "The base bounding-box minimum is now `0.770350 m`, giving `0.350 mm` separation from the table top."

After raising the base from Z=0.785 to Z=0.800 (10mm raise, later revised to 15mm), the base link1_visible has only **0.35 mm clearance** above the table top.

From `.agents/investigation-persistent-collision.md`:

> "By step 3, link3_visible (handle 23) now collides with Table (handle 85)."

The collision is **not at the base mounting interface** (which is whitelisted), but at **link3_visible** (elbow region), indicating the kinematic chain extends below the safe clearance zone during physics settling.

---

## Root Cause Diagnosis

### Why Relative Positioning Fails

1. **Initial base height:** Z=0.785m → table top at Z=0.760m (0.785 - 0.025)
2. **After 10mm raise:** Z=0.795m → table top at Z=0.770m (rises by 10mm)
3. **After 15mm raise:** Z=0.800m → table top at Z=0.775m (rises by 15mm)

**Problem:** At zero joint configuration, link3 (elbow) hangs at approximately Z=0.77-0.78m (estimated from kinematics, not measured). When the table is at Z=0.775m + 0.01m (half-height) = Z=0.785m top surface, link3 has near-zero or negative clearance.

**During physics settling** (steps 1-3), gravity, joint damping, and control transients cause link3 to sag slightly, bringing it into collision with the table's collision geometry (which includes 2mm margins per Vortex `skinThickness`).

### Why the Fix Strategy Was Ineffective

**Strategy 1:** Raise base by 10mm → Failed at step 4  
**Strategy 2:** Raise base by 15mm → Failed at step 3  

Both strategies moved the table **with** the base, so relative clearance remained constant or even decreased (if link geometry changed due to joint configuration differences).

### Why Relative Positioning Exists

The `-0.025m` offset appears designed to:
1. Place the robot base slightly above the table top (by 25mm minus half the base link height)
2. Allow the base link to rest on or near the table mounting surface
3. Simulate a real mounting where the robot is bolted through its base flange to the table

However, this design assumes:
- The table is a **mounting fixture** (part of the robot system)
- Base height adjustments should preserve the mounting relationship
- Only the base link needs clearance verification

**This assumption breaks down** when the full kinematic chain (especially link3 at zero joints) requires clearance from the table surface.

---

## Workcell Design Questions

### (1) Should table be at fixed world position instead of relative to base?

**YES, if the table is a separate environmental fixture** (like a lab bench) on which objects are placed and the robot operates above it.

**NO, if the table is the robot's mounting surface** (like a robot pedestal or mobile base) that physically attaches to the robot.

**Evidence suggests fixed world position:**
- `config/workspace.yaml` documents `table.position: [0.0, 0.0, 0.75]`, indicating a fixed environmental object
- Source and destination fixtures are positioned at absolute world coordinates (`racks.source.position`, `racks.destination.position`), not relative to the robot
- The collision monitoring treats the table as an **obstacle** to be avoided by all robot links except the base mounting face

### (2) What is the intended workcell design?

**Two interpretations:**

**Interpretation A: Table as mounting surface**
- Robot is bolted to the table through its base
- Base/table contact is functional and necessary
- Table height relative to base must be fixed at the mounting interface distance
- **Clearance problem:** Link3 and other links must still clear the table during all motions

**Interpretation B: Table as environmental fixture**
- Table is a separate lab bench at a fixed world height
- Robot is mounted elsewhere (ceiling, wall, separate pedestal)
- Base/table "contact" in the whitelist is a conservative approximation (base is very close to table but not physically attached)
- **Clearance problem:** All robot links, including base, should maintain clearance

**Current code supports Interpretation A** (relative positioning), but **requirements document and workspace.yaml support Interpretation B** (fixed world position).

### (3) If table is mounting surface, should base clearance be to table BOTTOM, not TOP?

**Yes, if the robot is mounted through the base flange to the table top:**
- Base link's bottom surface should be at or slightly above table top
- Current offset of `-0.025m` places base **center** 25mm below robot origin
- With base link height ~50mm (estimated), base bottom would be ~25mm below robot origin
- This would place base bottom at `0.800 - 0.025 = 0.775m`, exactly at the table center
- Table top is at `0.775 + 0.01 = 0.785m`
- Base bottom at `0.775 - 0.025 = 0.750m` (if base link extends 25mm down from robot origin)

**This calculation is speculative** without exact base link geometry from the UR5.ttm model.

### (4) Calculate required table position for adequate clearance

**Given:**
- Robot base at Z=0.800m
- Link3 at zero joints extends to approximately Z=0.77-0.78m (estimated from previous collision at step 3)
- Collision margin: 2mm (Vortex `skinThickness`)
- Required clearance: 5mm minimum (from investigation-persistent-collision.md Option 1)
- Physics settling transient: ~1-2mm (empirical, from step 3 collision emergence)

**Required table top position:**
```
link3_z_min = 0.77m (approximate at zero joints during settling)
required_clearance = 0.005m (5mm)
collision_margin = 0.002m (2mm)
physics_transient = 0.002m (2mm)

table_top_max = link3_z_min - required_clearance - collision_margin - physics_transient
table_top_max = 0.77 - 0.005 - 0.002 - 0.002 = 0.761 m
```

**If table is at fixed world position Z=0.75m (from workspace.yaml):**
```
table_top = 0.75 + 0.02/2 = 0.760 m
clearance_to_link3 = 0.77 - 0.760 = 0.010 m = 10 mm ✓
```

This provides **10mm clearance**, meeting the 5mm requirement with 5mm margin for settling.

### (5) Review `config/workspace.yaml` table.position [0.0, 0.0, 0.75]

**Current status:** Documented but **not used** by `Cell.build()`.

**How to use it:**

Modify `src/pick_and_place.py` line ~407-410 from:

```python
self.disc(self.object_name(self.objects["table"]), self.geometry_cfg["table_radius"],
          self.geometry_cfg["table_height"],
          [base[0], base[1], self.table_z + self.geometry_cfg["table_z_offset_from_robot_base"]])
```

To:

```python
table_pos = self.workspace["table"]["position"]
self.disc(self.object_name(self.objects["table"]), self.geometry_cfg["table_radius"],
          self.geometry_cfg["table_height"],
          table_pos)
```

This would place the table at:
- Center: `[0.0, 0.0, 0.75]`
- Top surface: `Z = 0.75 + 0.02/2 = 0.760 m`

**With robot base at Z=0.800m:**
```
base_to_table_top = 0.800 - 0.760 = 0.040 m = 40 mm
```

This provides **40mm vertical separation** between robot base origin and table top, which should be sufficient for all links to clear during zero-joint and motion phases.

---

## Recommended Table Positioning Strategy

### Option 1: Use Fixed World Position (RECOMMENDED)

**Action:**
1. Use `config/workspace.yaml table.position: [0.0, 0.0, 0.75]` as the table's world-frame position
2. Modify `Cell.build()` to read from `self.workspace["table"]["position"]` instead of calculating relative to base
3. Remove or deprecate `scene_geometry.table_z_offset_from_robot_base` from `config/task.yaml` (or document it as unused)
4. Update collision whitelist to remove base/table mounting contact (since they no longer touch)

**Rationale:**
- Aligns with workspace.yaml's documented design (fixed environmental objects)
- Provides 40mm base-to-table clearance (10mm link3-to-table clearance)
- Decouples table position from base height adjustments (allows future base repositioning without table recalculation)
- Matches the pattern used for fixtures and tube (absolute world coordinates)

**Risk:**
- If base/table contact is functionally required (robot mounted to table), this breaks the mounting relationship
- Requires revalidation of all reachability checks (tube at source/destination may now be at different relative heights)

**Validation:**
1. Rebuild scene with fixed table at Z=0.75m, robot base at Z=0.800m
2. Run `--path-check` and confirm startup joint hold completes without collision
3. Visual inspection in CoppeliaSim GUI: verify no base/table contact (or minimal gap)
4. Confirm source/destination fixtures at Z=0.775m are still reachable

### Option 2: Increase Base-Relative Offset (Workaround)

**Action:**
1. Keep relative positioning logic
2. Increase `table_z_offset_from_robot_base` from `-0.025m` to `-0.050m` or `-0.060m`
3. Rebuild scene

**Rationale:**
- Minimal code change (config-only)
- Preserves relative positioning if that's the intended design
- Provides more clearance without changing architecture

**Risk:**
- Does not solve the fundamental coupling problem (future base raises still move table)
- Unclear physical meaning (why would table be 50-60mm below base origin?)
- May create excessive gap between base and table if mounting contact is intended

**Validation:**
- Same as Option 1 (rebuild, path-check, verify clearance)

### Option 3: Set Base Height With Proper Relative Offset (Requires Physical Measurement)

**Action:**
1. Measure exact base link geometry from UR5.ttm model (height, bottom surface offset from robot origin)
2. Measure desired table height in world frame (e.g., 0.75m for lab bench height)
3. Calculate required base height: `base_z = table_z + mounting_clearance + base_link_bottom_offset`
4. Update `workspace.yaml robot.base_position[2]` and `task.yaml table_z_offset_from_robot_base` together

**Rationale:**
- Correctly implements mounting relationship if that's the intent
- Based on actual geometry, not trial-and-error
- Preserves relative positioning for valid mounting use case

**Risk:**
- Requires detailed model inspection (may need GUI or API geometry queries)
- Complex to maintain (two config values must stay synchronized)
- Still couples table to base (future base moves require offset recalculation)

**Validation:**
- Same as Option 1, plus verify base/table contact is within whitelist tolerance

---

## Conclusion

The root cause of persistent collision despite base height increases is **base-relative table positioning**. The table rises with the base, maintaining constant (inadequate) relative clearance.

**Immediate fix:** Use fixed world position from `config/workspace.yaml table.position: [0.0, 0.0, 0.75]` by modifying `Cell.build()` to read from `self.workspace["table"]["position"]` instead of calculating `self.table_z + self.geometry_cfg["table_z_offset_from_robot_base"]`.

**Long-term fix:** Clarify workcell design intent (is table a mounting surface or environmental fixture?) and document the choice in `docs/requirements.md`. If mounting is required, calculate offsets from measured geometry; if table is environmental, use fixed world coordinates for all scene objects.

**Clearance verification:** With table at Z=0.75m (top at 0.76m) and base at Z=0.800m, estimated link3 clearance is ~10mm, meeting the 5mm requirement with margin for physics settling.

---

## Files Examined

- `src/pick_and_place.py` lines 260-430: `Cell.__init__` and `Cell.build()` table positioning logic
- `config/task.yaml`: `scene_geometry.table_z_offset_from_robot_base = -0.025`
- `config/workspace.yaml`: `table.position = [0.0, 0.0, 0.75]` (documented but unused)
- `config/workspace.yaml`: `robot.base_position = [0.0, -0.15, 0.800]`
- `docs/requirements.md`: Collision acceptance criteria and intended mounting design
- `.agents/investigation-persistent-collision.md`: Prior clearance analysis and step-by-step collision timing
- `.agents/investigation-532mm-home-error.md`: Measured 0.35mm base clearance after 10mm raise

---

## Recommended Next Action

**Implement Option 1** (fixed world table position) unless the owner explicitly confirms the table is the robot's physical mounting surface and base/table contact is functionally required.

Code change:
```python
# In Cell.build(), replace line ~407-410:
table_pos = self.workspace["table"]["position"]
self.disc(self.object_name(self.objects["table"]), self.geometry_cfg["table_radius"],
          self.geometry_cfg["table_height"],
          table_pos)
```

After rebuild, verify:
1. No startup collision through 10+ steps
2. Table top at Z=0.760m (visual check in GUI)
3. Robot base at Z=0.800m
4. Source/destination fixtures still reachable
5. Base/table separation ~40mm (visual check)

If base/table contact is required, **reject Option 1** and implement Option 3 with owner-provided geometry measurements.
