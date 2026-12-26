# Stage 0.3 Live Test Approval

**Date**: 2026-01-26  
**Approval**: GRANTED by owner  
**Commit**: `3ad4eff` - Stage 0.3: Add dynamic clearance diagnostic

## Approved Tests

### Test 1: Single Scene Measurement (LabForge_1.ttt)
**Status**: Approved for execution  
**Purpose**: Measure link3/table clearance during startup steps in LabForge_1.ttt

### Test 2: Comparison Measurement (phase1-validation.ttt vs LabForge_1.ttt)
**Status**: Approved for execution after Test 1 analysis  
**Purpose**: Compare clearance behavior between Phase 2 success scene and WP5 failure scene

## Pre-Execution Checklist

Before running tests, verify:

- [ ] CoppeliaSim Edu 4.11 is running
- [ ] ZMQ Remote API endpoint is available on port 24020
- [ ] Empty scene is loaded in CoppeliaSim (or CoppeliaSim is in stopped state)
- [ ] Python virtual environment is activated
- [ ] Working directory is `e:\Projects\LabForge`
- [ ] Git working tree is clean (commit `3ad4eff`)

## Test 1 Execution Commands

```powershell
# Generate timestamp for log filename
$timestamp = Get-Date -Format "yyyyMMdd_HHmmss"

# Execute Test 1
python src/pick_and_place.py `
  --measure-startup-clearance `
  --scene-file simulation/scenes/LabForge_1.ttt `
  > "results/clearance_LabForge_1_$timestamp.log" 2>&1

# Check exit code
Write-Host "Exit code: $LASTEXITCODE"

# Display log location
Write-Host "Log saved: results/clearance_LabForge_1_$timestamp.log"
```

**Alternative (single line)**:
```powershell
python src/pick_and_place.py --measure-startup-clearance --scene-file simulation/scenes/LabForge_1.ttt > results/clearance_LabForge_1_$(Get-Date -Format "yyyyMMdd_HHmmss").log 2>&1
```

## Test 2 Execution Commands (After Test 1 Analysis)

```powershell
# Generate timestamp for log filename
$timestamp = Get-Date -Format "yyyyMMdd_HHmmss"

# Execute Test 2 (comparison)
python src/pick_and_place.py `
  --measure-startup-clearance `
  --scene-file results/phase1-validation.ttt `
  --compare-scene simulation/scenes/LabForge_1.ttt `
  > "results/clearance_comparison_$timestamp.log" 2>&1

# Check exit code
Write-Host "Exit code: $LASTEXITCODE"

# Display log location
Write-Host "Log saved: results/clearance_comparison_$timestamp.log"
```

## Expected Behavior

### Success Case
- Exit code: 0
- Log contains clearance measurements for each step
- Either:
  - Joints stabilize without collision (clearance remains positive), OR
  - Negative clearance is detected before collision, OR
  - Collision is detected at step N (expected step 3 for LabForge_1.ttt)

### Failure Case
- Exit code: 1
- Log contains error message and traceback
- Possible failures:
  - Cannot locate required objects (handle lookup fails)
  - Bounding box measurement fails
  - Simulation fails to start
  - Remote API connection fails

## Post-Test Actions

After Test 1 completes:

1. **Verify log file exists** under `results/clearance_LabForge_1_*.log`
2. **Examine log contents**:
   - Look for initial clearance value
   - Look for per-step measurements
   - Look for "NEGATIVE CLEARANCE detected at step N"
   - Look for "COLLISION detected at step N"
   - Look for final status (success/failure)
3. **Report back** with:
   - Exit code
   - Initial clearance value
   - Step at which clearance became negative (if any)
   - Step at which collision occurred (if any)
   - Full log file path

After Test 2 completes (if executed):

1. **Verify log file exists** under `results/clearance_comparison_*.log`
2. **Examine log contents** for both scenes
3. **Compare**:
   - Initial clearance: phase1-validation.ttt vs LabForge_1.ttt
   - Final state: phase1-validation.ttt (expected success) vs LabForge_1.ttt (expected collision)
4. **Report back** with comparison findings

## Safety Notes

- Tests are **read-only diagnostics** - no scene modifications, no configuration changes
- Tests measure existing state without motion commands beyond startup settling
- Safe to execute multiple times
- Logs are append-only under `results/` directory
- CoppeliaSim simulation will be started and stopped by the script

## Approval Record

- **Approved by**: Owner
- **Approved date**: 2026-01-26
- **Approval scope**: Test 1 and Test 2 execution
- **Commit tested**: `3ad4eff`

---

**Proceed with Test 1 execution. Report results when complete.**
