# System requirements — v0.1

## Confirmed task
- Pick one standard test tube from a fixed source position.
- Place it at a fixed destination position.

## Functional sequence
1. Initialize at home with gripper open.
2. Move to a safe approach pose above the tube.
3. Descend to grasp pose.
4. Close gripper and verify grasp.
5. Lift vertically.
6. Transfer to destination approach pose.
7. Descend and place tube.
8. Release and verify placement.
9. Retreat and return home.

## Provisional acceptance targets
- 27 successful transfers in 30 trials.
- Placement error target: under 5 mm.
- No unintended collisions in the validated task.
- Report actual measurements; do not claim targets as achieved results.

## Open design inputs
- Actual tube dimensions, mass, cap and material.
- Source and destination rack dimensions and slot geometry.
- Robot and gripper model available in installed CoppeliaSim.
- Required cycle time and placement tolerance from task owner.
