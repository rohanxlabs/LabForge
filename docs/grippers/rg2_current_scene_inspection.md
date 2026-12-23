# RG2 current-scene engineering inspection

## Capture and identity

- Captured through the existing `coppeliasim-python` 4.11.0.post2 Remote API v2 client at `127.0.0.1:24020`.
- Active scene: `simulation/scenes/rg2_controller_diagnostic.ttt`.
- Simulation state: stopped (`0`). The inspection used read-only scene API calls; it did not load a scene/model, change object properties or hierarchy, start/step the simulation, or send a motion command.
- `/RG2` is a shape marked `modelBase=true`. Its model acknowledgment credits On Robot ApS. The scene reports model metadata hash `4a083206c8f2910d`; that is not a file SHA and does not identify a particular `.ttm` by itself.
- The project copy `simulation/models/grippers/RG2_LabForge.ttm` and installed `CoppeliaSimEdu/models/components/grippers/RG2.ttm` are both 573,812 bytes and byte-identical. Both have SHA-256 `aa20eb867afeb81c376bdfab7ef39fa07f771b905fe9a36b206a60d42a1f92b4`.
- The earlier preparation record confirms that `RG2_LabForge.ttm` was loaded into this diagnostic scene after the copy was compared with the installed file. Together, that load record, root acknowledgment, and matching file hashes support the asset identity. The runtime `modelHash` alone is not used as proof.

The machine-readable snapshot, including current handles, all 13 joints, hierarchy, selected shape properties, mount transforms, embedded script, and one read-only geometry sample, is [rg2_current_scene_inspection_20261223.json](inventories/rg2_current_scene_inspection_20261223.json).

## Structure and mechanism

The original RG2 model contains 47 scene objects: 20 shapes, 13 joints, 8 dummies, 4 force sensors, 1 proximity sensor, and 1 script object. The current `/RG2` subtree has 54 objects because the diagnostic scene adds seven measurement dummies under the model. The 16 mm reference cylinder is a scene fixture outside the RG2 model.

The model has left and right articulated branches, visible link shapes, hidden touch-proxy shapes, and eight internal dummies forming four loop-closure pairs (center, left, right, and open/close). The dummies are linkage constraints; none is an external assembly mount.

All 13 joints report dynamic joint mode (raw `5`) and position `0` in this stopped scene. Six are revolute, five are prismatic, and two are spherical. Eleven are in free dynamic-control mode. The actuator and center linkage are the two controlled exceptions:

| Joint | Type | Control mode | Bounds |
| --- | --- | --- | --- |
| `/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint` | Prismatic | Velocity (raw `4`) | `[-0.0480, 0.0538] m` |
| `/RG2/prismJoint/centerAuxMass/centerJoint` | Prismatic | Custom (raw `16`) | `[-0.5, 0.5] m` |

The enabled embedded Lua script reads scene signal `RG2_open`. It sets the open/close joint target velocity to `+0.05 m/s` when the signal is nonzero and `-0.05 m/s` otherwise, with a `20 N` force setting. Its `centerJoint` callback follows `-openCloseJoint/2` with gain `20`, clamped to the callback velocity limit. Python should continue to control the signal and supervise measurements; it should not issue a competing joint command.

## Finger and geometry observations

The installed hierarchy places the left link on base-local `+X` and the right link on `-X`. The current closest-visible-mesh-point projection is **47.1955 mm**; the touch-proxy face projection is **47.1952 mm**. These are stopped-scene measurements, not a calibrated operating range or physical contact measurement.

The two visible `link1` mesh bounding dimensions are approximately `17.688 x 20.002 x 60.709 mm`, nearly identical. They are visible and collidable in this diagnostic scene but report `respondable=false`. The hidden touch proxies are approximately `4.500 x 20.004 x 29.502 mm`, with `collidable=false` and `respondable=true`. The diagnostic scene fixes the RG2 model root (`dynamics.dynamic=false`); its saved dynamics flags must not be assumed to be the final robot-mounted configuration.

An earlier bounded live cycle completed without crossing the 16 mm reference. Its closing gap was 26.37 mm and its minimum gap during reversal was 21.37 mm. Maximum measured left/right displacement difference was 2.68 mm. That evidence supports controlled motion, but not a calibrated 16 mm closure, symmetric travel, or a grasp.

## Mount interface

The current RG2 mount candidates are:

| Object | Type | Pose relative to `/RG2` | Interpretation |
| --- | --- | --- | --- |
| `/RG2/attachPoint` | Force sensor | `[0, 0, 0.1445, 0, 0, 0, 1]` | Candidate tool/mount frame, unconfirmed |
| `/RG2/attachProxSensor` | Proximity sensor | Same position and orientation as `attachPoint` | Sensor, not a mechanical mount |
| `/RG2/lowerUpperBaseConnection` | Force sensor | `[0, 0, 0.0205, 0, 0, 0, 1]` | Internal base connection |

The UR5 audit reports a terminal force sensor named `connection`, about `12.7 mm` from its parent link origin. Neither model has an external assembly dummy, and two force sensors with suggestive names do not establish compatible faces, axes, fasteners, or a correct tool offset. The UR5 is not present in the currently loaded scene, so no relative UR5–RG2 alignment was measured.

## Integration decision

The inspection is complete without changing the loaded scene. Before attaching the gripper, inspect both candidate frames and mating faces in the GUI, then create an explicit adapter or complementary assembly frames in a new UR5 integration scene. Validate the transform and collision clearance with the arm stopped before enabling motion. For a dynamic physical attachment, use a rigid dynamic link supported by the model rather than relying on ordinary parenting alone.
