# UR5 read-only asset audit

## Capture context

- **Loaded scene:** `simulation/scenes/ur5_asset_audit.ttt`
- **Model root:** `/UR5` (handle `15`), object type `shape`, `modelBase=true`
- **Remote API:** ZeroMQ Remote API v2, object-oriented `sim-2`
- **Endpoint:** `127.0.0.1:24020`
- **Python client:** `coppeliasim-python 4.11.0.post2`
- **Interpreter:** Python 3.14.0
- **Inspection mode:** Read-only. The simulation was not started or stepped, and no object or joint properties were written.
- **Raw inventory:** [ur5_inventory.json](../results/robot_audit/ur5_inventory.json)

The scene API reported 37 scene objects: 7 cameras, 2 dummies, 1 force sensor, 6 joints, 4 lights, 1 script object, and 16 shapes. The UR5 model subtree contains 22 objects: 6 joints, 14 shapes, 1 script object, and 1 force sensor. No dummy object is a descendant of the UR5 model.

## Hierarchy and kinematic chain

The hierarchy below is the actual parent/child structure read from object `children` properties. `joint` and `link` names repeat; use full paths or handles to distinguish them. A `joint` entry is an actual joint object. A `shape` entry is a shape/mesh object, not a joint.

```text
UR5 [shape, model base, handle 15]
├── Script [scriptObject: simulation, handle 16]
├── link1_visible [shape, handle 17]
└── joint [joint 1, handle 18]
    └── link [shape, handle 19]
        ├── link2_visible [shape, handle 20]
        └── joint [joint 2, handle 21]
            └── link [shape, handle 22]
                ├── link3_visible [shape, handle 23]
                └── joint [joint 3, handle 24]
                    └── link [shape, handle 25]
                        ├── link4_visible [shape, handle 26]
                        └── joint [joint 4, handle 27]
                            └── link [shape, handle 28]
                                ├── link5_visible [shape, handle 29]
                                └── joint [joint 5, handle 30]
                                    └── link [shape, handle 31]
                                        ├── link6_visible [shape, handle 36]
                                        └── joint [joint 6, handle 32]
                                            └── link [shape, handle 33]
                                                ├── link7_visible [shape, handle 34]
                                                └── connection [forceSensor, handle 35]
```

The six actual joint objects form the articulated chain. The `link` and `linkN_visible` nodes are `shape` objects. In the captured properties, the `link` shapes and root `UR5` shape are hidden and non-collidable; the `link1_visible` through `link7_visible` shapes are visible, collidable, and measurable.

### Complete UR5 object paths

| Handle | Object type | Full path |
|---:|---|---|
| 15 | shape (model base) | `/UR5` |
| 16 | scriptObject | `/UR5/Script` |
| 17 | shape | `/UR5/link1_visible` |
| 18 | joint | `/UR5/joint` |
| 19 | shape | `/UR5/joint/link` |
| 20 | shape | `/UR5/joint/link/link2_visible` |
| 21 | joint | `/UR5/joint/link/joint` |
| 22 | shape | `/UR5/joint/link/joint/link` |
| 23 | shape | `/UR5/joint/link/joint/link/link3_visible` |
| 24 | joint | `/UR5/joint/link/joint/link/joint` |
| 25 | shape | `/UR5/joint/link/joint/link/joint/link` |
| 26 | shape | `/UR5/joint/link/joint/link/joint/link/link4_visible` |
| 27 | joint | `/UR5/joint/link/joint/link/joint/link/joint` |
| 28 | shape | `/UR5/joint/link/joint/link/joint/link/joint/link` |
| 29 | shape | `/UR5/joint/link/joint/link/joint/link/joint/link/link5_visible` |
| 30 | joint | `/UR5/joint/link/joint/link/joint/link/joint/link/joint` |
| 31 | shape | `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link` |
| 36 | shape | `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/link6_visible` |
| 32 | joint | `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint` |
| 33 | shape | `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint/link` |
| 34 | shape | `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint/link/link7_visible` |
| 35 | forceSensor | `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint/link/connection` |

The reported paths are reconstructed from runtime names and the parent/children relation. The v2 object property snapshots do not expose a separate full-path property.

## Joint inventory

The runtime returned six joint objects. All are `revolute`, non-cyclic, and currently report position and velocity `0.0`. The `mode` property is enum `jointMode`; value `5` maps to `dynamic` in the installed Python API. The separate `dynamics.ctrlMode` is enum `jointDynamicsCtrlMode`; value `8` maps to `position`.

`bounds` is the reported lower/upper bound pair. `maxVelAccelJerk` is the documented maximum velocity, acceleration, and jerk triple. Because these joints are revolute, the corresponding units are radians, radians/second, radians/second², and radians/second³.

| # | Handle | Full joint path | Joint type | Mode / dynamics control | Position / velocity | Cyclic / bounds (rad) | Max velocity / acceleration / jerk |
|---:|---:|---|---|---|---|---|---|
| 1 | 18 | `/UR5/joint` | revolute | dynamic / position | 0 / 0 | false / [-6.28318548, 6.28318548] | [1.57079637, 6.28318548, 6.28318548] |
| 2 | 21 | `/UR5/joint/link/joint` | revolute | dynamic / position | 0 / 0 | false / [-6.28318548, 6.28318548] | [1.57079637, 6.28318548, 6.28318548] |
| 3 | 24 | `/UR5/joint/link/joint/link/joint` | revolute | dynamic / position | 0 / 0 | false / [-6.28318548, 6.28318548] | [1.57079637, 6.28318548, 6.28318548] |
| 4 | 27 | `/UR5/joint/link/joint/link/joint/link/joint` | revolute | dynamic / position | 0 / 0 | false / [-6.28318548, 6.28318548] | [1.57079637, 6.28318548, 6.28318548] |
| 5 | 30 | `/UR5/joint/link/joint/link/joint/link/joint/link/joint` | revolute | dynamic / position | 0 / 0 | false / [-6.28318548, 6.28318548] | [1.57079637, 6.28318548, 6.28318548] |
| 6 | 32 | `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint` | revolute | dynamic / position | 0 / 0 | false / [-6.28318548, 6.28318548] | [1.57079637, 6.28318548, 6.28318548] |

These are values read from the loaded scene. This audit did not test joint actuation or validate these values against manufacturer specifications.

## Dummies and scripts

- No dummy objects occur in the UR5 model subtree.
- The other scene dummies are `/XYZCameraProxy` and `/DefaultLights`; both report `dummy.type=neutral`.
- `/UR5/Script` is a `scriptObject` with `scriptObject.type=simulation`. Its associated script is handle `1010084`, name `Script`, type `simulation`, language `lua`, enabled, and state raw value `0`.

## End-effector / flange interface candidates

- The terminal branch includes visible shape `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint/link/joint/link/link7_visible`.
- The terminal hidden `link` shape (handle `33`) has both `link7_visible` and force sensor `connection` as children. The sensor is at `/UR5/joint/link/joint/link/joint/link/joint/link/joint/link/joint/link/connection` (handle `35`). Its relative pose is `[0, 0, 0.01270002, 0, 0, 0, 1]`; its world pose was also captured in the JSON.
- The force sensor named `connection` is a **candidate** mount/tool interface based on its terminal hierarchy position and name, not a confirmed flange/TCP designation.
- No descendant is explicitly named `tool`, `toolTip`, `TCP`, `flange`, or gripper. No end effector is installed on the model in this scene.

## API inspection and limitations

The installed client was inspected locally, and live runtime documentation was queried before inventory calls:

- `scene.getObjects(options)` documents object type filtering and returned the scene object handles.
- `object.getProperties(options)` documents the `skipLarge` option and returned each object's property snapshot.
- `getPropertyInfo` identified `joint.mode` as enum `jointMode`, `dynamics.ctrlMode` as enum `jointDynamicsCtrlMode`, and provided readable metadata for the bounds and max-velocity/acceleration/jerk properties.

The runtime `getDescendants` calls failed with `sim-2.lua:223: attempt to index a number value (local 'target')`. The hierarchy was instead reconstructed recursively from the successfully fetched `children` handle arrays. The `getObjects(types=["script"])` query returned 82 script handles but omitted handle `1010084`, which is referenced by the UR5 Script object; the linked script was successfully inspected directly by that referenced handle. The documented `skipLarge=true` option omits large payloads; all properties returned by that query are preserved in the raw inventory.

## GUI follow-up required

- Confirm that `connection` is the intended tool-mount frame and inspect its axes/orientation in the scene.
- Verify the wrist flange/TCP location and offset convention before defining any end-effector frame.
- Inspect the model's joint axes, zero-position convention, and joint limits against the intended UR5 specification.
- Confirm whether each `linkN_visible` shape's collision geometry is suitable for later path/collision checks.
- Inspect the simulation script in the GUI before enabling or changing its behavior.
- Compare this UR5 against other available robot candidates before selecting it for the LabForge task.
