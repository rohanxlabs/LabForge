# RG2 read-only engineering audit

## 1. Asset identification and capture

- **Loaded scene:** `simulation/scenes/gripper_asset_audit.ttt`
- **Model root:** `/RG2` (handle `15`), a shape with `modelBase=true`.
- **Identity evidence:** exact root name, model-base flag, and model acknowledgment crediting On Robot ApS and referring to an attached child script.
- **Matching installed model file:** `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\models\components\grippers\RG2.ttm` (573,812 bytes; SHA-256 `aa20eb867afeb81c376bdfab7ef39fa07f771b905fe9a36b206a60d42a1f92b4`).
- **Provenance caveat:** a matching named `RG2.ttm` exists, but the scene instance's `modelHash` does not independently prove that this exact file created it. Model hash: `8c21807650e33b92`.
- **Model subtree:** 47 objects: 20 shapes, 13 joints, 8 dummies, 4 force sensors, 1 proximity sensor, and 1 script object. The full scene reported 62 objects.
- **Capture:** ZeroMQ Remote API v2 / object-oriented sim-2, `coppeliasim-python` 4.11.0.post2, Python 3.14.0, endpoint `127.0.0.1:24020`.
- **Safety:** simulation state was stopped. No start, step, joint command, scene-object write, or hierarchy modification was performed.

## 2. Exact object hierarchy

`joint` nodes are actual joint objects. `shape` nodes are shapes/meshes, not joints. The `[1]` path suffix disambiguates the second same-named sibling and was verified using the installed `scene.getObject` method. Exact full paths, parent/child handles, relative transforms, and returned properties for all objects are in the [raw inventory](inventories/rg2_inventory.json).

```text
[15] RG2 (shape, model base) — /RG2
├── [16] Script (scriptObject) — /RG2/Script
├── [17] leftJoint (joint) — /RG2/leftJoint
│   └── [18] leftLink (shape)
│       ├── [19] leftJoint (joint)
│       │   └── [20] leftLink (shape)
│       │       ├── [21] leftLink1_visible (shape)
│       │       ├── [22] leftForceSensor (forceSensor)
│       │       │   └── [23] leftTouch (shape)
│       │       ├── [24] leftLoopDummyB (dummy)
│       │       └── [25] openCloseLoopDummyB (dummy)
│       └── [26] leftLink0_visible (shape)
├── [27] rightJoint (joint) — /RG2/rightJoint
│   └── [28] rightLink (shape)
│       └── [29] rightJoint (joint)
│           └── [30] rightLink (shape)
│               ├── [31] rightLink1_visible (shape)
│               ├── [32] rightForceSensor (forceSensor)
│               │   └── [33] rightTouch (shape)
│               ├── [34] rightLoopDummyB (dummy)
│               ├── [35] openCloseJoint (joint)
│               │   └── [36] openCloseLoopDummyA (dummy)
│               └── [37] centerLoopDummyB (dummy)
├── [39] leftJoint (joint) — /RG2/leftJoint[1]
│   └── [40] leftLink (shape)
│       ├── [41] leftJoint (joint)
│       │   └── [42] leftAuxMass (shape)
│       │       └── [43] leftJoint (joint)
│       │           └── [44] leftLoopDummyA (dummy)
│       └── [45] leftLink2_visible (shape)
├── [46] rightJoint (joint) — /RG2/rightJoint[1]
│   └── [47] rightLink (shape)
│       ├── [48] rightJoint (joint)
│       │   └── [49] rightAuxMass (shape)
│       │       └── [50] rightJoint (joint)
│       │           └── [51] rightLoopDummyA (dummy)
│       └── [52] rightLink2_visible (shape)
├── [53] baseVisible (shape)
├── [54] prismJoint (joint)
│   └── [55] centerAuxMass (shape)
│       └── [56] centerJoint (joint)
│           └── [57] centerLoopDummyA (dummy)
├── [58] attachPoint (forceSensor)
├── [59] attachProxSensor (proximitySensor)
└── [60] lowerUpperBaseConnection (forceSensor)
    └── [61] upperBase (shape)
```

## 3. Joint inventory

All 13 joints report `mode=dynamic` (raw enum `5`) and current position `0.0`. The separate dynamic control modes are shown below. Sim-2 `joint.bounds` and its deprecated `joint.interval` alias are lower/upper values. For finite, non-cyclic limits, the calculated legacy-equivalent range is `upper - lower`; the actual sim-1 `getJointInterval` was not called.

| Handle | Full path | Type | Control | Cyclic | Raw sim-2 bounds `[lower, upper]` | Calculated legacy `[lower, range]` | Max velocity / acceleration / jerk |
|---:|---|---|---|---|---|---|---|
| 17 | `/RG2/leftJoint` | revolute | free | no | `[-0.95993108, 0.43633229]` rad | `[-0.95993108, 1.39626336]` rad | `[6.28318548, 6.28318548, 6.28318548]` |
| 27 | `/RG2/rightJoint` | revolute | free | no | `[-0.43633232, 0.95993105]` rad | `[-0.43633232, 1.39626336]` rad | `[6.28318548, 6.28318548, 6.28318548]` |
| 39 | `/RG2/leftJoint[1]` | revolute | free | yes | `{}`; alias `[-pi, pi]` | unknown (cyclic) | `[6.28318548, 6.28318548, 6.28318548]` |
| 46 | `/RG2/rightJoint[1]` | revolute | free | yes | `{}`; alias `[-pi, pi]` | unknown (cyclic) | `[6.28318548, 6.28318548, 6.28318548]` |
| 54 | `/RG2/prismJoint` | prismatic | free | no | `[-0.5, 0.5]` m | `[-0.5, 1.0]` m | `[10.0, 6.28318548, 6.28318548]` |
| 19 | `/RG2/leftJoint/leftLink/leftJoint` | revolute | free | yes | `{}`; alias `[-pi, pi]` | unknown (cyclic) | `[6.28318548, 6.28318548, 6.28318548]` |
| 29 | `/RG2/rightJoint/rightLink/rightJoint` | revolute | free | yes | `{}`; alias `[-pi, pi]` | unknown (cyclic) | `[6.28318548, 6.28318548, 6.28318548]` |
| 41 | `/RG2/leftJoint[1]/leftLink/leftJoint` | prismatic | free | no | `[-0.5, 0.5]` m | `[-0.5, 1.0]` m | `[10.0, 6.28318548, 6.28318548]` |
| 48 | `/RG2/rightJoint[1]/rightLink/rightJoint` | prismatic | free | no | `[-0.5, 0.5]` m | `[-0.5, 1.0]` m | `[10.0, 6.28318548, 6.28318548]` |
| 56 | `/RG2/prismJoint/centerAuxMass/centerJoint` | prismatic | custom | no | `[-0.5, 0.5]` m | `[-0.5, 1.0]` m | `[0.0799999982, 6.28318548, 6.28318548]` |
| 35 | `/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint` | prismatic | velocity | no | `[-0.0480000004, 0.0538000017]` m | `[-0.0480000004, 0.1018000022]` m | `[0.1099999994, 6.28318548, 6.28318548]` |
| 43 | `/RG2/leftJoint[1]/leftLink/leftJoint/leftAuxMass/leftJoint` | spherical | free | yes | `{}`; alias `[0, pi]` | unknown (cyclic) | `[0.0, 6.28318548, 6.28318548]` |
| 50 | `/RG2/rightJoint[1]/rightLink/rightJoint/rightAuxMass/rightJoint` | spherical | free | yes | `{}`; alias `[0, pi]` | unknown (cyclic) | `[0.0, 6.28318548, 6.28318548]` |

For revolute joints the max values are angular; for prismatic joints they are linear. The JSON preserves unrounded API values and raw property snapshots. No joint reported dependent mode; no dependency master/reference was returned. `dependency_parameters=[0,1]` alone does not establish a mimic relationship.

## 4. Finger actuation and linkage

**Direct observations**

- The model-named left and right branches contain `leftTouch` and `rightTouch` proxy shapes.
- All eight dummies report `dummy.type=dynLoopClosure`; reciprocal links form four pairs: center (`57<->37`), left (`24<->44`), right (`34<->51`), and open/close (`25<->36`). Their assembly tags are `*`.
- `/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint` is prismatic, in dynamic velocity-control mode, at position `0.0`, with bounds `[-0.0480000004, 0.0538000017]` m.
- `/RG2/prismJoint/centerAuxMass/centerJoint` is prismatic in custom-control mode.
- The installed v2 runtime documents `joint.setTargetVelocity(targetVelocity, options={})` for a non-spherical joint in dynamic velocity-control mode. Its documentation was queried for `openCloseJoint`; the method was **not invoked**.
- A Lua child script object named `Script` exists and is marked enabled, but was `unloaded` while simulation was stopped. `script.getFunctions()` exposed no remote functions.

**Interpretation (not motion-tested):** `openCloseJoint` is the strongest primary actuator candidate due to its velocity-control mode and connection to the opposite side through a reciprocal loop-closure pair. Loop closures indicate linked internal mechanism, not a reported dependent/mimic setting. The exact kinematic relationship and whether both fingers move symmetrically remain **unknown** without motion or source-script review. A low-level joint command path is documented, but no high-level open/close function or working gripper-control behavior is established.

## 5. Gripping geometry

Values describe the stopped scene and model geometry, not real-world RG2 specifications:

| Quantity | Finding | Classification |
|---|---|---|
| Current left/right touch-proxy centers along world X | `51.6956 mm` apart | DIRECTLY MEASURED positions; separation CALCULATED |
| Current clear gap between projected proxy X bounds | `47.1952 mm` | CALCULATED from measured transforms and model dimensions; approximate |
| Each hidden touch-proxy shape dimensions (X x Y x Z) | `4.5004 x 20.0042 x 29.5018 mm` | DIRECTLY MEASURED model dimensions |
| Visible finger link mesh bounding dimensions (local X x Y x Z) | `left/right link0`: about `20.60 x 28.53 x 74.56 mm`; `link1`: `17.69 x 20.00 x 60.71 mm`; `link2`: `10.01 x 20.00 x 64.75 mm` | DIRECTLY MEASURED per-shape dimensions; not a total assembled finger length |
| Proxy visibility/collision | hidden and non-collidable | Directly observed properties |
| Inner gripping surface orientation | opposing faces approximately along world +/-X | APPROXIMATED; confirm in GUI |
| Overall assembled finger length or width | UNKNOWN as one scalar | Articulated per-link bounds cannot be treated as a continuous length or a single finger width |
| Minimum/maximum theoretical jaw opening | UNKNOWN | No kinematic solution or motion sweep |
| `openCloseJoint` travel | `101.8 mm` | CALCULATED from bounds; this is joint travel, **not** jaw opening |

The proxies' dimensions and projected gap do not establish actual mesh contact geometry or an operating opening range.

## 6. Script and control interface

`/RG2/Script` references a Lua simulation script (handle `1010101`). It is marked enabled but was unloaded in the stopped scene. The v2 script function query returned an empty list; script source behavior was not established. The joint supports a documented low-level v2 `setTargetVelocity` method, but no command was sent and no movement response was tested. Treat an application-level open/close API and any script-based synchronization as unverified.

## 7. Mounting interface

- Root is a shape/model base, not a dummy; root assembly tag was unavailable (`UNKNOWN`).
- No RG2 assembly-mount dummy was found. All eight dummies are internal loop closures.
- `/RG2/attachPoint` is a force sensor at model-relative pose `[0, 0, 0.1444999874, 0, 0, 0, 1]`; it is only a possible interface candidate, not a confirmed flange/TCP or assembly dummy.
- `/RG2/attachProxSensor` is a ray proximity sensor at the same relative pose.
- `/RG2/lowerUpperBaseConnection` is a force sensor at relative Z `0.0204999987 m`.
- The UR5 audit found no assembly dummy either; its terminal `connection` object is a force sensor. Matching sensor type/name does not prove compatible mating geometry, frames, or fastening.

**Assessment:** no complementary assembly-dummy pair exists in the inspected UR5 and RG2 trees. A deliberate custom mount or adapter is likely, but whether a physical adapter is strictly required cannot be decided from these API properties. Inspect flange faces, axes, fasteners, and dimensions in the GUI. No assembly was performed.

## 8. Comparison with the UR5

| Property | UR5 | RG2 |
|---|---|---|
| Audited subtree | 22 objects | 47 objects |
| Actual joints | 6 revolute, dynamic position-control | 13: 6 revolute, 5 prismatic, 2 spherical; 1 velocity-control, 1 custom-control, 11 free; none dependent |
| Candidate interface | Terminal force sensor `connection` | Force sensor `attachPoint`, relative Z `0.1445 m` |
| Assembly dummy in model subtree | None | None; 8 internal loop-closure dummies |
| Confirmed compatible assembly pair | None found | None found |

See the [UR5 asset audit](../robot_asset_audit.md). RG2 is **not** selected as the final gripper.

## 9. Known API and audit limitations

- `scene.getDescendants` had previously failed in this runtime; the hierarchy was reconstructed recursively from tested `children` properties.
- `scene.getObject` documents a zero-based `index` option, and `[1]` paths were verified for duplicate siblings. All 47 inventory paths were resolved to their original handles in a read-only live check.
- Sim-2 `joint.bounds` is documented as `[lower, upper]`. Deprecated sim-2 `joint.interval` is an alias migrated to `bounds`, not the legacy sim-1 `getJointInterval` `[cyclic, [lower, range]]`. The JSON preserves raw values and separately calculates `upper-lower` only for finite bounds.
- The audit did not evaluate script source, simulate the linkage, inspect mesh contact surfaces, sweep joints, or test an assembly.
- Relative transforms are measurements from this scene; they do not certify manufacturing dimensions or compatibility.

## 10. GUI inspection and testing still required

1. Inspect `attachPoint`, UR5 `connection`, axes, mating faces, hole patterns, fasteners, and scale; determine an interface design.
2. Inspect the RG2 script source and intended model-control workflow without enabling movement.
3. Confirm which finger shapes provide physical contact/collision surfaces and inspect their inner-face geometry.
4. Only after separate approval, validate linkage direction, symmetry, opening limits, contact behavior, and the control interface in a controlled simulation test.
5. Do not treat the proxy gap or actuator travel as a manufacturer-rated opening range.

This audit ends at read-only inventory; it does not select, mount, or actuate a gripper.

Functional motion and linkage characterization for this model continues in [the RG2 functional test report](rg2_functional_test.md).
