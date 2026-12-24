# LabForge — Project Architecture & Implementation Plan

> **Project:** LabForge — Test-Tube Pick-and-Place Robot
> **Document:** System plan, software architecture, simulator integration, and build roadmap
> **Status:** Initial engineering plan
> **Development environment:** Windows 11, VS Code, Python, CoppeliaSim
> **Control style:** Code-first; operate the simulated robot from the VS Code terminal

---

## 1. Project objective

Build a code-controlled robotic pick-and-place system in CoppeliaSim. The robot must pick **one standard test tube** from a fixed source position and place it at a fixed destination position.

The intended operating experience is:

1. Open the LabForge project in VS Code.
2. Open the LabForge scene in CoppeliaSim.
3. Run a command in the VS Code terminal.
4. Python connects to CoppeliaSim.
5. Python checks that the required scene objects and robot joints are available.
6. The task controller plans and executes the pick-and-place sequence.
7. CoppeliaSim displays the robot movement and simulates the scene.
8. Python reads back the simulation state, checks the result, and records the run.

The first milestone is a **reliable, repeatable simulation**, not a real laboratory robot. Real hardware control is outside the initial scope.

## 2. Confirmed scope and provisional assumptions

### Confirmed project requirements

| Item | Decision |
|---|---|
| Task | Pick and place |
| Object count | One test tube |
| Object type | Standard laboratory test tube |
| Source | Fixed position |
| Destination | Fixed position |
| Development | VS Code + Python |
| Simulation | CoppeliaSim |
| Operator interface | VS Code terminal |
| Build approach | Design first, implement in stages, validate each stage |

### Provisional assumptions — verify before final scene dimensions

The starter configuration contains example dimensions and coordinates so the project can be structured and validated. They are **not final engineering measurements**.

| Parameter | Current placeholder | Required action |
|---|---:|---|
| Tube length | 100 mm | Confirm chosen tube |
| Tube outside diameter | 16 mm | Confirm chosen tube |
| Tube orientation | Vertical | Confirm scene/grasp design |
| Tube mass | 10 g | Replace with measured or sourced value |
| Robot model | UR5 used by the prototype | Validate the joint map, reach, collision geometry, and tool frame before treating it as final |
| Gripper model | RG2 used by the prototype | Resolve observed asymmetry/collision concerns and validate a contact grasp before treating it as final |
| Source/destination coordinates | Provisional YAML values | Finalize after robot selection and workspace layout |
| Physics engine | CoppeliaSim; workcell physics settings not baselined | Record settings and validate contact behaviour |

The UR5 and RG2 have been audited and used in a prototype, but their suitability for the final workcell is not yet approved. Keep model paths, frames, and dimensions provisional until runtime checks and workcell measurements confirm them.

## 3. System architecture at a glance

LabForge is split into four main layers.

```text
┌──────────────────────────────────────────────────────────────┐
│                    OPERATOR / VS CODE                         │
│                                                              │
│  PowerShell terminal                                          │
│  python -m src.cli doctor                                     │
│  python -m src.cli status                                     │
│  python -m src.cli pick-place                                 │
└────────────────────────────┬─────────────────────────────────┘
                             │ command-line arguments
                             ▼
┌──────────────────────────────────────────────────────────────┐
│                    PYTHON APPLICATION                         │
│                                                              │
│  CLI                                                          │
│   └── Application / command handlers                          │
│        ├── Configuration loader                               │
│        ├── Task controller (pick-and-place state machine)     │
│        ├── Robot-arm interface                                │
│        ├── Gripper interface                                  │
│        ├── Motion / waypoint planner                          │
│        ├── Scene and object validation                        │
│        ├── Result verification                                │
│        └── Logging and run reports                            │
└────────────────────────────┬─────────────────────────────────┘
                             │ Python Remote API client
                             │ ZeroMQ Remote API v2
                             ▼
┌──────────────────────────────────────────────────────────────┐
│                 COPPELIASIM CONNECTION                        │
│                                                              │
│  Connection/session adapter                                   │
│  Scene adapter                                                │
│  Simulation control                                           │
│  Object and joint access                                      │
│  Synchronized simulation stepping                             │
└────────────────────────────┬─────────────────────────────────┘
                             │ ZeroMQ interface
                             ▼
┌──────────────────────────────────────────────────────────────┐
│                    COPPELIASIM SCENE                          │
│                                                              │
│  Robot arm + joints + end effector                            │
│  Gripper + finger joints                                      │
│  Test tube                                                    │
│  Source fixture                                               │
│  Destination fixture                                          │
│  Table / floor / environment                                  │
│  Collision objects and optional sensors                      │
│                                                              │
│  Physics, rendering, collisions, and simulated object motion  │
└──────────────────────────────────────────────────────────────┘
```

### Responsibility boundaries

| Component | Owns this responsibility | Does not own |
|---|---|---|
| VS Code terminal | Starts commands and displays output | Robot kinematics or physics |
| Python CLI | Parses commands and options | Directly drawing the robot scene |
| Task controller | Decides the order of task actions and handles failures | Simulating rigid-body physics |
| Robot interface | Commands arm motion and reads joint/tool state | Choosing the overall task sequence |
| Gripper interface | Opens/closes gripper and reports its state | Planning the arm's full route |
| Motion planner | Produces safe joint/Cartesian waypoints or trajectories | Owning the simulator connection |
| CoppeliaSim adapter | Translates application requests into simulator API calls | Deciding the business logic of pick-and-place |
| CoppeliaSim | Renders the scene and calculates simulated motion, contact, and physics | Choosing when the application should start a task |
| Configuration files | Store adjustable parameters and object paths | Execute Python logic |
| Tests and reports | Check behaviour and preserve evidence | Control the robot during normal operation |

**Important design rule:** Task logic must not be scattered throughout terminal command handlers or simulator-specific calls. The task controller calls stable Python interfaces; those interfaces use the CoppeliaSim adapter. This keeps the task logic easier to test and makes a future simulator or hardware adapter more practical.

## 4. How the terminal will control the simulation

### 4.1 Connection method

Use **CoppeliaSim ZeroMQ Remote API version 2** for the installed CoppeliaSim Edu 4.11 environment.

The official version 2 documentation describes external control of a running CoppeliaSim instance, including simulation start, pause/stop, scene access, and synchronized stepping. Its current Python client installation is:

```powershell
python -m pip install coppeliasim-python
```

The installed simulator is CoppeliaSim Edu 4.11. Its installation includes the ZeroMQ Remote API v2 server add-on, and the project environment has `coppeliasim-python` 4.11.0.post2 installed. The v2 Python client requires **Python 3.12 or newer** and is declared in `requirements.txt`.

The ZeroMQ protocol is the transport. Remote API versions 1 and 2 are different API/client generations carried over that transport: version 1 exposes the function-oriented `sim-1` API, while version 2 exposes the object-oriented `sim-2` API. CoppeliaSim 4.11 introduced `sim-2` and uses its Python wrapper by default. Use only `coppeliasim-python` with the v2 object-oriented interface; do not mix it with the deprecated `coppeliasim-zmqremoteapi-client` version-1 client.

Official documentation:
- [ZeroMQ Remote API, version 2](https://manual.coppeliarobotics.com/zmqRemoteApi2Overview.html)
- [CoppeliaSim simulation and stepping mode](https://manual.coppeliarobotics.com/simulation.html)
- [Accessing scene objects programmatically](https://manual.coppeliarobotics.com/accessingSceneObjects.html)

Do not mix version 1 examples and version 2 examples in the same client implementation. The connection adapter will hide the selected API behind one internal interface. The installed version and asset inventory are recorded in `docs/asset_audit.md`; exact revision confirmation and Model Browser inspection remain pending.

### 4.2 Runtime connection sequence

```text
User opens CoppeliaSim
        │
        ▼
User opens the LabForge .ttt scene
        │
        ▼
CoppeliaSim Remote API v2 service is available
        │
        ▼
User opens the LabForge folder in VS Code
        │
        ▼
User activates the project's Python environment
        │
        ▼
Terminal command starts the Python CLI
        │
        ▼
CLI loads YAML configuration
        │
        ▼
Connection adapter connects to CoppeliaSim
        │
        ▼
Python validates scene objects and robot joints
        │
        ├── Validation failed ──► Print clear error; do not move
        │
        ▼
Task controller receives the requested task
        │
        ▼
Robot and gripper interfaces issue commands
        │
        ▼
CoppeliaSim advances the simulation
        │
        ▼
Python reads positions / states / task evidence
        │
        ▼
Task result is verified and written to results/
        │
        ▼
Connection is closed cleanly
```

### 4.3 Synchronous stepping

For task execution and testing, prefer **stepping (synchronous) mode** where the Python application controls when the next simulation step occurs.

Why this matters:

- Python can send a command and advance the simulation in a controlled way.
- State checks can be performed at defined points.
- Tests are easier to reproduce.
- The application can wait for a motion condition or timeout rather than relying on arbitrary sleep durations.

The exact stepping calls will be implemented against the installed API v2 client and verified with a minimal connection test before robot motion is added.

### 4.4 What must be running

For the initial workflow:

- CoppeliaSim must be open.
- The LabForge scene must be loaded.
- The required Remote API service/add-on must be enabled and reachable.
- The Python virtual environment must be active.
- The configured host and port must match the CoppeliaSim service.

The initial design will **not silently launch or replace the user's simulator process**. We first make connection to an already-open simulator reliable. Automated simulator launch and scene loading can be added later as a separate feature.

## 5. CoppeliaSim scene design

CoppeliaSim owns the 3D scene, robot model, simulated joints, object contact, rendering, and physics.

### 5.1 Planned scene contents

```text
LabForgeScene
│
├── Environment
│   ├── Ground
│   └── WorkTable
│
├── Robot
│   ├── Base
│   ├── Arm joints and links
│   ├── EndEffector
│   └── ToolTip / TCP
│
├── Gripper
│   ├── LeftFinger
│   ├── RightFinger
│   └── Finger joints / gripper control objects
│
├── Workcell
│   ├── SourceFixture
│   ├── SourcePickTarget
│   ├── DestinationFixture
│   └── DestinationPlaceTarget
│
├── Objects
│   └── TestTube
│
└── Sensors (later phase)
    ├── VisionSensor
    └── Optional proximity / force sensing
```

This is a **logical hierarchy proposal**, not a claim that these exact objects already exist. The actual tree and object aliases will be adapted to the selected robot and gripper assets.

### 5.2 Asset-selection gate

Before scene-generation code is written, inspect the Model Browser installed on this laptop.

For each candidate robot, record:

- Exact model name and source/category in the Model Browser
- Degrees of freedom
- Joint names and joint types
- Joint limits and movement mode
- Reach and physical dimensions
- End-effector/tool mounting point
- Whether the model includes a controller or example scene
- Whether it can be controlled through the chosen Remote API
- Licensing or attribution requirements, where applicable

For each candidate gripper, record:

- Exact model name
- Finger count and opening range
- Actuated joint(s)
- How the fingers are coupled or controlled
- Whether the gripper can attach or physically hold the test tube
- Mounting compatibility with the selected robot

**Selection rule:** choose the available arm and gripper based on compatibility and reachable workspace, not on the assumption that a particular brand/model is installed.

### 5.3 Scene object naming contract

Python needs stable paths or aliases to find objects. After selecting assets, define a scene contract in configuration.

Example logical names:

| Logical role | Example scene path / key |
|---|---|
| Robot base | `/LabForge/Robot` |
| Robot joints | Configured list of actual joint paths |
| Tool centre point | `/LabForge/Robot/ToolTip` |
| Gripper | `/LabForge/Gripper` |
| Left finger joint | Actual selected-model path |
| Right finger joint | Actual selected-model path |
| Test tube | `/LabForge/Objects/TestTube` |
| Source target | `/LabForge/Workcell/SourcePickTarget` |
| Destination target | `/LabForge/Workcell/DestinationPlaceTarget` |

These paths are examples only. We will replace them with the exact paths/aliases in the real scene. The application should fail clearly if a required object cannot be found; it must not guess another object with a similar name.

## 6. Python application architecture

The existing starter project provides the initial configuration and package scaffold. The following is the **target structure as implementation grows**; files shown here are planned additions, not all files already present.

```text
LabForge/
│
├── PLAN.md
├── README.md
├── requirements.txt
├── .env.example
│
├── config/
│   ├── project.yaml
│   ├── workspace.yaml
│   ├── test_tube.yaml
│   ├── robot_config.yaml
│   ├── simulator.yaml          # API host, port, connection options
│   ├── scene_objects.yaml      # exact object paths and joint paths
│   ├── motion.yaml             # speed, acceleration, clearance, tolerances
│   └── task.yaml               # source, destination, task parameters
│
├── docs/
│   ├── requirements.md
│   ├── architecture.md
│   ├── asset_audit.md
│   ├── scene_contract.md
│   ├── test_strategy.md
│   └── decisions.md
│
├── simulation/
│   ├── scenes/
│   │   └── LabForge.ttt
│   └── models/
│       ├── robot/
│       ├── gripper/
│       └── fixtures/
│
├── scene_builder/
│   ├── README.md
│   └── build_scene.py           # add after asset and API audit
│
├── src/
│   ├── __init__.py
│   ├── cli.py                   # terminal entry point
│   ├── app.py                   # application composition / command execution
│   ├── config/
│   │   └── loader.py
│   ├── coppeliasim/
│   │   ├── client.py            # connect / disconnect
│   │   ├── simulation.py        # start / pause / stop / step
│   │   ├── scene.py             # load or validate scene
│   │   └── objects.py           # object lookup and handle registry
│   ├── robot/
│   │   ├── arm.py               # arm-level commands
│   │   ├── joints.py            # joint mapping and state
│   │   └── state.py
│   ├── gripper/
│   │   ├── driver.py            # open / close
│   │   └── state.py
│   ├── motion_planning/
│   │   ├── waypoints.py
│   │   ├── planner.py
│   │   └── validation.py
│   ├── task_controller/
│   │   ├── states.py
│   │   ├── pick_place.py
│   │   └── verification.py
│   ├── perception/              # later: camera and object detection
│   └── utils/
│       ├── logging_config.py
│       └── units.py
│
├── tests/
│   ├── unit/
│   ├── integration/
│   └── scenarios/
│
├── results/
│   ├── logs/
│   ├── reports/
│   └── run_data/
│
└── media/
    ├── screenshots/
    └── videos/
```

### 6.1 Module contracts

| Module | Main public responsibility |
|---|---|
| `cli.py` | Accept `doctor`, `connect`, `status`, `home`, `pick-place`, `stop`, and test commands |
| `app.py` | Construct services and execute a requested use case |
| `config/loader.py` | Load and validate all YAML settings |
| `coppeliasim/client.py` | Own the Remote API connection lifecycle |
| `coppeliasim/simulation.py` | Expose start, pause, stop, and step operations |
| `coppeliasim/objects.py` | Resolve configured scene object paths and check required objects |
| `robot/arm.py` | Expose high-level arm functions without leaking API calls to the task controller |
| `gripper/driver.py` | Expose gripper open/close and state checks |
| `motion_planning/` | Generate and validate approach, lift, transfer, and retreat paths |
| `task_controller/pick_place.py` | Execute the pick-and-place state machine |
| `task_controller/verification.py` | Decide whether the tube was placed within the configured tolerance |
| `perception/` | Add camera-driven detection only after fixed-target operation works |
| `tests/` | Test logic separately from full simulator integration |

### 6.2 Dependency direction

Keep dependencies flowing in one direction:

```text
CLI
 └── Application
      ├── Task controller
      │    ├── Robot interface
      │    ├── Gripper interface
      │    ├── Motion planner
      │    └── Verification
      ├── Configuration
      └── CoppeliaSim adapters
```

The task controller should depend on the robot/gripper interfaces, not on low-level Remote API method names. Only the CoppeliaSim adapter should know the details of the chosen API client.

## 7. Configuration and coordinate conventions

Put changeable values in `config/`, not scattered through Python source.

### 7.1 Configuration responsibilities

| File | Contains |
|---|---|
| `project.yaml` | Project identity and global settings |
| `workspace.yaml` | Table, robot base, source, destination, and target poses |
| `test_tube.yaml` | Tube geometry, mass, orientation, grasp region |
| `robot_config.yaml` | Selected model, degrees of freedom, joint limits, tool frame |
| `simulator.yaml` | Remote API host, port, connection timeout, stepping preference |
| `scene_objects.yaml` | Exact scene paths/aliases for robot, joints, gripper, tube, and targets |
| `motion.yaml` | Speed/acceleration limits, waypoint clearances, tolerances and timeouts |
| `task.yaml` | Task sequence options and verification requirements |

### 7.2 Units and frames

Adopt one internal convention throughout the Python code:

- Distance: metres
- Angles: radians
- Time: seconds
- Mass: kilograms
- World positions: `[x, y, z]`
- Orientation: use an explicitly documented representation; do not mix Euler angles and quaternions silently

Every pose must state which reference frame it belongs to: world, robot base, tool centre point, or an object-local frame. Coordinate conversions belong in a dedicated utility, not duplicated throughout the task controller.

## 8. Pick-and-place task behaviour

### 8.1 Intended sequence

```text
CHECK_SCENE
    │
    ▼
CONNECT_AND_VALIDATE
    │
    ▼
HOME
    │
    ▼
MOVE_TO_PRE_PICK
    │
    ▼
APPROACH_TUBE
    │
    ▼
ALIGN_GRIPPER
    │
    ▼
CLOSE_GRIPPER
    │
    ▼
VERIFY_GRASP
    │
    ▼
LIFT_CLEAR
    │
    ▼
TRANSFER_TO_DESTINATION
    │
    ▼
APPROACH_PLACE
    │
    ▼
LOWER_TUBE
    │
    ▼
OPEN_GRIPPER
    │
    ▼
VERIFY_PLACEMENT
    │
    ▼
RETREAT
    │
    ▼
RETURN_HOME
    │
    ▼
RECORD_SUCCESS
```

Any failure transitions to an error/abort path. A failed validation must prevent movement.

### 8.2 State-machine rules

The task controller should explicitly track states such as:

- `IDLE`
- `CONNECTING`
- `SCENE_VALIDATION`
- `READY`
- `HOMING`
- `APPROACHING_SOURCE`
- `GRASPING`
- `VERIFYING_GRASP`
- `LIFTING`
- `TRANSFERRING`
- `PLACING`
- `VERIFYING_PLACEMENT`
- `RETREATING`
- `COMPLETED`
- `ABORTED`
- `ERROR`

Each state must define:

1. Entry conditions.
2. Action to perform.
3. Condition for success.
4. Timeout or failure condition.
5. Next state.

This makes it clear where a run failed and prevents one long function from hiding errors.

### 8.3 Motion strategy — build in levels

**Level 1: validated joint motion**

- Read the real robot joint configuration.
- Move to a safe home pose.
- Test individual joints and a small set of safe joint targets.
- Establish a working tool frame and reachable workspace.

**Level 2: fixed waypoints**

- Define source and destination approach poses.
- Move to pre-grasp, grasp, lift, transfer, place, and retreat waypoints.
- Validate joint limits and collision clearance.
- Use controlled joint position commands and motion limits supported by the selected model.

**Level 3: inverse kinematics (IK)**

- Add IK to solve tool poses in Cartesian space.
- Validate reachable poses before execution.
- Keep the selected robot's actual joint configuration and tool frame as the source of truth.

**Level 4: collision-aware path planning**

- Add a supported planner, such as the available CoppeliaSim planning facilities, only after basic motion works.
- Check for collisions with the table, fixtures, robot links, and other scene objects.
- Compare planned paths with actual simulated movement.

Do not start by adding every advanced planning feature at once. First establish a correct arm, coordinate frames, joint mapping, and safe basic movement.

## 9. Grasping strategy

A test tube is narrow and can slip or collide with the gripper. Grasping must be treated as its own engineering task.

### Stage A — controlled attachment for functional validation

For the first end-to-end demonstration, use a clearly documented simulator attachment/constraint method after the gripper reaches the intended grasp pose. This allows us to validate the terminal-to-simulator connection, task sequence, and source-to-destination logic without confusing those problems with detailed contact physics.

The test must still check that:

- The gripper reached the intended grasp pose.
- The tube is at the expected relative pose after attachment.
- The tube follows the gripper during lift and transfer.
- The tube is released at the destination.

**This stage demonstrates task sequencing and simulated manipulation. It does not prove a physically realistic friction-based grasp.**

### Stage B — physics-based grasp

After Stage A is reliable:

- Configure collision geometry for the fingers and tube.
- Configure the selected physics engine and object dynamics.
- Set realistic mass and contact/friction parameters where supported.
- Tune finger motion and contact behaviour.
- Test whether the tube stays held during lift and transfer without an artificial attachment.
- Record failures such as slipping, bouncing, tipping, and collision.

Only call the grasp physics-based after the tube is actually held through simulated contact and remains stable without the Stage A attachment shortcut.

## 10. Terminal command interface

These are the **planned commands**. They will become executable as the corresponding modules are implemented; they are not all available in the starter scaffold yet.

| Command | Planned behaviour |
|---|---|
| `python -m src.cli doctor` | Check Python environment, configuration, API settings, and required project files |
| `python -m src.cli connect` | Connect to the running CoppeliaSim instance and report connection status |
| `python -m src.cli status` | Report simulator status, scene validation, robot state, and task state |
| `python -m src.cli home` | Move the selected robot to its validated home pose |
| `python -m src.cli pick-place --dry-run` | Validate the task and planned targets without executing the full transfer |
| `python -m src.cli pick-place` | Execute one complete pick-and-place cycle |
| `python -m src.cli stop` | Request a controlled stop/abort of active task motion |
| `python -m src.cli test` | Run the selected test suite |

Expected terminal feedback should be human-readable and useful, for example:

```text
[INFO] LabForge configuration loaded
[INFO] Connecting to CoppeliaSim...
[OK] Remote API connection established
[OK] Scene: LabForgeScene
[OK] Robot model and required joints validated
[OK] Source and destination targets found
[INFO] Starting pick-and-place task
[STEP] Moving to pre-pick pose
[STEP] Closing gripper
[STEP] Verifying grasp
[STEP] Transferring to destination
[STEP] Verifying placement
[OK] Task completed
[RESULT] Placement error: <measured value>
[RESULT] Run saved to results/
```

The example is a format preview, not a report of a run already performed. Measured values must come from the simulator.

## 11. Error handling and safe-stop behaviour

The application must fail safely and explain what happened.

| Failure | Required response |
|---|---|
| CoppeliaSim is not open or API service is unavailable | Show connection error; do not attempt movement |
| Wrong or missing scene | Stop before motion and list missing objects |
| Robot/joint mapping mismatch | Refuse to move; show the unresolved joint/path |
| Invalid configuration or units | Stop during preflight |
| Target is unreachable | Refuse execution or abort before entering an unsafe move |
| Joint motion timeout | Stop issuing new motion commands; report the joint/motion stage |
| Grasp verification fails | Do not continue transfer; execute the defined safe recovery/abort behaviour |
| Placement verification fails | Report failure and preserve run data |
| User requests stop | Stop the active task using the defined simulator-safe sequence |

A software `stop` command is not automatically an emergency-stop system for real machinery. The initial project is a simulator. Any later hardware version will need a separately engineered safety system.

## 12. Verification, testing, and evidence

Testing is part of the implementation, not a final presentation step.

### 12.1 Test levels

| Test level | What it verifies |
|---|---|
| Configuration/unit tests | YAML values, coordinate formats, unit conversions, state transitions |
| Connection smoke test | Python can connect to the correct CoppeliaSim service |
| Scene integration test | Required objects, joint paths, and target paths resolve correctly |
| Robot motion test | Home pose and individual motion commands work within limits |
| Gripper test | Open/close behaviour and grasp state can be checked |
| Single-cycle test | One complete tube transfer succeeds |
| Repeatability test | Multiple runs produce consistent outcomes |
| Failure-injection test | Missing objects, invalid targets, timeouts, and disconnects are handled safely |

### 12.2 Proposed acceptance targets

These are initial targets for later measurement, not current results:

- At least **27 successful transfers in 30 consecutive test runs**.
- Final tube placement error of **5 mm or less**, measured using a defined reference point and coordinate frame.
- **Zero unintended collisions** in the accepted test runs.
- No silent failure: every unsuccessful run must produce a failure state and a log.
- A clean start-to-finish run can be launched from the terminal using one task command.

Before scoring the targets, define the placement reference point, allowed tube orientation error, collision set, and test reset procedure. Do not report a success rate from unrepeatable manual trials.

### 12.3 What to save for the portfolio

For each run, record where practical:

- Run ID and timestamp
- Configuration snapshot
- Robot model and scene version
- Task outcome and failure state
- Start and final tube pose
- Placement error
- Task duration and stage durations
- Collision/failure flags
- Screenshot or video of the run

Keep logs and machine-readable results in `results/`; keep selected screenshots and videos in `media/`. Do not commit large generated logs or temporary simulator files unless intentionally selected as project evidence.

## 13. Implementation roadmap and gates

The prototype already connects to CoppeliaSim and completes one fixed-pose transfer using an attachment shortcut. The work below turns that demonstration into a reproducible, testable simulation. Keep the phases in order; do not claim a physics grasp or final acceptance from the prototype result.

| Phase | Work package | Exit gate |
|---|---|---|
| 0. Scope and baseline | Confirm the v1 goal, physical dimensions, reference frames, and acceptance definition. Preserve the current live run as an attachment-mode baseline. | Inputs and acceptance criteria are recorded; placeholder measurements are clearly labeled. |
| 1. Reproducible scene lifecycle | Define supported build/run modes; add preflight for endpoint, scene state, required objects, and duplicate models; make reset and cleanup predictable. | A fresh build and repeat run work without manual scene cleanup; known workcell conflicts reject before mutation; cleanup is verified on failure. |
| 2. Workcell and robot integration | Validate UR5 joint paths/limits, tool frame, mounting orientation, reach, fixtures, and tube geometry. Move runtime-critical paths and parameters into validated configuration. | A saved scene passes preflight; home, source, and destination targets are reachable and verified in the simulator. |
| 3. Motion and task reliability | Separate task sequencing from simulator calls; define explicit task states and failure recovery; test IK, trajectory continuity, safe heights, and collision checks. | Unit/integration tests pass and the robot can execute the fixed path with no unintended collision. |
| 4. Gripper and physics grasp | Investigate RG2 asymmetry and collision observations. Retain attachment mode only as an explicit baseline; implement a dynamic tube and contact-based grasp, or document and validate a replacement gripper. | The tube stays held through lift/transfer using contact only, with no parent/reparent shortcut. |
| 5. Measurement and repeatability | Automate reset, repeated runs, per-stage/result logging, placement measurement, and failure capture. Align runtime checks with the accepted project thresholds. | At least 27/30 successful trials, placement error under 5 mm, zero unintended collisions, and results saved for every trial. |
| 6. Reproducible delivery | Update setup/run docs, configuration examples, model provenance/licensing, and a short demonstration; keep generated run data controlled. | A clean checkout can be configured and run by following the README, and the evidence matches the reported result. |

### Phase 0 decisions and Phase 1 first tasks

Before finalizing the workcell, record the chosen tube and rack dimensions, mass, orientation, source/destination reference points, and permitted tolerance. Until then, keep the current 100 mm × 16 mm × 10 g tube and workspace coordinates labeled as provisional.

The first implementation increment is Phase 1:

1. Specify whether the application builds a scene from blank or runs a prepared scene; avoid an ambiguous mixture.
2. Make preflight report the connected endpoint, simulation state, scene identity, and missing/duplicate required objects before motion.
3. Ensure build mode rejects every workcell object path it would create before changing the scene, not just existing robot models.
4. Test success and failure cleanup, including an interrupted run, without silently leaving the simulation active.

**Implementation status:** Phase 1 gates are met. `src.pick_and_place` has explicit `--build-scene` and `--preflight` modes; the default run reloads the saved scene, validates required paths, executes the attachment-mode transfer, and stops simulation on exit. A fresh build, saved-scene preflight, and two transfer cycles passed live; both cycles measured 0.2 mm placement error. A controlled stop at `approach` originally exposed that stepping returned normally after simulation stopped. `Cell.step()` now detects the stopped state and raises; the live retest exited with that expected error and the simulator reached state 0. Offline regression tests cover the guard and `main()` cleanup, and the module test command covers all ten cases.

Do not begin camera perception or real-hardware control in this milestone. They are optional follow-on projects after fixed-pose simulation passes the gates above.

## 14. Development workflow for every feature

Use this loop for each implementation stage:

```text
REQUIREMENT
    ↓
DESIGN
    ↓
IMPLEMENT A SMALL FEATURE
    ↓
RUN A TEST
    ↓
INSPECT THE SIMULATION
    ↓
RECORD THE RESULT
    ↓
FIX OR ACCEPT
    ↓
UPDATE DOCUMENTATION
```

Examples:

- Do not implement all robot controls at once. First connect, resolve one object, and report its state.
- Do not implement pick-and-place before a safe home movement works.
- Do not add camera perception while fixed source and destination targets are still unreliable.
- Do not claim a physics-based grasp while using an attachment shortcut.

This keeps debugging local: a failed task can be traced to connection, scene mapping, robot motion, gripper, planning, or verification.

## 15. Repository and Git discipline

- Keep source code, configuration, documentation, and tests in Git.
- Keep the selected `.ttt` scene and required model assets in the repository when redistribution/licensing permits.
- Record where each external model came from and any attribution or license requirements.
- Keep local virtual environments, caches, temporary exports, and bulky run output out of Git.
- Use small commits at phase boundaries, for example:
  - `chore: validate starter configuration`
  - `feat: add CoppeliaSim remote connection`
  - `feat: validate LabForge scene objects`
  - `feat: add robot home control`
  - `feat: implement fixed pick and place`
  - `test: add repeated transfer validation`

## 16. Current state versus planned state

| Area | Current evidence/state |
|---|---|
| Simulator/API | CoppeliaSim Edu 4.11 and Remote API v2 connection/synchronized stepping were tested. |
| Robot/gripper assets | UR5 and RG2 were audited and used by the prototype; final suitability and RG2 contact behavior remain open. |
| Prototype scene | A fresh `--build-scene` and subsequent saved-scene preflight passed live. The builder rejects existing workcell paths before adding models. |
| Fixed-pose transfer | The prior live run measured 0.1 mm. The updated saved-scene run completed twice with 0.2 mm placement error each; the repeat exited cleanly and left simulation stopped. Both use attachment mode and do not establish a physics grasp or 30-trial repeatability. |
| Robot motion/IK | Implemented in the prototype; broader unit, collision, and path-safety validation remains. |
| Gripper | RG2 signal control is used; the tube is attached to the gripper. A physics-based grasp has not been demonstrated. |
| Configuration | Workspace and tube YAML exist, but values are provisional and several robot details remain hardcoded. |
| Tests | The documented module command runs all ten fake-simulator and lifecycle tests. Live interruption cleanup passed after the stopped-state guard was added. An automated repeated live test and acceptance report are not yet implemented. |
| Application interface | Prototype is launched as a Python module; the planned doctor/status/run CLI is not implemented. |
| Documentation | README and this roadmap distinguish the prototype from the physics-based goal; other architecture notes still need reconciliation. |

Treat prototype measurements as evidence for that run only. Do not report them as repeatability, collision-safety, or physics-grasp results.

## 17. Key engineering decisions

1. **Python is the external controller.** CoppeliaSim is the simulated world and physics engine.
2. **The terminal is the operator interface.** Users should not need to manually trigger each robot movement in the CoppeliaSim UI.
3. **Use a single Remote API adapter.** Simulator-specific calls stay in one layer.
4. **Use synchronized stepping for deterministic task execution and tests**, where supported by the installed API version.
5. **Treat UR5/RG2 as prototype assets, not yet a validated final pair.** Confirm reach, frame alignment, mount geometry, collision behavior, and grasp performance before freezing the selection.
6. **Keep all geometry, poses, object paths, and motion limits in configuration.**
7. **Start with fixed targets.** Validate the existing IK and path before adding more advanced planning; defer perception until fixed-pose operation is reliable.
8. **Label simulation shortcuts honestly.** An attachment-based demo is not the same as a physics-based grasp.
9. **Measure performance.** Success rate and placement error must be calculated from recorded simulator state.
10. **Keep hardware deployment separate.** A successful simulation does not by itself validate a real robot, gripper, or laboratory safety system.

---

## Definition of done — first complete LabForge milestone

The first complete milestone is achieved when:

- A clean start or documented prepared-scene workflow connects to CoppeliaSim and validates the expected scene before motion.
- Robot, gripper, tube, fixtures, frames, and configuration are validated against the chosen workcell.
- A terminal command runs the fixed-position task with explicit stages, safe failure handling, and no unintended collision.
- The tube is picked and placed using simulated contact, not an object-parenting shortcut.
- Placement is measured against a documented reference point; the repeated-trial targets in Phase 5 pass.
- Run configuration, outcome, measurements, and failure details are saved and reproducible from the README.

**End goal:** A reproducible, documented, code-first robotics simulation. Attachment-mode success is useful prototype evidence but does not satisfy this physics-based milestone.
