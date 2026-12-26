# LabForge â€” Project Architecture & Implementation Plan

> **Project:** LabForge â€” Test-Tube Pick-and-Place Robot
> **Document:** System plan, software architecture, simulator integration, and build roadmap
> **Status:** Initial engineering plan
> **Development environment:** Windows 11, VS Code, Python, CoppeliaSim
> **Control style:** Code-first; operate the simulated robot from the VS Code terminal

---

> **Current status and scope:** LabForge is a CoppeliaSim simulation prototype, not validated medical or laboratory equipment and not a real-hardware controller. The live acceptance gates are **not passed**: the latest startup log records dynamic joint drift, a retained full-task run failed at HOME on an UR5/Table collision, no live contact grasp is recorded, and no repeatability batch exists. The status table in Section 16 and [README.md](README.md) are authoritative; older roadmap snapshots below are historical and superseded where they report a gate as passed.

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

### Provisional assumptions â€” verify before final scene dimensions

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
â”Œâ”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”
â”‚                    OPERATOR / VS CODE                         â”‚
â”‚                                                              â”‚
â”‚  PowerShell terminal                                          â”‚
â”‚  python -m src.cli doctor                                     â”‚
â”‚  python -m src.cli status                                     â”‚
â”‚  python -m src.cli pick-place                                 â”‚
â””â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”¬â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”˜
                             â”‚ command-line arguments
                             â–¼
â”Œâ”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”
â”‚                    PYTHON APPLICATION                         â”‚
â”‚                                                              â”‚
â”‚  CLI                                                          â”‚
â”‚   â””â”€â”€ Application / command handlers                          â”‚
â”‚        â”œâ”€â”€ Configuration loader                               â”‚
â”‚        â”œâ”€â”€ Task controller (pick-and-place state machine)     â”‚
â”‚        â”œâ”€â”€ Robot-arm interface                                â”‚
â”‚        â”œâ”€â”€ Gripper interface                                  â”‚
â”‚        â”œâ”€â”€ Motion / waypoint planner                          â”‚
â”‚        â”œâ”€â”€ Scene and object validation                        â”‚
â”‚        â”œâ”€â”€ Result verification                                â”‚
â”‚        â””â”€â”€ Logging and run reports                            â”‚
â””â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”¬â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”˜
                             â”‚ Python Remote API client
                             â”‚ ZeroMQ Remote API v2
                             â–¼
â”Œâ”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”
â”‚                 COPPELIASIM CONNECTION                        â”‚
â”‚                                                              â”‚
â”‚  Connection/session adapter                                   â”‚
â”‚  Scene adapter                                                â”‚
â”‚  Simulation control                                           â”‚
â”‚  Object and joint access                                      â”‚
â”‚  Synchronized simulation stepping                             â”‚
â””â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”¬â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”˜
                             â”‚ ZeroMQ interface
                             â–¼
â”Œâ”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”
â”‚                    COPPELIASIM SCENE                          â”‚
â”‚                                                              â”‚
â”‚  Robot arm + joints + end effector                            â”‚
â”‚  Gripper + finger joints                                      â”‚
â”‚  Test tube                                                    â”‚
â”‚  Source fixture                                               â”‚
â”‚  Destination fixture                                          â”‚
â”‚  Table / floor / environment                                  â”‚
â”‚  Collision objects and optional sensors                      â”‚
â”‚                                                              â”‚
â”‚  Physics, rendering, collisions, and simulated object motion  â”‚
â””â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”˜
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
        â”‚
        â–¼
User opens the LabForge .ttt scene
        â”‚
        â–¼
CoppeliaSim Remote API v2 service is available
        â”‚
        â–¼
User opens the LabForge folder in VS Code
        â”‚
        â–¼
User activates the project's Python environment
        â”‚
        â–¼
Terminal command starts the Python CLI
        â”‚
        â–¼
CLI loads YAML configuration
        â”‚
        â–¼
Connection adapter connects to CoppeliaSim
        â”‚
        â–¼
Python validates scene objects and robot joints
        â”‚
        â”œâ”€â”€ Validation failed â”€â”€â–º Print clear error; do not move
        â”‚
        â–¼
Task controller receives the requested task
        â”‚
        â–¼
Robot and gripper interfaces issue commands
        â”‚
        â–¼
CoppeliaSim advances the simulation
        â”‚
        â–¼
Python reads positions / states / task evidence
        â”‚
        â–¼
Task result is verified and written to results/
        â”‚
        â–¼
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
â”‚
â”œâ”€â”€ Environment
â”‚   â”œâ”€â”€ Ground
â”‚   â””â”€â”€ WorkTable
â”‚
â”œâ”€â”€ Robot
â”‚   â”œâ”€â”€ Base
â”‚   â”œâ”€â”€ Arm joints and links
â”‚   â”œâ”€â”€ EndEffector
â”‚   â””â”€â”€ ToolTip / TCP
â”‚
â”œâ”€â”€ Gripper
â”‚   â”œâ”€â”€ LeftFinger
â”‚   â”œâ”€â”€ RightFinger
â”‚   â””â”€â”€ Finger joints / gripper control objects
â”‚
â”œâ”€â”€ Workcell
â”‚   â”œâ”€â”€ SourceFixture
â”‚   â”œâ”€â”€ SourcePickTarget
â”‚   â”œâ”€â”€ DestinationFixture
â”‚   â””â”€â”€ DestinationPlaceTarget
â”‚
â”œâ”€â”€ Objects
â”‚   â””â”€â”€ TestTube
â”‚
â””â”€â”€ Sensors (later phase)
    â”œâ”€â”€ VisionSensor
    â””â”€â”€ Optional proximity / force sensing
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
â”‚
â”œâ”€â”€ PLAN.md
â”œâ”€â”€ README.md
â”œâ”€â”€ requirements.txt
â”œâ”€â”€ .env.example
â”‚
â”œâ”€â”€ config/
â”‚   â”œâ”€â”€ project.yaml
â”‚   â”œâ”€â”€ workspace.yaml
â”‚   â”œâ”€â”€ test_tube.yaml
â”‚   â”œâ”€â”€ robot_config.yaml
â”‚   â”œâ”€â”€ simulator.yaml          # API host, port, connection options
â”‚   â”œâ”€â”€ scene_objects.yaml      # exact object paths and joint paths
â”‚   â”œâ”€â”€ motion.yaml             # speed, acceleration, clearance, tolerances
â”‚   â””â”€â”€ task.yaml               # source, destination, task parameters
â”‚
â”œâ”€â”€ docs/
â”‚   â”œâ”€â”€ requirements.md
â”‚   â”œâ”€â”€ architecture.md
â”‚   â”œâ”€â”€ asset_audit.md
â”‚   â”œâ”€â”€ scene_contract.md
â”‚   â”œâ”€â”€ test_strategy.md
â”‚   â””â”€â”€ decisions.md
â”‚
â”œâ”€â”€ simulation/
â”‚   â”œâ”€â”€ scenes/
â”‚   â”‚   â””â”€â”€ LabForge.ttt
â”‚   â””â”€â”€ models/
â”‚       â”œâ”€â”€ robot/
â”‚       â”œâ”€â”€ gripper/
â”‚       â””â”€â”€ fixtures/
â”‚
â”œâ”€â”€ scene_builder/
â”‚   â”œâ”€â”€ README.md
â”‚   â””â”€â”€ build_scene.py           # add after asset and API audit
â”‚
â”œâ”€â”€ src/
â”‚   â”œâ”€â”€ __init__.py
â”‚   â”œâ”€â”€ cli.py                   # terminal entry point
â”‚   â”œâ”€â”€ app.py                   # application composition / command execution
â”‚   â”œâ”€â”€ config/
â”‚   â”‚   â””â”€â”€ loader.py
â”‚   â”œâ”€â”€ coppeliasim/
â”‚   â”‚   â”œâ”€â”€ client.py            # connect / disconnect
â”‚   â”‚   â”œâ”€â”€ simulation.py        # start / pause / stop / step
â”‚   â”‚   â”œâ”€â”€ scene.py             # load or validate scene
â”‚   â”‚   â””â”€â”€ objects.py           # object lookup and handle registry
â”‚   â”œâ”€â”€ robot/
â”‚   â”‚   â”œâ”€â”€ arm.py               # arm-level commands
â”‚   â”‚   â”œâ”€â”€ joints.py            # joint mapping and state
â”‚   â”‚   â””â”€â”€ state.py
â”‚   â”œâ”€â”€ gripper/
â”‚   â”‚   â”œâ”€â”€ driver.py            # open / close
â”‚   â”‚   â””â”€â”€ state.py
â”‚   â”œâ”€â”€ motion_planning/
â”‚   â”‚   â”œâ”€â”€ waypoints.py
â”‚   â”‚   â”œâ”€â”€ planner.py
â”‚   â”‚   â””â”€â”€ validation.py
â”‚   â”œâ”€â”€ task_controller/
â”‚   â”‚   â”œâ”€â”€ states.py
â”‚   â”‚   â”œâ”€â”€ pick_place.py
â”‚   â”‚   â””â”€â”€ verification.py
â”‚   â”œâ”€â”€ perception/              # later: camera and object detection
â”‚   â””â”€â”€ utils/
â”‚       â”œâ”€â”€ logging_config.py
â”‚       â””â”€â”€ units.py
â”‚
â”œâ”€â”€ tests/
â”‚   â”œâ”€â”€ unit/
â”‚   â”œâ”€â”€ integration/
â”‚   â””â”€â”€ scenarios/
â”‚
â”œâ”€â”€ results/
â”‚   â”œâ”€â”€ logs/
â”‚   â”œâ”€â”€ reports/
â”‚   â””â”€â”€ run_data/
â”‚
â””â”€â”€ media/
    â”œâ”€â”€ screenshots/
    â””â”€â”€ videos/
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
 â””â”€â”€ Application
      â”œâ”€â”€ Task controller
      â”‚    â”œâ”€â”€ Robot interface
      â”‚    â”œâ”€â”€ Gripper interface
      â”‚    â”œâ”€â”€ Motion planner
      â”‚    â””â”€â”€ Verification
      â”œâ”€â”€ Configuration
      â””â”€â”€ CoppeliaSim adapters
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
    â”‚
    â–¼
CONNECT_AND_VALIDATE
    â”‚
    â–¼
HOME
    â”‚
    â–¼
MOVE_TO_PRE_PICK
    â”‚
    â–¼
APPROACH_TUBE
    â”‚
    â–¼
ALIGN_GRIPPER
    â”‚
    â–¼
CLOSE_GRIPPER
    â”‚
    â–¼
VERIFY_GRASP
    â”‚
    â–¼
LIFT_CLEAR
    â”‚
    â–¼
TRANSFER_TO_DESTINATION
    â”‚
    â–¼
APPROACH_PLACE
    â”‚
    â–¼
LOWER_TUBE
    â”‚
    â–¼
OPEN_GRIPPER
    â”‚
    â–¼
VERIFY_PLACEMENT
    â”‚
    â–¼
RETREAT
    â”‚
    â–¼
RETURN_HOME
    â”‚
    â–¼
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

### 8.3 Motion strategy â€” build in levels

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

> **Historical design note:** The attachment-mode strategy below describes an earlier prototype plan. It is not the current runtime grasp method and must not be used as evidence of contact grasping. Current code requires simulator contact evidence; no live contact grasp has passed.

A test tube is narrow and can slip or collide with the gripper. Grasping must be treated as its own engineering task.

### Stage A â€” controlled attachment for functional validation

For the first end-to-end demonstration, use a clearly documented simulator attachment/constraint method after the gripper reaches the intended grasp pose. This allows us to validate the terminal-to-simulator connection, task sequence, and source-to-destination logic without confusing those problems with detailed contact physics.

The test must still check that:

- The gripper reached the intended grasp pose.
- The tube is at the expected relative pose after attachment.
- The tube follows the gripper during lift and transfer.
- The tube is released at the destination.

**This stage demonstrates task sequencing and simulated manipulation. It does not prove a physically realistic friction-based grasp.**

### Stage B â€” physics-based grasp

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
- Final tube placement translation error of **under 5 mm**, measured from the tube centre in the world frame.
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

> **Historical roadmap/status snapshot.** Retain this planning history, but do not use its phase/package progress prose as the current result. The later startup-hold and HOME collision logs supersede earlier kinematic-probe and “collision resolved” conclusions. See [docs/BASELINE_CLOSEOUT_STAGE_0.4.md](docs/BASELINE_CLOSEOUT_STAGE_0.4.md) for retained evidence.

The prototype already connects to CoppeliaSim and completes one fixed-pose transfer using an attachment shortcut. The work below turns that demonstration into a reproducible, testable simulation. Keep the phases in order; do not claim a physics grasp or final acceptance from the prototype result.

| Phase | Work package | Exit gate |
|---|---|---|
| 0. Scope and baseline | Confirm the v1 goal, physical dimensions, reference frames, and acceptance definition. Preserve the current live run as an attachment-mode baseline. | Inputs and acceptance criteria are recorded; placeholder measurements are clearly labeled. |
| 1. Reproducible scene lifecycle | Define supported build/run modes; add preflight for endpoint, scene state, required objects, and duplicate models; make reset and cleanup predictable. | A fresh build and repeat run work without manual scene cleanup; known workcell conflicts reject before mutation; cleanup is verified on failure. |
| 2. Workcell and robot integration | Validate UR5 joint paths/limits, tool frame, mounting orientation, reach, fixtures, and tube geometry. Move runtime-critical paths and parameters into validated configuration. | A saved scene passes preflight; home, source, and destination targets are reachable and verified in the simulator. |
| 3. Motion and task reliability | Separate task sequencing from simulator calls; define explicit task states and failure recovery; test IK, trajectory continuity, safe heights, and collision checks. | Unit/integration tests pass and the robot can execute the fixed path with no unintended collision. |
| 4. Gripper and physics grasp | Investigate RG2 asymmetry and collision observations. Retain attachment mode only as an explicit baseline; implement a dynamic tube and contact-based grasp, or document and validate a replacement gripper. | The tube stays held through lift/transfer using contact only, with no parent/reparent shortcut. |
| 5. Measurement and repeatability | Automate reset, repeated runs, per-stage/result logging, placement measurement, and failure capture. Align runtime checks with the accepted project thresholds. | At least 27/30 successful trials, placement translation error under 5 mm from the tube centre in the world frame, zero unintended collisions, and results saved for every trial. |
| 6. Reproducible delivery | Update setup/run docs, configuration examples, model provenance/licensing, and a short demonstration; keep generated run data controlled. | A clean checkout can be configured and run by following the README, and the evidence matches the reported result. |

### Phase 0 decisions and Phase 1 status

Phase 0 remains open. The owner selected the UR5 and OnRobot RG2 prototype models from the CoppeliaSim Edu 4.11 library, confirmed non-commercial use with redistribution rights unconfirmed, defined the placement reference as tube centre in the world frame with translation error under 5 mm, and identified the intended collision policy. Actual tube properties, real fixture geometry/clearances, orientation tolerance, and safe mounting contact remain unresolved. Keep the 100 mm × 16 mm × 10 g simulation values and workspace coordinates provisional; configured mass is not a measured physical mass. `docs/requirements.md` records these decisions and open items.

Phase 1 is complete. Do not repeat its live build/run checks unless a code change requires them and the user approves the live test. The next implementation increment is to close Phase 0 inputs and then validate the configured workcell/robot integration:

1. Confirm the tube, rack, task reference frames, and acceptance definitions below before calling any configuration final.
2. Validate the provisional robot/workcell geometry and configuration, keeping all unresolved values explicitly labeled provisional.
3. Only then proceed to robot-path, collision, contact-grasp, and repeatability work in order.

**Implementation status:** Phase 1 lifecycle gates were met by the original attachment-mode prototype. The current uncommitted `src.pick_and_place` implementation now requires contact-based grasp evidence, but has not passed a live grasp or transfer. The UR5/Table collision was initially corrected by raising the base 10mm, and saved-scene preflight and home-only checks passed. However, the empty-tool path check remains blocked: it stops during startup collision checking between `/UR5/joint/link/joint/link/link3_visible` (handle 23) and `/Table` (handle 85), before any motion command executes. Investigation shows the saved scene file was manually edited to raise the base but joint configuration was not updated, leaving link3 in collision at startup. The original attachment-mode results do not validate the current contact-grasp implementation.

**Package 1 complete:** Added validation for `scene_contract.yaml`, `task.yaml`, and `models.yaml`. Scene paths, model asset locations, endpoint defaults, prototype fixture/table geometry, motion timing and limits, jaw settings, and the prototype placement-check threshold load from configuration. The validator checks types, units, finite values, ranges, required keys, and path uniqueness; it enforces the world frame supported by the current controller. Preflight detects duplicate aliases for all required scene paths by traversing the object-oriented scene tree. The CLI accepts `--scene-file` so validation can use an isolated saved scene without overwriting the configured LabForge scene. The twenty-case offline module runner and config validator passed. With approval and from a confirmed empty, stopped scene, `--build-scene --scene-file results/phase1-validation.ttt` built the workcell successfully; the subsequent `--preflight` of that saved file reported endpoint `127.0.0.1:24020`, stopped state `0`, and all 18 required paths resolved. The build and preflight outputs are retained at `results/phase1_build_live.log` and `results/phase1_preflight_live_postbuild.log`. No transfer was run in these Package 1 checks. An earlier preflight attempt using an unsupported legacy enumeration call failed and is retained at `results/phase1_preflight_live_package1.log`; it was replaced with the tested object-tree traversal. Phase 1 Package 1 gate is met. Phase 0's physical inputs remain provisional and open.

**Package 2 progress:** `config/robot_config.yaml` records the six joint paths in audited order, revolute types, scene-reported bounds and velocity limits, and provisional base/flange/tool-tip candidate frames. The values are explicitly marked as a scene snapshot, not manufacturer specifications; the connection and attachPoint remain candidate frames. Offline runtime validation rejects joint count/order/type, limit, velocity, position, frame, quaternion, and kinematic-shape errors. Home, source, and destination approach/grasp/place targets are checked for IK reachability before simulation starts, with the failing target named in errors. The 27-case offline module runner and config validator pass. With approval, live preflight passed at `127.0.0.1:24020`: six joints matched order, type, scene bounds and velocity; base position error was 0.000 mm; candidate tool offset was `[0, 0, 0.1445]` m; and all configured targets were reachable at 0Â° tool yaw. The simulator stayed stopped and the robot did not move. Full output is retained at `results/phase2_preflight_live.log`. An approved measured home-only retest exited successfully and reported 0.507 mm TCP position error and 0.017Â° orientation error; output is at `results/phase2_home_only_live_measured.log`. The simulator stop-on-exit cleanup ran successfully. Phase 2 is validated for the provisional prototype. Final Package 2 acceptance remains open because the robot/gripper frames and workcell targets are not owner-approved, and actual source/destination TCP errors have not been measured. Collision monitoring was not implemented or live-tested during Phase 2; no source/destination motion or pick-and-place transfer was run in that phase.

**Home target reconciliation:** `config/workspace.yaml targets.home` is the runtime source of truth. `configured_targets()` reads `[0.0, 0.15, 1.07]` m directly from that entry instead of independently deriving it from rack/grasp/clearance values. The older baseline `[0.0, -0.05, 0.95]` m is an obsolete placeholder, not the intended prototype home. The historical live home-only result measured 0.507 mm position error and 0.017 deg orientation error at the reconciled pose. These remain provisional prototype measurements, not approved physical workcell inputs.

**Package 3 progress:** Added an offline-testable named task state machine with explicit failure state and no progression after a failed stage. Joint-space and Cartesian trajectories now check joint limits and compute duration bounds from the scene-audited velocity and acceleration limits; sampled Cartesian paths reject IK branch jumps. Each stepping cycle queries the UR5 and RG2 against the configured table, source/destination fixtures, and tube. Any collision or query exception stops the task; observations are retained on the cell. Added `--path-check` for a supervised empty-tool home/source-approach/retreat path that does not command the gripper or move the tube. The 42-case offline module runner, configuration validation, and `git diff --check` pass. One approved live path check loaded `results/phase1-validation.ttt`, started simulation, and stopped safely on the first home step after CoppeliaSim reported `/UR5`â€“`/Table` collision handles `[15, 85]`; no source approach occurred. Complete output is retained at `results/phase3_path_check_live.log`. Do not retry until the collision pair is reviewed and a scene reset plus renewed approval are provided. The Package 3 gate remains open: Phase 0 has no owner-approved intentional contact pairs, and this observed collision cannot be suppressed without that decision. No path clearance or final collision safety is claimed. A later approved no-motion preflight loaded the updated `simulation/scenes/LabForge.ttt`: all 20 required paths resolved and configured targets were reachable; simulation remained stopped. That preflight does not check collision pairs or clear the earlier motion blocker. One approved path check on the updated scene also stopped on `/UR5`â€“`/Table` collision handles `[15, 85]` at the first home step; simulation stopped and no source approach occurred. Do not retry until the pair or scene is changed and renewed approval is provided. Phase 0 still has no owner-approved intentional contact pairs.

**Collision follow-up:** The stopped-scene inspection mapped object `15` to `/UR5` and object `85` to `/Table`; the colliding leaf was `/UR5/link1_visible` (handle `17`). Its original world bounding-box minimum Z was `0.760350 m`; the table top was `0.770000 m`, a `9.650 mm` vertical bounds overlap. With approval, raised the UR5 root from Z `0.775` to `0.785 m` and changed the builder's table Z offset from `-0.015` to `-0.025 m`, preserving the table and fixture world poses. The saved scene was updated, not rebuilt. The base bounding-box minimum is now `0.770350 m`, giving `0.350 mm` separation from the table top; both root/model and leaf-shape collision queries return false. No pair was whitelisted. Configuration validation and preflight passed, and the approved home-only check passed after fixing collision-result parsing for the simulator's false-result sentinel handles. However, subsequent path checks fail during startup with link3_visible/Table collision (handles [23, 85]). Investigation (.agents/investigation-532mm-home-error.md) determined the manually-edited saved scene has inconsistent joint configuration for the new base height. The Step 1 path-check gate remains open pending scene rebuild. No source approach, grasp, or transfer has passed.

**Collision coverage follow-up:** The monitor now checks all non-adjacent pairs among the seven audited collidable UR5 link shapes, UR5/RG2 inter-model collision, and UR5 link/table pairs before the root/table model query. The named `ur5_base_table_mount` whitelist permits only the exact root/Table or base-link/Table handle pair; `rg2_finger_test_tube_contact` permits only the exact finger/tube handle pairs during GRASP, LIFT, DESTINATION_APPROACH, or LOWER. Five new fake-simulator cases cover self-collision, inter-model collision, both state-gated finger/tube outcomes, and the base/table whitelist. All 67 pick-and-place tests pass. No further base-height change was made. This is offline evidence only: do not claim the live collision/path gate passed until the human runs it and provides a log.

**Package 4 offline progress:** The task no longer reparents or teleports the tube as a grasp shortcut. Configuration now identifies the provisional grasp model as physics contact and includes exact left/right visible finger contact paths. The builder and transfer setup make the tube dynamic/respondable, apply the already-configured provisional 10 g mass, and enable response on both visible finger shapes. Grasp acquisition requires bilateral finger/tube entries from CoppeliaSim dynamics contact reports, dynamic/respondable tube state, and no tube parent link to the gripper. Contact query errors, one-sided contact, and missing contact stop progression; bilateral contact is checked again on lift/transfer, and release requires finger contact to end. The RG2 embedded script remains the sole joint writer and the supervisor stops waiting for closure at first bilateral contact. The embedded script continues its configured close direction afterward; hold-force behavior has not been validated. Forty-two offline tests pass, including missing/one-sided contact, query failure, release evidence, and checks that task code cannot parent or teleport the tube. No live contact/grasp was run. Package 4 and the earlier Package 3 gate remain open: the UR5/table collision must be resolved from evidence, the new contact geometry has not been exercised in dynamics, and the provisional tube mass/geometry, contact forces, friction, and intended collision pairs are not owner-approved.

**Grasp relative-pose follow-up:** On bilateral contact in GRASP, the controller stores the tube-centre pose relative to TCP. Each verified step in LIFT, DESTINATION_APPROACH, and LOWER checks translation drift against 3 mm and rotation drift against a documented 5-degree limit, in addition to requiring bilateral contact. Fake-simulator tests cover 5 mm sliding despite contacts, a passing 1 mm drift, reference capture, and excessive rotation. The full offline suite passes 70 tests. The latest user-provided live attempt did not reach grasp: path-check stopped during its startup kinematic probe, and the full transfer was rejected at home by the existing 0.5 rad IK branch-jump guard. No successful live grasp is recorded; the pose guard remains unvalidated in CoppeliaSim.

**Package 5/6 offline implementation update:** The earlier paragraph above is a historical snapshot and is superseded for the current worktree. Current configuration explicitly approves only the simulation-generated cylinder geometric centre/object origin in world coordinates and shares one strict under-5-mm tolerance between runtime and scoring; exact equality fails, orientation is measured but unscored. Schema-v2 records include expected/final world-frame poses, both error measurements, identifiers, collisions, reset verification, batch ID, and ordered trial index. The aggregator isolates an explicit batch, enforces 30 finalized ordered records, ≥27 scored successes, consistent identifiers, verified reset, and zero collisions/safety stops. Trial files remain create-exclusive, and the runner stops after safety conditions. No live transfer or batch was run; G3/G4 remain live blockers and no Package 5 or 6 acceptance result is claimed.\n\nDo not begin camera perception or real-hardware control in this milestone. They are optional follow-on projects after fixed-pose simulation passes the gates above.

### Agent execution work order

Use this as the implementation brief for the next coding agent. Work only on the earliest unblocked work package; do not implement later phases as speculative scaffolding. For each package, inspect existing code and audit documents first, make a small coherent change, run its offline checks, update this plan with evidence, and stop at the stated gate. A live test that loads a scene, builds objects, starts simulation, or moves the robot requires explicit user approval for that specific test. Never repeat a failed live test without confirmation that the scene has been reset and the user approves a retry.

#### Package 0 â€” Freeze inputs needed for acceptance

**Inspect:** `docs/requirements.md`, `config/workspace.yaml`, `config/test_tube.yaml`, `config/robot_config.yaml`, and the robot/gripper audit documents.

**Deliver:** Record a decision table in the requirements/config docs for:

- Selected robot and gripper model/version and provenance/license.
- Measured tube length, diameter, mass, cap/material, and allowable grasp region.
- Source/destination fixture and slot geometry, including clearances.
- World coordinate convention and exact tube pose reference point at pick/place.
- Placement error definition (translation and, if required, orientation), threshold, and collision pairs considered intentional.
- Reset procedure and which simulator version/API endpoint the tests use.

Do not invent physical measurements or mark provisional YAML values as confirmed. If any value needed to define an acceptance test is unknown, list it as a blocker and ask the owner; other independent work can continue only if it does not depend on that value.

**Checks:** `.\.venv\Scripts\python.exe -m src.validate_config`; add focused tests for required fields, units, finite values, and positive dimensions when schema validation is implemented. No live motion is part of this package.

**Gate:** Requirements, configuration, and reported acceptance metrics use the same approved values and reference frames.

#### Package 1 â€” Configuration and scene contract

**Inspect:** `src/pick_and_place.py`, `src/validate_config.py`, `config/*.yaml`, and the saved scene contract. Search for hardcoded object paths, joint paths, poses, heights, speeds, tolerances, and dimensions before adding configuration.

**Implement:** Put runtime-critical robot/workcell/task values in validated configuration, with explicit units and defaults only where the repository already defines a valid provisional value. Keep paths and configuration errors explicit. Preflight should report endpoint, simulation state, scene identity, and required object/path failures without starting motion. Keep scene-building and saved-scene run modes distinct and preserve the current rule that building refuses conflicts before mutation.

**Offline tests:** Valid configuration loads; missing keys, wrong types, NaN/infinity, non-positive dimensions, and invalid ranges fail with actionable messages; expected/missing scene objects are reported; unexpected Remote API failures are surfaced; a build conflict causes no scene mutation; mode combinations are rejected.

**Live checks (approval required):** `--preflight` against the configured endpoint; if scene-builder code changes, build only in a confirmed empty, stopped scene, then preflight the saved result. Do not run the transfer here.

**Gate:** A clean configuration/preflight path is repeatable and has no hidden runtime constants that contradict the approved configuration.

#### Package 2 â€” Robot and frame integration

**Inspect:** UR5 model audit, `src/kinematics.py`, robot joint/TCP lookup in `src/pick_and_place.py`, and scene/model hierarchy.

**Implement:** Validate joint count/order, path resolution, limits, base/TCP frames and orientation, and configured home/source/destination poses. Report which target fails and why. Verify reachability before enabling task motion. Do not change model assets or select replacement hardware without documenting evidence and licensing.

**Offline tests:** Missing/reordered joints and invalid limits fail clearly; reachable and unreachable poses are distinguished; IK results respect limits; orientation/frame conversions are tested with known poses; a failed target does not start simulation or move joints.

**Live checks (approval required):** Preflight, inspect reported frames/limits, then a guarded home-only motion and target reachability check. Stop immediately on unexpected movement, an unexpected collision, or frame mismatch.

**Gate:** All approved fixed targets resolve and are reachable in the live scene with measured TCP position/orientation error recorded.

#### Package 3 â€” Motion and task safety

**Inspect:** Existing `Cell` sequencing, trajectory interpolation, IK branch checks, and collision APIs in the installed CoppeliaSim version. Reuse established motion/collision helpers instead of creating competing control paths.

**Implement:** Separate task sequencing from simulator access enough to test state transitions; define named states and explicit failure outcomes; enforce joint/velocity/acceleration bounds, safe approach/retreat heights, IK continuity, and collision checks. Do not treat an unavailable collision query as â€œno collision.â€ Retain the external-stop guard and cleanup behavior.

**Offline tests:** Valid state progression; illegal transition rejection; IK failure/branch jump; joint/path limit; collision and collision-query failure; stop during every stepping path; cleanup on exceptions and interruption. Tests must verify no later stage runs after a failure.

**Live checks (approval required):** Slow, supervised obstacle-free path with the tube/gripper stationary; capture stages and collision observations. Then validate approach/retreat paths before any grasp attempt.

**Gate:** The complete empty-tool trajectory follows the configured path and no unintended collision occurs in the defined collision set.

#### Package 4 â€” Gripper and contact-based grasp

**Inspect:** `docs/grippers/rg2_controller_design.md`, `rg2_controller_test_report.md`, `rg2_functional_test.md`, collision/symmetry reports, and the actual RG2 model/script. The separate bounded RG2 controller experiment is diagnostic evidence only, not a tube-grasp validation.

**Implement:** Select RG2 or a justified replacement from evidence. Keep the embedded model script as sole writer of its actuated joints unless a tested ownership design replaces it. Make the tube dynamic/respondable with appropriate contact geometry and mass. Replace attachment/reparent grasp behavior with contact-only acquisition and release; verify grasp from simulator state/physics, not from commanded jaw position alone. Record expected versus unexpected collision pairs and stop on query errors.

**Offline tests:** Gripper signal mapping and state transitions; grasp verification false positives/negatives; missing contact evidence; unexpected collision and unavailable collision query; ensure task code never reparents or teleports the tube as a grasp shortcut.

**Live checks (approval required):** First calibrate jaw travel without the tube; then test one tube contact/grasp, lift, transfer, and release. Record tube pose, jaw state, contact/collision evidence, and failures. Never increase force, loosen thresholds, or suppress collisions just to get a pass.

**Gate:** Tube remains held through lift and transfer by physical contact and releases into the destination without parent/reparent shortcuts or unintended collisions.

#### Package 5 â€” Measurement and repeatability

**Inspect:** Current placement check, `results/` conventions, accepted measurement frames/tolerances from Package 0, and ignored/generated-file policy.

**Implemented offline:** The simulation-only cylinder-centre/world-frame reference and strict under-5-mm threshold are explicitly represented in configuration metadata and runtime checks. Orientation is measured but unscored. Trials record expected/final poses and errors, reset verification, code/config/scene/simulator identifiers, collision evidence, and immutable outcomes. Batch records include one batch ID and ordered index; aggregation rejects incomplete/mixed/retried/unscored/running batches and requires verified reset, at least 27/30 scored successes, and zero collisions/safety stops.

**Offline tests:** Error calculations with known poses and units; reset/run isolation; result schema and unique run IDs; failed/aborted trial records; aggregate success-rate calculation, including exactly 27/30; boundaries at the accepted placement threshold; collision failures count as unsuccessful.

**Live checks (human approval required):** G3 and G4 must first pass live review. Then the operator performs one visible, supervised contact-based transfer; only after that record passes review may the operator explicitly approve one 30-trial batch. Never launch unattended, retry a failed index, or restart a batch to improve its result. Preserve all outcomes and report partial safety-stopped batches honestly.

**Gate:** Exactly 30 finalized records in one ordered batch; at least 27 scored successes; verified reset, consistent identifiers, no aborted/unscored/running records, zero collision/safety-stop trials, and all outcomes/measurements retained. This gate has not passed live.

#### Package 6 â€” Delivery

**Implement:** Reconcile README, architecture, requirements, model provenance/license, setup instructions, CLI examples, and known limitations. Keep selected evidence in `media/`; machine-readable trial data belongs in `results/`. Do not add large raw logs, caches, temporary scenes, or unrelated artifacts to Git.

**Checks:** Run all offline tests and config validation from a clean shell; follow documented preflight/run instructions; inspect `git diff --check` and `git status --short`; verify every claimed live result has a matching saved record. Ask before committing or pushing.

**Gate:** Another contributor can reproduce setup and the documented simulation workflow from the repository without relying on undocumented local state.

### Required test protocol

Run these checks after every relevant change; use the project virtual environment:

```powershell
.\.venv\Scripts\python.exe -m tests.test_pick_and_place
.\.venv\Scripts\python.exe -m src.validate_config
git diff --check
```

The custom module runner currently executes fifty-six offline tests; it is not `pytest`. Add focused tests beside the behavior being changed and register them in `run_tests()`. Do not install a test framework merely to run these tests. For live testing, state the exact scene/robot action and possible scene replacement before asking for approval. After approval, run once, retain the complete log/result under `results/`, report the last task stage, measured error when available, warnings/traceback, simulator stop state, and `git status --short`. A live failure blocks that gate; diagnose from evidence, propose the smallest fix, and wait for approval before motion retest.

### Agent handoff prompt

```text
Act as the senior implementation engineer for this repository. Follow the
"Agent execution work order" and "Required test protocol" in PLAN.md exactly.
Begin with the earliest unblocked package only. Inspect the referenced files
and existing worktree changes before editing; preserve all user changes and do
not clean/reset unrelated files. Do not invent physical dimensions, weaken
tolerances, remove checks, use tube reparenting as a grasp, or claim unrun
tests/results. Add focused offline regression tests for each behavior changed,
run the required commands, and update PLAN.md/README.md only with verified
status. Any live test that loads/replaces a scene, starts simulation, or moves
the robot requires asking the user for approval first; run it once only, and
wait for renewed approval before any retry. Do not commit or push unless asked.
At the end report: package/gate status, files changed, exact tests and results,
live actions/results (or approval needed), blockers/decisions needed, and
git status --short.
```

## 14. Development workflow for every feature

Use this loop for each implementation stage:

```text
REQUIREMENT
    â†“
DESIGN
    â†“
IMPLEMENT A SMALL FEATURE
    â†“
RUN A TEST
    â†“
INSPECT THE SIMULATION
    â†“
RECORD THE RESULT
    â†“
FIX OR ACCEPT
    â†“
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

**Status snapshot:** 2026-12-26 15:50 local. This table supersedes the older status prose in this plan. See [README.md](README.md), [PROGRESS.md](PROGRESS.md), and [docs/requirements.md](docs/requirements.md) for the shared G0–G6 gate definitions.

| Area | Current evidence/state |
|---|---|
| Scope | CoppeliaSim simulation only. Not medical/lab equipment, hardware control, or safety certification. |
| Simulator/API | Baseline is CoppeliaSim Edu 4.11, ZeroMQ Remote API v2, default `127.0.0.1:24020`. Capture exact About-dialog build for each run; the latest failure record has no simulator version. |
| Models/assets | UR5 and RG2 are CoppeliaSim library-derived prototype assets. Redistribution rights are unresolved; `.ttm` and `.ttt` files are excluded from source archives. |
| Offline checks | Fake-simulator tests and configuration validation verify code/configuration behavior only. |
| Preflight/home | The [historical home-only log](results/phase2_home_only_live_measured.log) reports 0.507 mm TCP position error for its specific saved scene. The [latest startup log](results/home_ik_startup_joint_hold_20261226_1546.log) fails the dynamic hold limit before home motion. |
| Motion safety | **Blocked.** The latest startup log records 0.000455043398 rad against 0.00001 rad allowed. A [retained full-task record](results/trial-ac05d95c60e64d8ea3cac466f32f1572.json) also failed at HOME on UR5/Table collision. |
| Contact grasp | **Not passed.** The retained full-task failure did not reach GRASP; there is no live bilateral-contact/held-transfer/release pass. |
| Placement scoring | **Offline implemented; live blocked.** Simulation-only geometric-centre/world-frame reference, approved metadata, and strict under-5-mm runtime/scoring threshold agree. No prerequisite contact transfer has passed live review. |
| Repeatability | **Offline safeguards implemented; not run.** Batch IDs/indexes, reset verification, immutable records, identifiers, ordered aggregation, and safety-stop handling are enforced. No live batch exists. |
| CLI | `src.pick_and_place` is the current entry point. `src.cli` remains planned and is not implemented. |

### Superseded conclusions

- The historical 46-step kinematic probe and its zero-collision result do not establish dynamic joint holding or live path safety.
- Earlier statements that the collision blocker was resolved, Package 3 passed, or a specific motor-mode cause was confirmed are superseded by later startup-drift and UR5/Table-collision evidence.
- Historical attachment-mode placement measurements do not establish contact grasp, the under-5-mm acceptance target, or repeatability.
- Offline tests do not establish CoppeliaSim physics, live contact, or hardware behavior.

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

## Definition of done â€” first complete LabForge milestone

The first complete milestone is achieved when:

- A clean start or documented prepared-scene workflow connects to CoppeliaSim and validates the expected scene before motion.
- Robot, gripper, tube, fixtures, frames, and configuration are validated against the chosen workcell.
- A terminal command runs the fixed-position task with explicit stages, safe failure handling, and no unintended collision.
- The tube is picked and placed using simulated contact, not an object-parenting shortcut.
- Placement is measured against a documented reference point; the repeated-trial targets in Phase 5 pass.
- Run configuration, outcome, measurements, and failure details are saved and reproducible from the README.

**End goal:** A reproducible, documented, code-first robotics simulation. Attachment-mode success is useful prototype evidence but does not satisfy this physics-based milestone.
