# CoppeliaSim compatibility and asset audit

The UR5 model loaded in the read-only audit scene has been inventoried; see [the UR5 asset report](robot_asset_audit.md). The loaded RG2 candidate has also been inspected; see the [RG2 read-only engineering audit](grippers/rg2_asset_audit.md) and [robot/gripper interface comparison](grippers/gripper_comparison.md). These inspections do not select a final robot or gripper for LabForge.

## Installed version and API

- **Product:** CoppeliaSim Edu
- **Installed version:** 4.11, verified from `Setup.log` in the installation directory. The exact patch/revision is not recorded there; confirm it in CoppeliaSim's About dialog.
- **Installation root:** `C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu`
- **Remote server files:** `addOns\ZMQ remote API server.lua` and `addOns\ZMQRemoteAPI-2-server.lua` are present.
- **Python client:** `coppeliasim-python` 4.11.0.post2 is present in the project virtual environment. `requirements.txt` now declares the v2 client.

ZeroMQ is the transport; the remote API version identifies the API/client generation, not a different ZeroMQ transport protocol. The v1 client exposes the function-oriented `sim-1` API. The v2 client exposes the object-oriented `sim-2` API. CoppeliaSim 4.11 introduced `sim-2` and uses its Python wrapper by default. Use only `coppeliasim-python` and the v2 object API for this installation; do not use or install the deprecated `coppeliasim-zmqremoteapi-client` v1 client alongside it.

Official references:

- [ZeroMQ Remote API, version 2](https://manual.coppeliarobotics.com/zmqRemoteApi2Overview.html)
- [ZeroMQ Remote API, version 1](https://manual.coppeliarobotics.com/zmqRemoteApiOverview.html)
- [CoppeliaSim version history](https://manual.coppeliarobotics.com/versionInfo.html)

## Live connection validation

Tested on 2026-12-21 against a running CoppeliaSim Edu 4.11 blank scene:

- **Command:** `python -m src.smoke_test`, after activating `.venv`
- **Interpreter:** Python 3.14.0 from the project virtual environment
- **Client:** `coppeliasim-python` 4.11.0.post2
- **Endpoint:** `127.0.0.1:24020`
- **Connection:** Remote API v2 connected successfully
- **Stepping:** synchronized mode; 10/10 `sim.self.step()` calls completed
- **Shutdown:** simulation stopped and `remote_api.cleanup()` completed

The first attempt from an unactivated shell resolved the global Python interpreter and failed before trying the API with `ModuleNotFoundError: No module named 'dotenv'`. Activating `.venv` and rerunning the documented command passed. The machine's registered Python versions were 3.14 and 3.11; the stated Python 3.15 environment was not present in this workspace. The installed v2 client supports the tested Python 3.14 runtime.

This validates only connection and synchronized stepping in the blank scene. No robot motion was implemented, and no robot scene was created.

## Robot arm and manipulator candidates

The following model files exist under `models\robots\non-mobile`. Paths are relative to the installation root above. Presence on disk does not confirm their Model Browser presentation, configuration, or suitability for this workcell.

| Model file | Source path |
|---|---|
| 7 DoF manipulator | `models\robots\non-mobile\7 DoF manipulator.ttm` |
| ABB IRB 140 | `models\robots\non-mobile\ABB IRB 140.ttm` |
| ABB IRB 360 | `models\robots\non-mobile\ABB IRB 360.ttm` |
| ABB IRB 4600-40-255 | `models\robots\non-mobile\ABB IRB 4600-40-255.ttm` |
| ABB YuMi | `models\robots\non-mobile\ABB YuMi.ttm` |
| Adept Quattro 650HS | `models\robots\non-mobile\Adept Quattro 650HS.ttm` |
| Baxter | `models\robots\non-mobile\Baxter.ttm` |
| Dobot Magician | `models\robots\non-mobile\Dobot Magician.ttm` |
| FrankaEmikaPanda | `models\robots\non-mobile\FrankaEmikaPanda.ttm` |
| Jaco arm | `models\robots\non-mobile\Jaco arm.ttm` |
| KUKA LBR iiwa 14 R820 | `models\robots\non-mobile\KUKA LBR iiwa 14 R820.ttm` |
| KUKA LBR iiwa 7 R800 | `models\robots\non-mobile\KUKA LBR iiwa 7 R800.ttm` |
| KUKA LBR4+ | `models\robots\non-mobile\KUKA LBR4+.ttm` |
| Mico arm | `models\robots\non-mobile\Mico arm.ttm` |
| Mirobot | `models\robots\non-mobile\Mirobot.ttm` |
| MTB robot | `models\robots\non-mobile\MTB robot.ttm` |
| Niryo One | `models\robots\non-mobile\Niryo One.ttm` |
| P-Arm | `models\robots\non-mobile\P-Arm.ttm` |
| PhantomX Pincher | `models\robots\non-mobile\PhantomX Pincher.ttm` |
| Sawyer | `models\robots\non-mobile\Sawyer.ttm` |
| Stewart platform | `models\robots\non-mobile\Stewart platform.ttm` |
| uarm with gripper | `models\robots\non-mobile\uarm with gripper.ttm` |
| uarm | `models\robots\non-mobile\uarm.ttm` |
| UR10 | `models\robots\non-mobile\UR10.ttm` |
| UR3 | `models\robots\non-mobile\UR3.ttm` |
| UR5 | `models\robots\non-mobile\UR5.ttm` |

These are candidates only. Compare reachable workspace, degrees of freedom, joint types/limits, control modes, tool frame, and fixture clearance in the GUI before selecting a robot.

## Gripper candidates

The following model files exist under `models\components\grippers`:

| Model file | Source path |
|---|---|
| ABB YuMi gripper | `models\components\grippers\ABB YuMi gripper.ttm` |
| Barrett Hand (simplified) | `models\components\grippers\Barrett Hand (simplified).ttm` |
| Barrett Hand | `models\components\grippers\Barrett Hand.ttm` |
| Baxter gripper | `models\components\grippers\Baxter gripper.ttm` |
| Baxter vacuum cup | `models\components\grippers\Baxter vacuum cup.ttm` |
| Franka gripper | `models\components\grippers\Franka gripper.ttm` |
| Jaco hand | `models\components\grippers\Jaco hand.ttm` |
| Mico hand | `models\components\grippers\Mico hand.ttm` |
| P-Grip-right-angle | `models\components\grippers\P-Grip-right-angle.ttm` |
| P-Grip-straight | `models\components\grippers\P-Grip-straight.ttm` |
| RG2 | `models\components\grippers\RG2.ttm` |
| ROBOTIQ 85 | `models\components\grippers\ROBOTIQ 85.ttm` |
| suction pad | `models\components\grippers\suction pad.ttm` |

RG2, ROBOTIQ 85, Franka gripper, ABB YuMi gripper, and Baxter gripper are plausible parallel-gripper candidates by model name. The loaded RG2 candidate has received both a [read-only audit](grippers/rg2_asset_audit.md) and [functional characterization](grippers/rg2_functional_test.md). The other candidates still require inspection of their mechanism, control interface, opening range, and mounting geometry. No gripper is selected.

## Fixtures and example scenes

Relevant installed fixture files:

| Model file | Source path | Audit note |
|---|---|---|
| generic tray | `models\equipment\generic tray.ttm` | Generic tray, not a verified tube rack |
| rack | `models\furniture\shelves-cupboards-racks\rack.ttm` | Generic furniture rack, not a verified tube rack |
| customizable table | `models\furniture\tables\customizable table.ttm` | Generic table |
| conference table | `models\furniture\tables\conference table.ttm` | Generic table |
| diningTable | `models\furniture\tables\diningTable.ttm` | Generic table |
| high table | `models\furniture\tables\high table.ttm` | Generic table |

No test-tube rack/holder model was found by filename in the inspected model directories.

Relevant installed scene files:

| Scene | Source path | Potential relevance |
|---|---|---|
| pickAndPlaceDemo | `scenes\pickAndPlaceDemo.ttt` | Pick-and-place example |
| controlledViaRemoteApi | `scenes\controlTypeExamples\controlledViaRemoteApi.ttt` | Remote-control example |
| controlledViaZmq | `scenes\controlTypeExamples\controlledViaZmq.ttt` | ZeroMQ example |
| movementViaRemoteApi | `scenes\messaging\movementViaRemoteApi.ttt` | Remote movement example |
| zeromqDemo-python | `scenes\messaging\zeromqDemo-python.ttt` | Python/ZeroMQ example |
| simpleManipulatorPathPlanning | `scenes\pathPlanning\simpleManipulatorPathPlanning.ttt` | Manipulator planning example |
| ikPathGeneration | `scenes\kinematics\ikPathGeneration.ttt` | IK example |
| redundantRobot-python | `scenes\tutorials\InverseKinematics\redundantRobot-python.ttt` | Python IK example |

Scene contents have not been opened or verified; these names indicate examples to inspect, not proof of matching robot/gripper assets.

## GUI inspection still required

- Confirm the exact full simulator version and revision in **Help → About**.
- Inspect candidate models in the Model Browser and record DOF, joint names/types/limits, controller modes, reach, tool frame, and licenses.
- Inspect gripper joints, coupling, opening limits, model mounting points, and compatibility with shortlisted arms.
- Open the example scenes to confirm their contents and API generation.
- Confirm the actual tube/rack geometry and workspace measurements.
- Enable/check the v2 add-on and run a controlled connectivity test before claiming the API connection works.
