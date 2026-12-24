"""UR5 + RG2 pick-and-place prototype with an attachment-based grasp.

Build from an empty scene once, then run or preflight the saved LabForge scene:

    python -m src.pick_and_place --build-scene
    python -m src.pick_and_place --preflight
    python -m src.pick_and_place
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
from typing import Sequence

import numpy as np
import yaml
from dotenv import load_dotenv

from .kinematics import Arm, quat_to_matrix

ROOT = Path(__file__).resolve().parents[1]
RG2_MODEL = ROOT / "simulation" / "models" / "grippers" / "RG2_LabForge.ttm"
SCENE_OUT = ROOT / "simulation" / "scenes" / "LabForge.ttt"
JOINT_PATHS = ["/UR5/joint" + "/link/joint" * i for i in range(6)]
FLANGE_PATH = JOINT_PATHS[-1] + "/link/connection"
JAW_PATH = "/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint"
TCP_PATH = "/RG2/attachPoint"
ANCHOR_PATH = "/WorldAnchor"
MODEL_ROOTS = ("/UR5", "/RG2")
BUILD_OBJECT_PATHS = (
    *MODEL_ROOTS,
    ANCHOR_PATH,
    "/Table",
    "/SourcePad",
    "/DestinationPad",
    "/TestTube",
)
REQUIRED_OBJECT_PATHS = (
    *MODEL_ROOTS,
    "/UR5/Script",
    *JOINT_PATHS,
    FLANGE_PATH,
    "/RG2/Script",
    JAW_PATH,
    TCP_PATH,
    ANCHOR_PATH,
    "/Table",
    "/SourcePad",
    "/DestinationPad",
    "/TestTube",
)

# From the recorded RG2 run: mesh gap (m) is roughly joint position + 0.047
JAW_OPEN = 0.0      # about 47 mm
JAW_HOLD = -0.031   # about 16 mm
APPROACH = 0.12     # hover height above the grasp point
GRASP_HEIGHT = 0.075  # above the tube base


def load_yaml(name):
    return yaml.safe_load((ROOT / "config" / name).read_text(encoding="utf-8"))


def floats(value):
    for name in ("getdata", "data", "tolist"):
        method = getattr(value, name, None)
        if callable(method):
            value = method()
            break
    return np.asarray(value, float).ravel()


def _scene_object_or_none(scene, path):
    try:
        return scene.getObject(path)
    except Exception as exc:
        message = str(exc).lower()
        if "object was not found" in message and path.lower() in message:
            return None
        raise RuntimeError(f"Could not inspect scene object {path}: {exc}") from exc


def resolve_required_objects(scene):
    objects = {}
    missing = []
    for path in REQUIRED_OBJECT_PATHS:
        obj = _scene_object_or_none(scene, path)
        if obj is None:
            missing.append(path)
        else:
            objects[path] = obj
    if missing:
        raise RuntimeError(
            "Prepared LabForge scene is missing required objects: "
            + ", ".join(missing)
        )
    return objects


def parse_args(argv: Sequence[str] | None = None):
    parser = argparse.ArgumentParser(
        description="Build or run the LabForge pick-and-place prototype."
    )
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument(
        "--build-scene",
        action="store_true",
        help="build and save the workcell from the currently open empty scene, without running it",
    )
    modes.add_argument(
        "--preflight",
        action="store_true",
        help="load the saved LabForge scene and validate its required objects without moving",
    )
    return parser.parse_args(argv)


def stop_if_running(sim):
    """Stop the simulator whenever it is running, including partial start failures."""
    if int(sim.scene.simulation.state) != 0:
        sim.scene.simulation.stop()


class Cell:
    def __init__(self, sim):
        self.sim = sim
        self.scene = sim.scene
        self.workspace = load_yaml("workspace.yaml")
        self.tube_cfg = load_yaml("test_tube.yaml")["test_tube"]
        self.table_z = self.workspace["robot"]["base_position"][2]
        self.jaw_target = JAW_OPEN

    # ---------- scene ----------
    def disc(self, name, radius, height, pos):
        shape = self.scene.createObject({
            "type": "shape", "name": name,
            "cylinder": {"radius": radius, "length": height, "open": False},
            "dynamics.dynamic": False,
        })
        shape.setBoolProperty("dynamics.dynamic", False)
        shape.respondable = False
        shape.setPose([*pos, 0.0, 0.0, 0.0, 1.0])
        return shape

    def disable_script(self, path):
        holder = self.scene.getObject(path)
        self.sim.Object(holder.script.handle).setBoolProperty("enabled", False)

    def build(self):
        existing = [
            path for path in BUILD_OBJECT_PATHS
            if _scene_object_or_none(self.scene, path) is not None
        ]
        if existing:
            raise RuntimeError(
                f"{', '.join(existing)} already exists. Use a new empty scene with --build-scene."
            )

        install = Path(os.getenv("COPPELIASIM_ROOT") or
                       r"C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu")
        ur5_file = install / "models" / "robots" / "non-mobile" / "UR5.ttm"
        for file in (ur5_file, RG2_MODEL):
            if not file.is_file():
                raise RuntimeError(f"Model not found: {file}")

        base = self.workspace["robot"]["base_position"]
        ur5, _ = self.scene.loadModel(str(ur5_file))
        ur5.setPose([*base, *floats(ur5.getPose())[3:]])
        self.disable_script("/UR5/Script")  # the demo script would fight our targets

        self.joints = [self.scene.getObject(p) for p in JOINT_PATHS]
        rg2, _ = self.scene.loadModel(str(RG2_MODEL))
        self.gripper = rg2
        self.jaw = self.scene.getObject(
            "/RG2/rightJoint/rightLink/rightJoint/rightLink/openCloseJoint")
        self.tcp = self.scene.getObject("/RG2/attachPoint")

        flange = self.scene.getObject(FLANGE_PATH)
        mount = floats(flange.getPose())
        rg2.parent = flange.handle
        rg2.setPose(mount.tolist())
        wrist = floats(self.joints[-1].getPose())[:3]
        if (np.linalg.norm(floats(self.tcp.getPose())[:3] - wrist)
                <= np.linalg.norm(mount[:3] - wrist)):
            raise RuntimeError("RG2 is mounted backwards; check the flange orientation")

        # World anchor used to release objects without changing their pose
        self.anchor = self.scene.createObject({"type": "dummy", "name": "WorldAnchor", "size": 0.001})

        self.disc("Table", 0.55, 0.02, [base[0], base[1], self.table_z - 0.015])
        racks = self.workspace["racks"]
        self.source = np.array(racks["source"]["position"], float)
        self.dest = np.array(racks["destination"]["position"], float)
        for name, pos in (("SourcePad", self.source), ("DestinationPad", self.dest)):
            self.disc(name, 0.03, 0.004, [pos[0], pos[1], pos[2] - 0.002])

        length = self.tube_cfg["length"]
        self.tube = self.disc("TestTube", self.tube_cfg["outer_diameter"] / 2, length,
                              [self.source[0], self.source[1], self.source[2] + length / 2])

    def bind(self):
        objects = resolve_required_objects(self.scene)
        self.ur5 = objects["/UR5"]
        self.joints = [objects[path] for path in JOINT_PATHS]
        self.gripper = objects["/RG2"]
        self.jaw = objects[JAW_PATH]
        self.tcp = objects[TCP_PATH]
        self.anchor = objects[ANCHOR_PATH]
        self.tube = objects["/TestTube"]
        racks = self.workspace["racks"]
        self.source = np.array(racks["source"]["position"], float)
        self.dest = np.array(racks["destination"]["position"], float)

    def build_arm(self):
        poses = [floats(j.getPose()) for j in self.joints]
        tcp = floats(self.tcp.getPose())
        bounds = np.array([floats(j.bounds) for j in self.joints])
        self.q = np.array([float(j.jointPosition) for j in self.joints])
        self.arm = Arm(
            [p[:3] for p in poses], [quat_to_matrix(p[3:])[:, 2] for p in poses],
            tcp[:3], quat_to_matrix(tcp[3:]), self.q, bounds[:, 0], bounds[:, 1])

    # ---------- motion ----------
    def step(self):
        position = float(self.jaw.jointPosition)
        # The RG2 script stays the only joint writer; toggling its signal holds the jaw
        self.scene._call(self.scene.handle, "setIntProperty", "signal.RG2_open",
                         1 if position < self.jaw_target else 0)
        self.sim.self.step()
        if int(self.scene.simulation.state) == 0:
            raise RuntimeError("CoppeliaSim stopped during task execution.")

    def command(self, q):
        for joint, value in zip(self.joints, q):
            joint.targetPos = float(value)

    def move_joints(self, q_goal, speed=0.6):
        """Quintic joint-space move with zero start and end velocity."""
        start = self.q.copy()
        duration = max(1.0, 1.875 * np.abs(q_goal - start).max() / speed)
        steps = int(np.ceil(duration / float(self.scene.simulation.timeStep)))
        for i in range(1, steps + 1):
            s = i / steps
            self.command(start + (q_goal - start) * (10 * s**3 - 15 * s**4 + 6 * s**5))
            self.step()
        self.q = np.array(q_goal, float)

    def settle(self, expected, tolerance=0.01, max_steps=600):
        for _ in range(max_steps):
            error = np.linalg.norm(floats(self.tcp.getPose())[:3] - expected)
            if error < tolerance:
                return
            self.step()
        raise RuntimeError(f"Robot did not reach target; TCP error {error * 1000:.1f} mm")

    def solve(self, pos, seed=None):
        return self.arm.solve(pos, self.tool_down, self.q if seed is None else seed,
                              min_z=self.table_z + 0.05)

    def move_to(self, label, pos):
        print(f"-> {label}")
        self.move_joints(self.solve(pos))
        self.settle(pos)

    def move_line(self, label, start, end, spacing=0.01):
        print(f"-> {label}")
        count = max(1, int(np.ceil(np.linalg.norm(end - start) / spacing)))
        for i in range(1, count + 1):
            q = self.solve(start + (end - start) * i / count)
            if np.abs(q - self.q).max() > 0.5:
                raise RuntimeError(f"IK branch jump during {label}")
            self.follow(q)
        self.settle(end)

    def follow(self, q_goal, seconds=0.12):
        start = self.q.copy()
        steps = max(1, int(round(seconds / float(self.scene.simulation.timeStep))))
        for i in range(1, steps + 1):
            self.command(start + (q_goal - start) * i / steps)
            self.step()
        self.q = q_goal

    def set_jaw(self, target, label):
        print(f"-> {label}")
        self.jaw_target = target
        for _ in range(1000):
            self.step()
            if abs(float(self.jaw.jointPosition) - target) < 0.004:
                return
        raise RuntimeError(f"Gripper did not reach {label} position")

    def reparent(self, child, parent):
        world = floats(child.getPose()).tolist()
        child.parent = parent.handle
        child.setPose(world)

    # ---------- task ----------
    def run(self):
        grasp = self.source + [0, 0, GRASP_HEIGHT]
        place = self.dest + [0, 0, GRASP_HEIGHT]
        up = np.array([0, 0, APPROACH])
        home = np.array([0.0, self.source[1], grasp[2] + 0.22])

        # Tool pointing down; try several yaws and keep the first that reaches everything
        for yaw in np.radians([0, 90, -90, 180, 45, -45]):
            c, s = np.cos(yaw), np.sin(yaw)
            self.tool_down = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1]])
            try:
                seed = self.q
                for point in (home, grasp + up, grasp, place + up, place):
                    seed = self.solve(point, seed)
                break
            except RuntimeError:
                continue
        else:
            raise RuntimeError("Targets are unreachable; adjust config/workspace.yaml")

        self.move_to("home", home)
        self.set_jaw(JAW_OPEN, "open gripper")
        self.move_to("above source", grasp + up)
        self.move_line("approach", grasp + up, grasp)
        self.set_jaw(JAW_HOLD, "close gripper")
        self.reparent(self.tube, self.gripper)  # simplified attachment
        self.move_line("lift", grasp, grasp + up)
        self.move_to("above destination", place + up)
        self.move_line("lower", place + up, place)
        self.reparent(self.tube, self.anchor)
        self.set_jaw(JAW_OPEN, "release")
        self.move_line("retreat", place, place + up)
        self.move_to("home", home)

        expected = self.dest + [0, 0, self.tube_cfg["length"] / 2]
        error = np.linalg.norm(floats(self.tube.getPose())[:3] - expected)
        print(f"Tube placement error: {error * 1000:.1f} mm")
        if error > 0.015:
            raise RuntimeError("Task failed: tube is outside the 15 mm tolerance")
        print("Pick-and-place PASSED")


def main(argv: Sequence[str] | None = None):
    args = parse_args(argv)
    load_dotenv(ROOT / ".env")
    import sim
    from sim.zmqremoteapi import ZMQRemoteAPI

    host = os.getenv("COPPELIASIM_HOST") or "127.0.0.1"
    port_value = os.getenv("COPPELIASIM_PORT") or "24020"
    try:
        broker_port = int(port_value)
        if not 1 <= broker_port <= 65535:
            raise ValueError
    except ValueError as exc:
        raise RuntimeError(
            f"Invalid COPPELIASIM_PORT value {port_value!r}; expected a port from 1 to 65535."
        ) from exc

    client = ZMQRemoteAPI(host=host, broker_port=broker_port)
    sim.Object._callMethod = client.call
    start_attempted = False
    try:
        if int(sim.scene.simulation.state) != 0:
            raise RuntimeError("Stop the CoppeliaSim simulation before using LabForge.")

        if args.build_scene:
            cell = Cell(sim)
            cell.build()
            cell.bind()
            sim.scene.save(str(SCENE_OUT))
            print(f"Built and saved the LabForge scene to {SCENE_OUT}")
            return 0

        if not SCENE_OUT.is_file():
            raise RuntimeError(
                f"Prepared scene not found: {SCENE_OUT}. "
                "Open a new empty scene and run with --build-scene first."
            )

        sim.app.loadScene(str(SCENE_OUT))
        if int(sim.scene.simulation.state) != 0:
            raise RuntimeError("The saved LabForge scene did not load in a stopped state.")
        cell = Cell(sim)
        cell.bind()
        print(f"LabForge scene preflight passed at {host}:{broker_port}.")
        if args.preflight:
            return 0

        cell.disable_script("/UR5/Script")
        sim.self.setStepping(True)
        start_attempted = True
        sim.scene.simulation.start()
        sim.self.step()
        cell.build_arm()
        cell.command(cell.q)
        cell.run()
        return 0
    finally:
        try:
            if start_attempted:
                stop_if_running(sim)
        finally:
            client.cleanup()


if __name__ == "__main__":
    raise SystemExit(main())
