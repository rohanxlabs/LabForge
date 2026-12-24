"""Offline test: runs the whole task against a fake simulator (no physics)."""

import numpy as np

from src.kinematics import Arm
from src.pick_and_place import (
    REQUIRED_OBJECT_PATHS,
    Cell,
    resolve_required_objects,
)


def make_arm():
    # Approximate UR5 joint layout, upright at zero, base on the table
    base = np.array([0.0, -0.15, 0.775])
    points = base + np.array([[0, 0, .089], [0, 0, .089], [0, 0, .514],
                              [0, 0, .906], [0, .109, .906], [0, .109, 1.001]])
    axes = [[0, 0, 1], [0, 1, 0], [0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 1, 0]]
    tcp = base + [0, .336, 1.001]
    tool = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])  # tool z along world +y
    return Arm(points, axes, tcp, tool, np.zeros(6), [-6.28] * 6, [6.28] * 6)


class Fake:
    def __init__(self, pose):
        self.pose = list(pose)

    def getPose(self):
        return list(self.pose)


class FakeScene:
    def __init__(self, paths=REQUIRED_OBJECT_PATHS):
        self.objects = {path: object() for path in paths}

    def getObject(self, path):
        if path not in self.objects:
            raise Exception(
                f"object was not found, or name/path ('{path}') is ill formatted"
            )
        return self.objects[path]


class FakeCell(Cell):
    def __init__(self):
        super().__init__(sim=type("S", (), {"scene": type("Sc", (), {})()})())
        self.scene.simulation = type("T", (), {"timeStep": 0.05})()
        self.arm, self.q = make_arm(), np.zeros(6)
        self.source = np.array(self.workspace["racks"]["source"]["position"], float)
        self.dest = np.array(self.workspace["racks"]["destination"]["position"], float)
        half = self.tube_cfg["length"] / 2
        self.tube = Fake([*(self.source + [0, 0, half]), 0, 0, 0, 1])
        self.tcp = self
        self.gripper, self.anchor = "gripper", "anchor"
        self.held = None

    def getPose(self):
        return [*self.arm.chain(self.q_now)[0], 0, 0, 0, 1]

    q_now = np.zeros(6)

    def command(self, q):
        before = self.arm.chain(self.q_now)[0]
        self.q_now = np.array(q)
        if self.held:  # translate the tube with the TCP
            delta = self.arm.chain(self.q_now)[0] - before
            self.tube.pose[:3] = list(np.array(self.tube.pose[:3]) + delta)

    def step(self):
        pass

    def set_jaw(self, target, label):
        pass

    def reparent(self, child, parent):
        self.held = parent == "gripper"


def test_full_sequence():
    FakeCell().run()


def test_preflight_resolves_required_scene_objects():
    objects = resolve_required_objects(FakeScene())

    assert set(objects) == set(REQUIRED_OBJECT_PATHS)


def test_preflight_reports_missing_scene_objects():
    scene = FakeScene()
    del scene.objects["/RG2"]

    try:
        resolve_required_objects(scene)
    except RuntimeError as exc:
        assert "/RG2" in str(exc)
    else:
        raise AssertionError("preflight accepted a scene missing /RG2")


def test_preflight_surfaces_unexpected_api_errors():
    class DisconnectedScene:
        def getObject(self, path):
            raise Exception("Remote API connection lost")

    try:
        resolve_required_objects(DisconnectedScene())
    except RuntimeError as exc:
        assert "Remote API connection lost" in str(exc)
    else:
        raise AssertionError("preflight hid a Remote API failure")


if __name__ == "__main__":
    test_full_sequence()
