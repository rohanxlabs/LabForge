"""Offline test: runs the whole task against a fake simulator (no physics)."""

from contextlib import redirect_stderr
from io import StringIO
import sys
import types
from unittest.mock import patch

import numpy as np

from src.kinematics import Arm
import src.pick_and_place as pick_and_place
from src.pick_and_place import (
    BUILD_OBJECT_PATHS,
    REQUIRED_OBJECT_PATHS,
    Cell,
    parse_args,
    resolve_required_objects,
    stop_if_running,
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


def test_build_rejects_existing_workcell_objects_before_modifying_scene():
    scene = FakeScene(paths=("/TestTube",))
    sim = type("Sim", (), {"scene": scene})()
    cell = Cell(sim)

    try:
        cell.build()
    except RuntimeError as exc:
        assert "/TestTube" in str(exc)
    else:
        raise AssertionError("builder accepted a conflicting workcell object")

    assert set(scene.objects) == {"/TestTube"}
    assert "/TestTube" in BUILD_OBJECT_PATHS


def test_cli_modes_are_mutually_exclusive():
    assert parse_args(["--preflight"]).preflight
    assert parse_args(["--build-scene"]).build_scene

    with redirect_stderr(StringIO()):
        try:
            parse_args(["--preflight", "--build-scene"])
        except SystemExit as exc:
            assert exc.code == 2
        else:
            raise AssertionError("CLI accepted mutually exclusive scene modes")


def test_cleanup_stops_simulation_after_partial_start():
    class Simulation:
        state = 17  # Running, despite start() potentially having raised to the client.
        stopped = False

        def stop(self):
            self.stopped = True
            self.state = 0

    simulation = Simulation()
    sim = type("Sim", (), {"scene": type("Scene", (), {"simulation": simulation})()})()
    stop_if_running(sim)

    assert simulation.stopped
    assert simulation.state == 0


def test_cleanup_leaves_stopped_simulation_alone():
    class Simulation:
        state = 0

        def stop(self):
            raise AssertionError("stop should not be called for a stopped simulation")

    sim = type("Sim", (), {"scene": type("Scene", (), {"simulation": Simulation()})()})()
    stop_if_running(sim)


def test_task_aborts_when_simulation_stops_during_step():
    class Simulation:
        state = 17

    simulation = Simulation()

    class Scene:
        handle = 1

        def __init__(self, simulation):
            self.simulation = simulation

        def _call(self, *args):
            pass

    class SteppingSelf:
        def step(self):
            simulation.state = 0

    cell = Cell.__new__(Cell)
    cell.scene = Scene(simulation)
    cell.sim = type("Sim", (), {"self": SteppingSelf()})()
    cell.jaw = type("Jaw", (), {"jointPosition": 0.0})()
    cell.jaw_target = 0.0

    try:
        cell.step()
    except RuntimeError as exc:
        assert "stopped during task execution" in str(exc)
    else:
        raise AssertionError("task continued after CoppeliaSim stopped")


def test_main_cleans_up_after_external_simulation_stop():
    class Simulation:
        state = 0
        stop_calls = 0

        def start(self):
            self.state = 17

        def stop(self):
            self.stop_calls += 1
            self.state = 0

    simulation = Simulation()
    sim = types.ModuleType("sim")
    sim.__path__ = []
    sim.scene = type("Scene", (), {"simulation": simulation})()
    sim.app = type("App", (), {"loadScene": lambda self, path: None})()
    sim.self = type(
        "Self",
        (),
        {"setStepping": lambda self, enabled: None, "step": lambda self: None},
    )()
    sim.Object = type("Object", (), {})

    clients = []

    class Remote:
        def __init__(self, **kwargs):
            self.cleaned = False
            clients.append(self)

        def call(self, *args):
            pass

        def cleanup(self):
            self.cleaned = True

    remote_module = types.ModuleType("sim.zmqremoteapi")
    remote_module.ZMQRemoteAPI = Remote

    class StoppingCell:
        def __init__(self, sim):
            self.q = []

        def bind(self):
            pass

        def disable_script(self, path):
            pass

        def build_arm(self):
            pass

        def command(self, joints):
            pass

        def run(self):
            simulation.state = 0
            raise RuntimeError("CoppeliaSim stopped during task execution.")

    with patch.dict(sys.modules, {"sim": sim, "sim.zmqremoteapi": remote_module}):
        with patch.object(pick_and_place, "Cell", StoppingCell):
            try:
                pick_and_place.main([])
            except RuntimeError as exc:
                assert "stopped during task execution" in str(exc)
            else:
                raise AssertionError("main swallowed the external-stop failure")

    assert simulation.state == 0
    assert simulation.stop_calls == 0
    assert len(clients) == 1 and clients[0].cleaned


def run_tests():
    tests = (
        test_full_sequence,
        test_preflight_resolves_required_scene_objects,
        test_preflight_reports_missing_scene_objects,
        test_preflight_surfaces_unexpected_api_errors,
        test_build_rejects_existing_workcell_objects_before_modifying_scene,
        test_cli_modes_are_mutually_exclusive,
        test_cleanup_stops_simulation_after_partial_start,
        test_cleanup_leaves_stopped_simulation_alone,
        test_task_aborts_when_simulation_stops_during_step,
        test_main_cleans_up_after_external_simulation_stop,
    )
    for test in tests:
        test()
        print(f"PASS {test.__name__}")


if __name__ == "__main__":
    run_tests()
