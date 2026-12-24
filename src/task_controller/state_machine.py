"""Offline-testable task sequencing for the prototype pick-and-place cell."""

from enum import Enum


class TaskState(str, Enum):
    IDLE = "idle"
    VALIDATING = "validating"
    READY = "ready"
    HOME = "home"
    GRIPPER_OPEN = "gripper_open"
    SOURCE_APPROACH = "source_approach"
    APPROACH = "approach"
    GRASP = "grasp"
    LIFT = "lift"
    DESTINATION_APPROACH = "destination_approach"
    LOWER = "lower"
    RELEASE = "release"
    RETREAT = "retreat"
    RETURN_HOME = "return_home"
    PATH_CHECK = "path_check"
    COMPLETE = "complete"
    FAILED = "failed"


_NEXT = {
    TaskState.IDLE: {TaskState.VALIDATING},
    TaskState.VALIDATING: {TaskState.READY},
    TaskState.READY: {TaskState.HOME, TaskState.PATH_CHECK},
    TaskState.HOME: {TaskState.GRIPPER_OPEN},
    TaskState.GRIPPER_OPEN: {TaskState.SOURCE_APPROACH},
    TaskState.SOURCE_APPROACH: {TaskState.APPROACH},
    TaskState.APPROACH: {TaskState.GRASP},
    TaskState.GRASP: {TaskState.LIFT},
    TaskState.LIFT: {TaskState.DESTINATION_APPROACH},
    TaskState.DESTINATION_APPROACH: {TaskState.LOWER},
    TaskState.LOWER: {TaskState.RELEASE},
    TaskState.RELEASE: {TaskState.RETREAT},
    TaskState.RETREAT: {TaskState.RETURN_HOME},
    TaskState.RETURN_HOME: {TaskState.COMPLETE},
    TaskState.PATH_CHECK: {TaskState.COMPLETE},
}


class TaskStateMachine:
    def __init__(self):
        self.state = TaskState.IDLE
        self.failure = None
        self.history = [self.state]

    def transition(self, target):
        target = TaskState(target)
        if target == TaskState.FAILED and self.state not in (TaskState.COMPLETE, TaskState.FAILED):
            self.state = target
            self.history.append(target)
            return
        if target not in _NEXT.get(self.state, set()):
            raise RuntimeError(f"Illegal task transition: {self.state.value} -> {target.value}")
        self.state = target
        self.history.append(target)

    def fail(self, error):
        self.failure = f"{type(error).__name__}: {error}"
        if self.state not in (TaskState.COMPLETE, TaskState.FAILED):
            self.transition(TaskState.FAILED)
