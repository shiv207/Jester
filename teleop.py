"""Explicit motion states shared by the terminal and desktop controls."""

import time
from collections import deque
from enum import StrEnum

from jester_pydobot.limits import COMMAND_LIMITS

from robot import RobotController

LEADER_SAMPLE_TTL = 0.2


class Mode(StrEnum):
    PAUSED = "paused"
    HOMING = "homing"
    FOLLOWING = "following"
    FAULT = "fault"


class TeleopSession:
    def __init__(self, leader: RobotController, follower: RobotController) -> None:
        self.leader = leader
        self.follower = follower
        self.mode = Mode.PAUSED
        self.detail = "Home both arms, then start following."
        self._active: RobotController | None = None
        self._home_queue: deque[RobotController] = deque()

    def start(self) -> None:
        self._require_paused()
        if not self.leader.home_pose or not self.follower.home_pose:
            raise ValueError("Verify shared home on both arms first.")
        self.leader.read_pose()
        self.follower.check_starting_pose()
        self._active = self.follower
        self._active.arm()
        self.mode = Mode.FOLLOWING
        self.detail = "Mirroring joint angles."

    def pause(self) -> None:
        if self._active is not None:
            self._active.stop()
            self._active = None
        self._home_queue.clear()
        if self.mode != Mode.FAULT:
            self.mode = Mode.PAUSED
            self.detail = "Motion disarmed."

    def swap(self) -> None:
        self._require_paused()
        self.leader, self.follower = self.follower, self.leader
        self.detail = "Roles swapped. Start to follow in the new direction."

    def home(self, target: str) -> None:
        self._require_paused()
        robots = (self.leader, self.follower) if target == "both" else (self.robot(target),)
        for robot in robots:
            robot.home_pose = None
        for robot in robots:
            robot.check_starting_pose()
        self._home_queue.extend(robots)
        self.mode = Mode.HOMING
        self.detail = f"Returning {target} to shared home."

    def robot(self, role: str) -> RobotController:
        if role == "leader":
            return self.leader
        if role == "follower":
            return self.follower
        raise ValueError("Choose leader or follower.")

    def _require_paused(self) -> None:
        if self.mode != Mode.PAUSED:
            raise ValueError("Pause motion first." if self.mode != Mode.FAULT else
                             "Motion fault is latched. Check the arms and restart JESTER.")

    def fault(self, error: Exception) -> None:
        self.mode = Mode.FAULT
        self.detail = str(error)
        try:
            self.pause()
        except Exception as stop_error:
            self.detail += f" | Stop acknowledgement failed: {stop_error}"

    def tick(self) -> None:
        if self.mode == Mode.FOLLOWING:
            deadline = time.monotonic() + LEADER_SAMPLE_TTL
            leader_pose = self.leader.read_pose()
            if self.follower.moving:
                self.follower.poll_move()
            else:
                self.follower.follow(leader_pose, deadline)
                if not self.follower.moving:
                    self.follower.read_pose()
            limited = any(not low <= value <= high
                          for value, (low, high) in zip(leader_pose.joints, COMMAND_LIMITS))
            self.detail = "Leader input limited by the joint envelope." if limited else "Mirroring joint angles."
        elif self.mode == Mode.HOMING:
            if self._active is None:
                self._active = self._home_queue.popleft()
                self.detail = f"Homing {self._active.port}"
                self._active.start_home()
            if self._active.poll_home():
                self._active = None
                if not self._home_queue:
                    self.mode = Mode.PAUSED
                    self.detail = "Shared home verified. Motion disarmed."
