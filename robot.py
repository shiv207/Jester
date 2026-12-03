"""Magician port discovery and the controller used by both JESTER interfaces."""

from __future__ import annotations

import os
import time
from dataclasses import dataclass

from serial.tools import list_ports

from jester_pydobot import Dobot
from jester_pydobot.limits import (
    ARRIVAL_TOLERANCE_DEG,
    HARD_LIMITS,
    HOME_JOINTS,
    OPERATING_LIMITS,
    MotionError,
    clamp_leader,
    joint_error,
    validate_joints,
)


ROLES = ("leader", "follower")

@dataclass(frozen=True)
class RobotPose:
    x: float
    y: float
    z: float
    r: float
    j1: float
    j2: float
    j3: float
    j4: float

    @property
    def joints(self) -> tuple[float, float, float, float]:
        return self.j1, self.j2, self.j3, self.j4


def format_joints(joints) -> str:
    return "  ".join(f"J{index} {value:6.1f}°" for index, value in enumerate(joints, 1))


def format_pose(pose: RobotPose) -> str:
    return f"X {pose.x:6.1f}  Y {pose.y:6.1f}  Z {pose.z:5.1f}  R {pose.r:5.1f}"


def _port_key(port: str) -> str:
    if port.upper().startswith("COM") and port[3:].isdigit():
        return port.upper()
    return os.path.realpath(port).replace("/dev/tty.", "/dev/cu.")


def _is_usb_serial(port) -> bool:
    device = port.device.lower()
    return "usbserial" in device or "usbmodem" in device or "ttyusb" in device or (
        port.vid is not None and (device.startswith("com") or "ttyacm" in device)
    )


def print_serial_ports() -> None:
    ports = sorted(list_ports.comports(), key=lambda port: port.device)
    if not ports:
        print("No serial ports found.")
    for port in ports:
        marker = " (USB)" if _is_usb_serial(port) else ""
        print(f"{port.device}{marker}  {port.description or ''}")


def _discover_ports() -> list[str]:
    ports = {}
    for port in sorted(list_ports.comports(), key=lambda port: port.device):
        if _is_usb_serial(port):
            ports.setdefault(_port_key(port.device), port.device)
    return list(ports.values())


def pair_leader_follower(
    leader_port: str | None,
    follower_port: str | None,
    swap: bool = False,
) -> tuple[str, str]:
    if not (leader_port and follower_port):
        specified = leader_port or follower_port
        ports = [p for p in _discover_ports() if not specified or _port_key(p) != _port_key(specified)]
        expected = 1 if specified else 2
        if len(ports) != expected:
            raise RuntimeError(
                f"Expected {expected} unassigned USB serial port(s), found {len(ports)}. "
                "Use --list-ports, then assign --leader and --follower explicitly."
            )
        if leader_port is None:
            leader_port = ports.pop(0)
        if follower_port is None:
            follower_port = ports.pop(0)
    if _port_key(leader_port) == _port_key(follower_port):
        raise RuntimeError("Leader and follower must use different physical serial ports.")
    return (follower_port, leader_port) if swap else (leader_port, follower_port)


class RobotController:
    def __init__(self, port: str) -> None:
        self.port = port
        self._device = Dobot(port=port)
        self.actual: RobotPose | None = None
        self.home_pose: RobotPose | None = None
        self.moving = False
        self.sucking = False

    def __enter__(self) -> RobotController:
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        try:
            self._device.close()
        except Exception as cleanup_error:
            if exc is None:
                raise
            exc.add_note(f"{self.port} cleanup failed: {cleanup_error}")

    def read_pose(self) -> RobotPose:
        pose = RobotPose(*self._device.checked_pose())
        validate_joints(pose.joints, HARD_LIMITS, f"{self.port} measured pose")
        self.actual = pose
        return pose

    def check_starting_pose(self) -> None:
        validate_joints(self.read_pose().joints, OPERATING_LIMITS, f"{self.port} starting pose")

    def arm(self) -> None:
        self._device.prepare_motion()

    def stop(self) -> None:
        self.moving = False
        self._device.stop()

    def start_home(self) -> None:
        self.home_pose = None
        self.arm()
        self.moving = self._device.move_joints(HOME_JOINTS)

    def poll_home(self) -> RobotPose | None:
        if self.moving:
            self.poll_move()
            if self.moving:
                return None
        pose = self.read_pose()
        if joint_error(pose.joints, HOME_JOINTS) > ARRIVAL_TOLERANCE_DEG:
            raise MotionError(f"{self.port} did not reach shared home")
        self.stop()
        self.home_pose = pose
        return pose

    def home(self) -> RobotPose:
        self.start_home()
        while (pose := self.poll_home()) is None:
            time.sleep(0.05)
        return pose

    def poll_move(self) -> RobotPose:
        values, complete = self._device.poll_motion()
        self.actual = RobotPose(*values)
        self.moving = not complete
        return self.actual

    def follow(self, leader: RobotPose, source_deadline: float) -> None:
        target = clamp_leader(leader.joints)
        self.moving = self._device.move_joints(target, source_deadline=source_deadline)

    def read_suction(self) -> bool:
        self.sucking = self._device.suction()
        return self.sucking

    def set_suction(self, enable: bool) -> None:
        self._device.suck(enable)
        self.sucking = enable
