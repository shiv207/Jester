"""Dobot Magician serial helpers — JESTER protocol (monkey do · monkey follow)."""

from __future__ import annotations

import time
from dataclasses import dataclass

from serial.tools import list_ports

from pydobot import Dobot

X_MIN, X_MAX = 120.0, 300.0
Y_MIN, Y_MAX = -250.0, 250.0
Z_MIN, Z_MAX = -40.0, 140.0

# Ignore sub-mm jitter from leader readings.
FOLLOW_DEADBAND_MM = 2.0
FOLLOW_SPEED_MM_S = 200.0
FOLLOW_ACCELERATION_MM_S2 = 200.0
FACTORY_HOME_JOINTS = (0.0, 45.0, 45.0, 0.0)
HOME_TOLERANCE_DEG = 0.5


@dataclass
class RobotPose:
    x: float
    y: float
    z: float
    r: float
    j1: float = 0.0
    j2: float = 0.0
    j3: float = 0.0
    j4: float = 0.0

    @property
    def joints(self) -> tuple[float, float, float, float]:
        return self.j1, self.j2, self.j3, self.j4


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def list_serial_ports() -> list[dict]:
    return [
        {
            "device": p.device,
            "description": p.description or "",
            "hwid": p.hwid or "",
        }
        for p in list_ports.comports()
    ]


def print_serial_ports() -> None:
    rows = list_serial_ports()
    if not rows:
        print("No serial ports found.")
        return
    print("Serial ports:")
    for r in rows:
        d, blob = r["device"].lower(), f"{r['description']} {r['hwid']}".lower()
        tag = ""
        if "usbserial" in d or "1a86:" in blob or "cp210" in blob:
            tag = "  ← Dobot dongle"
        elif "bluetooth" in d or "airdop" in d:
            tag = "  (ignore)"
        print(f"  {r['device']}{tag}")


def find_dobot_ports() -> list[str]:
    skip = ("bluetooth", "debug-console", "wlan", "airdop", "iphone", "incoming")
    scored: list[tuple[int, str]] = []
    for r in list_serial_ports():
        d = r["device"]
        low = d.lower()
        blob = f"{r['description']} {r['hwid']}".lower()
        if any(s in low for s in skip):
            continue
        s = 0
        if "cu." in low:
            s += 15
        if "usbserial" in low:
            s += 60
        if "1a86:" in blob or "cp210" in blob or "usbmodem" in low:
            s += 40
        if s >= 40:
            scored.append((s, d))
    scored.sort(key=lambda t: (-t[0], t[1]))
    out: list[str] = []
    seen = set()
    for _, d in scored:
        key = d.replace("/dev/tty.", "/dev/cu.")
        if key in seen:
            continue
        seen.add(key)
        out.append(d)
    return out


def pair_leader_follower(
    leader_port: str | None,
    follower_port: str | None,
    swap: bool = False,
) -> tuple[str, str]:
    if leader_port and follower_port:
        return (follower_port, leader_port) if swap else (leader_port, follower_port)

    ports = find_dobot_ports()
    if leader_port and not follower_port:
        rest = [p for p in ports if p != leader_port]
        if not rest:
            raise RuntimeError("Need a second Dobot USB port for the follower.")
        follower_port = rest[0]
        return (follower_port, leader_port) if swap else (leader_port, follower_port)
    if follower_port and not leader_port:
        rest = [p for p in ports if p != follower_port]
        if not rest:
            raise RuntimeError("Need a second Dobot USB port for the leader.")
        leader_port = rest[0]
        return (follower_port, leader_port) if swap else (leader_port, follower_port)

    if len(ports) < 2:
        raise RuntimeError(
            f"Need 2 Dobot USB dongles (found {len(ports)}: {ports}). "
            "Run: uv run python main.py --list-ports"
        )
    leader, follower = ports[0], ports[1]
    if swap:
        leader, follower = follower, leader
    return leader, follower


class RobotController:
    def __init__(
        self,
        port: str,
        name: str = "dobot",
        velocity: float = 120.0,
        acceleration: float = 120.0,
        *,
        read_only: bool = False,
    ) -> None:
        self.port = port
        self.name = name
        self._read_only = read_only
        self._last_move_t = 0.0
        self._interval = 0.06
        self._last_cmd: RobotPose | None = None
        self._sucking = False
        self._device = Dobot(port=port, verbose=False, read_only=read_only)
        try:
            if read_only:
                self.actual = RobotPose(*self._device.checked_pose())
            else:
                time.sleep(0.25)
                try:
                    self._device.speed(velocity=velocity, acceleration=acceleration)
                except Exception:
                    pass
                self.actual = self._read_pose_or_fail()
        except BaseException:
            self._device.close()
            raise
        self.home = self.actual
        print(f"[{name}] connected {port}")

    def _read_pose_or_fail(self) -> RobotPose:
        last = None
        for _ in range(5):
            try:
                x, y, z, r, j1, j2, j3, j4 = self._device.pose()
                return RobotPose(x, y, z, r, j1, j2, j3, j4)
            except Exception as e:
                last = e
                time.sleep(0.2)
        raise RuntimeError(f"[{self.name}] cannot read pose: {last}")

    def read_pose(self) -> RobotPose:
        if self._read_only:
            self.actual = RobotPose(*self._device.checked_pose())
            return self.actual
        try:
            x, y, z, r, j1, j2, j3, j4 = self._device.pose()
            self.actual = RobotPose(x, y, z, r, j1, j2, j3, j4)
        except Exception:
            pass
        return self.actual

    def check_homing_pose(self) -> RobotPose:
        self.actual = RobotPose(*self._device.checked_pose())
        return self.actual

    def check_following_workspace(self, pose: RobotPose) -> None:
        if not (X_MIN <= pose.x <= X_MAX and Y_MIN <= pose.y <= Y_MAX and Z_MIN <= pose.z <= Z_MAX):
            raise RuntimeError(f"{self.port}: pose outside following workspace, XYZ {(pose.x, pose.y, pose.z)}")

    def move_to_start_pose(self, target: tuple[float, float, float, float]) -> None:
        print(f"[{self.name}] → starting joints {target}")
        self._device.move_to_joints(target, tolerance=HOME_TOLERANCE_DEG)

    def verify_start_pose(self, target: tuple[float, float, float, float]) -> RobotPose:
        pose = self.check_homing_pose()
        if any(abs(actual - expected) > HOME_TOLERANCE_DEG for actual, expected in zip(pose.joints, target)):
            raise RuntimeError(f"{self.port}: start pose not verified, reported {pose.joints}, target {target}")
        self.home = pose
        self._last_cmd = self.home
        return pose

    def start_following(self) -> None:
        self._device.set_cartesian_motion(velocity=FOLLOW_SPEED_MM_S, acceleration=FOLLOW_ACCELERATION_MM_S2)
        self._device.start_motion()
        print(f"[{self.name}] Cartesian settings verified: {FOLLOW_SPEED_MM_S:g} mm/s, "
              f"{FOLLOW_ACCELERATION_MM_S2:g} mm/s²")

    def stop_following(self) -> None:
        try:
            self._device.stop_motion()
        finally:
            if self._sucking:
                self._device.suck(False, queued=False)
                self._sucking = False

    def follow_jester(self, leader_pose: RobotPose, leader_home: RobotPose | None = None) -> bool:
        """
        Apply the leader's Cartesian displacement from its measured home.
        """
        now = time.monotonic()
        if now - self._last_move_t < self._interval:
            return False

        reference = leader_home if leader_home is not None else self.home
        x = _clamp(self.home.x + (leader_pose.x - reference.x), X_MIN, X_MAX)
        y = _clamp(self.home.y + (leader_pose.y - reference.y), Y_MIN, Y_MAX)
        z = _clamp(self.home.z + (leader_pose.z - reference.z), Z_MIN, Z_MAX)
        r = self.home.r + (leader_pose.r - reference.r)

        if self._last_cmd is not None:
            dx = x - self._last_cmd.x
            dy = y - self._last_cmd.y
            dz = z - self._last_cmd.z
            if (dx * dx + dy * dy + dz * dz) ** 0.5 < FOLLOW_DEADBAND_MM:
                return False

        try:
            self._device.move_to(float(x), float(y), float(z), float(r), wait=False)
        except Exception:
            self._last_move_t = now
            return False

        self._last_move_t = now
        self._last_cmd = RobotPose(x, y, z, r)
        self.actual = RobotPose(x, y, z, r, self.actual.j1, self.actual.j2, self.actual.j3, self.actual.j4)
        return True

    def set_suck(self, enable: bool) -> None:
        if enable == self._sucking:
            return
        try:
            self._device.suck(enable)
            self._sucking = enable
        except Exception as e:
            print(f"[{self.name}] suck error: {e}")

    @property
    def sucking(self) -> bool:
        return self._sucking

    def close(self) -> None:
        try:
            if self._sucking:
                self._device.suck(False)
        except Exception:
            pass
        try:
            self._device.close()
        except Exception:
            pass
