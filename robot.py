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


# Comfortable centered Magician pose — both arms sync here at launch.
NEUTRAL = RobotPose(x=200.0, y=0.0, z=50.0, r=0.0)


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
    ) -> None:
        self.port = port
        self.name = name
        self._last_move_t = 0.0
        self._interval = 0.06
        self._last_cmd: RobotPose | None = None
        self._sucking = False
        self._device = Dobot(port=port, verbose=False)
        time.sleep(0.25)
        try:
            self._device.speed(velocity=velocity, acceleration=acceleration)
        except Exception:
            pass
        self.actual = self._read_pose_or_fail()
        self.home = NEUTRAL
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
        try:
            x, y, z, r, j1, j2, j3, j4 = self._device.pose()
            self.actual = RobotPose(x, y, z, r, j1, j2, j3, j4)
        except Exception:
            pass
        return self.actual

    def go_neutral(self, wait: bool = True) -> None:
        """Move to shared NEUTRAL and set that as home for 1:1 JESTER follow."""
        print(
            f"[{self.name}] → neutral "
            f"X{NEUTRAL.x:.0f} Y{NEUTRAL.y:.0f} Z{NEUTRAL.z:.0f}"
        )
        try:
            self._device.speed(velocity=60.0, acceleration=60.0)
        except Exception:
            pass
        try:
            self._device.move_to(
                NEUTRAL.x, NEUTRAL.y, NEUTRAL.z, NEUTRAL.r, wait=wait
            )
        except Exception as e:
            print(f"[{self.name}] neutral move warning: {e}")
        time.sleep(0.3 if wait else 0.1)
        self.actual = self.read_pose()
        self.home = RobotPose(NEUTRAL.x, NEUTRAL.y, NEUTRAL.z, NEUTRAL.r)
        self._last_cmd = self.home
        try:
            self._device.speed(velocity=150.0, acceleration=150.0)
        except Exception:
            pass

    def follow_jester(self, leader_pose: RobotPose) -> bool:
        """
        JESTER: monkey do → monkey follow.
        Both homes are the same NEUTRAL, so follower target ≈ leader XYZ.
        """
        now = time.monotonic()
        if now - self._last_move_t < self._interval:
            return False

        x = _clamp(self.home.x + (leader_pose.x - self.home.x), X_MIN, X_MAX)
        y = _clamp(self.home.y + (leader_pose.y - self.home.y), Y_MIN, Y_MAX)
        z = _clamp(self.home.z + (leader_pose.z - self.home.z), Z_MIN, Z_MAX)
        # With identical homes this is just the leader pose (clamped).
        r = leader_pose.r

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
