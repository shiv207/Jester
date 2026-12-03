"""Command-line entry point for the dual Dobot Magician controller."""

from __future__ import annotations

import argparse
import signal
import sys
import time
from contextlib import ExitStack

from jester_pydobot.limits import HOME_JOINTS

from robot import ROLES, RobotController, format_joints, format_pose, pair_leader_follower, print_serial_ports
from teleop import Mode, TeleopSession


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="JESTER dual Dobot Magician controller")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--list-ports", action="store_true", help="list available serial ports")
    mode.add_argument("--status", action="store_true", help="read both arms and exit")
    mode.add_argument("--home", choices=(*ROLES, "both"), help="move the specified arm(s) to shared home and exit")
    mode.add_argument("--terminal", action="store_true", help="run the interactive terminal instead of the desktop")
    parser.add_argument("--leader", metavar="PORT", help="serial port for the leader")
    parser.add_argument("--follower", metavar="PORT", help="serial port for the follower")
    parser.add_argument("--swap", action="store_true", help="reverse the initial leader and follower assignments")
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.list_ports:
        print_serial_ports()
        return 0

    # An explicit port is sufficient for homing one arm on a bench.
    single_home_port = getattr(args, args.home, None) if args.home in ROLES and not args.swap else None
    if single_home_port:
        if args.leader and args.follower:
            pair_leader_follower(args.leader, args.follower)
        print(f"Homing {args.home} {single_home_port} to {format_joints(HOME_JOINTS)}")
        with RobotController(single_home_port) as robot:
            print(f"Home verified. {format_joints(robot.home().joints)}")
        return 0

    leader_port, follower_port = pair_leader_follower(args.leader, args.follower, args.swap)
    with ExitStack() as arms:
        leader = arms.enter_context(RobotController(leader_port))
        follower = arms.enter_context(RobotController(follower_port))
        session = TeleopSession(leader, follower)
        print(f"Leader {leader_port} | Follower {follower_port}")

        if args.status:
            for role in ROLES:
                robot = session.robot(role)
                pose = robot.read_pose()
                print(f"{role.capitalize():8} {format_joints(pose.joints)}  |  {format_pose(pose)}")
            return 0
        if args.home:
            print(f"Homing {args.home} to {format_joints(HOME_JOINTS)}")
            session.home(args.home)
            while session.mode == Mode.HOMING:
                session.tick()
                if session.mode == Mode.HOMING:
                    time.sleep(0.05)
            print(session.detail)
            return 0

        for robot in (leader, follower):
            robot.stop()
        for robot in (leader, follower):
            robot.read_pose()
            robot.read_suction()
        if args.terminal:
            from terminal import run_terminal

            return run_terminal(session)

        from gui import run_gui

        return run_gui(session)


def _terminate(signum, frame) -> None:
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, _terminate)
    try:
        sys.exit(main())
    except KeyboardInterrupt as error:
        for note in getattr(error, "__notes__", ()):
            print(note, file=sys.stderr)
        sys.exit(130)
    except Exception as error:
        print(f"JESTER stopped | {error}", file=sys.stderr)
        for note in getattr(error, "__notes__", ()):
            print(note, file=sys.stderr)
        sys.exit(1)
