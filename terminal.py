"""Keyboard commands with motion polling on the main thread."""

import sys
from queue import Empty, Queue
from threading import Thread

from robot import ROLES, format_joints, format_pose
from teleop import Mode, TeleopSession

POLL_INTERVAL = 0.05
HELP = """Commands
  leader / follower   Select the arm for status, home and suction
  swap                Reverse the roles while paused
  status [role|both]  Show measured pose, suction and home status
  home [role|both]    Move to the shared home while paused
  start / pause       Start following or stop and clear motion
  suction [on|off]    Toggle or set suction on the selected arm
  help / quit         Show commands or exit"""


def _read_commands(queue: Queue) -> None:
    try:
        if sys.stdin.isatty():
            while True:
                line = input("jester> ")
                queue.put(line)
                if line.strip().lower() == "quit":
                    return
                queue.join()
        else:
            for line in sys.stdin:
                queue.put(line)
                if line.strip().lower() == "quit":
                    return
    except EOFError:
        pass
    queue.put("quit")


def _status(session: TeleopSession, target: str) -> None:
    print(f"{session.mode.capitalize()} | {session.detail}")
    for role in ROLES if target == "both" else (target,):
        robot = session.robot(role)
        pose = robot.read_pose()
        suction = "on" if robot.read_suction() else "off"
        home = "verified" if robot.home_pose else "pending"
        print(f"{role.capitalize()} {robot.port} | home {home} | suction {suction}")
        print(f"  {format_joints(pose.joints)}  |  {format_pose(pose)}")


def _command(session: TeleopSession, selected: str, line: str) -> str:
    words = line.lower().split()
    if not words:
        return selected
    command, *args = words
    if len(args) > 1 or (args and command not in ("home", "status", "suction")):
        raise ValueError("Invalid arguments. Enter help for commands.")
    if command in ROLES:
        selected = command
        print(f"Selected {selected} {session.robot(selected).port}")
    elif command == "swap":
        session.swap()
        print(f"Leader {session.leader.port} | Follower {session.follower.port} | selected {selected}")
    elif command == "status":
        _status(session, args[0] if args else selected)
    elif command == "home":
        session.home(args[0] if args else selected)
        print(session.detail)
    elif command == "start":
        session.start()
        print(f"Following {session.leader.port} → {session.follower.port}")
    elif command == "pause":
        session.pause()
        print(session.detail)
    elif command == "suction":
        robot = session.robot(selected)
        if args and args[0] not in ("on", "off"):
            raise ValueError("Use suction, suction on, or suction off.")
        enable = args[0] == "on" if args else not robot.read_suction()
        if enable and session.mode == Mode.FAULT:
            raise ValueError("Suction can only be turned off after a fault.")
        robot.set_suction(enable)
        print(f"{selected.capitalize()} suction {'on' if enable else 'off'}")
    elif command == "help":
        print(HELP)
    else:
        raise ValueError("Unknown command. Enter help for commands.")
    return selected


def run_terminal(session: TeleopSession) -> int:
    selected = "follower"
    print(f"Paused | selected {selected} | enter help for commands")
    print("Use home both, then start to follow.")
    commands: Queue = Queue()
    Thread(target=_read_commands, args=(commands,), daemon=True).start()
    while True:
        try:
            line = commands.get(timeout=POLL_INTERVAL)
        except Empty:
            line = None
        previous = (session.mode, session.detail)
        try:
            if line is not None:
                if line.strip().lower() == "quit":
                    try:
                        session.pause()
                    except Exception as error:
                        session.fault(error)
                        print(f"Fault | {session.detail}", file=sys.stderr)
                    return int(session.mode == Mode.FAULT)
                try:
                    selected = _command(session, selected, line)
                except ValueError as error:
                    print(error, file=sys.stderr)
            session.tick()
        except Exception as error:
            session.fault(error)
            print(f"Fault | {session.detail}", file=sys.stderr)
        else:
            if (session.mode, session.detail) != previous and (
                    previous[0] == Mode.HOMING or session.mode == Mode.FOLLOWING):
                print(f"{session.mode.capitalize()} | {session.detail}")
        finally:
            if line is not None:
                commands.task_done()
