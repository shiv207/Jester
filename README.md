# JESTER

Dual Dobot Magician teleoperation system. Hand-guide the leader (Monkey Do)
and the follower (Monkey Follow) mirrors its joint angles within JESTER’s
operating envelope.

![Teleop Workflow](git_assets/overview_1.png)

*Original workflow illustration. The current controller mirrors joint angles
and displays XYZ as telemetry.*

## Architecture

1. **Leader arm (Monkey Do).** Hold the forearm unlock button to guide the arm by hand.
2. **Pose readout.** JESTER reads the leader’s Cartesian position and all four joint angles over USB serial.
3. **Follower arm (Monkey Follow).** The follower mirrors those joint angles with bounded moves, one queued command at a time.
4. **Suction control.** Control suction from the desktop button, the **S** shortcut, or the terminal.

## Getting started

### Requirements

- Python 3.12 or later and `uv`
- Two Dobot Magician arms connected via USB serial

### Quick start

```sh
uv sync
uv run python main.py --list-ports
uv run python main.py
```

Automatic assignment works when exactly two USB serial candidates are present.
Use the port names from `--list-ports` to assign roles explicitly.

```sh
uv run python main.py --leader /dev/cu.usbserial-1410 --follower /dev/cu.usbserial-1420
uv run python main.py --status --leader /dev/cu.usbserial-1410 --follower /dev/cu.usbserial-1420
uv run python main.py --terminal --leader /dev/cu.usbserial-1410 --follower /dev/cu.usbserial-1420
```

Add `--swap` to reverse the initial assignments.

Both interfaces open paused. Clear both workspaces, then run `home both` and
wait for **Shared home verified** before entering `start`. The desktop buttons
are **Home both** and **Start**. On the leader, use the Magician’s forearm
unlock button for hand-guided input. Release it before that arm becomes a
follower. Keep the moving arm’s swept volume clear.

| Terminal command | Action |
|---|---|
| `leader` / `follower` | Select the arm for status, home, and suction |
| `status` / `status both` | Read pose, port, suction, and home state |
| `home` / `home both` | Return the selected arm or both arms to shared home while paused |
| `start` / `pause` | Start following or force-stop and clear motion |
| `swap` | Reverse roles while paused. Run `start` to follow in the new direction |
| `suction` / `suction on` / `suction off` | Control suction on the selected arm |
| `help` / `quit` | Show commands or exit |

Use `pause` → `swap` → `start` to reverse direction. Remove any payload before
exiting. On exit, JESTER stops its active queue and turns off suction it enabled.

For standalone homing, select one arm or both.

```sh
uv run python main.py --home both --leader PORT_A --follower PORT_B
uv run python main.py --home follower --follower PORT_B
```

## Technical specifications

### Pose and follower commands

The driver reads `GET_POSE` at 115,200 baud. Each reply carries eight 32-bit
floats in wire order.

$$
\mathbf{p} = (X, Y, Z, R, J_1, J_2, J_3, J_4)
$$

JESTER validates the leader’s four measured joint angles against the published
travel range, then clamps them to the command range below. The follower moves
toward that target with absolute joint commands (`MOVJ_ANGLE`). Each follow
command steps at most 4° per axis, and the driver waits for measured arrival
before accepting another move. Differences of 0.5° or less on all joints leave
the follower at its current pose.

### Home and limits

The shared pose is **J1 = 0°, J2 = 45°, J3 = 45°, J4 = 0°**, the manufacturer’s
documented default. JESTER returns to these angles with a guarded, low-speed
joint move and verifies the measured angles within 0.5°. This requires a
referenced arm already inside the measured operating envelope. For an arm
with an invalid reference or lost steps, use DobotLab’s hardware homing
procedure in a clear workspace. That procedure sweeps the base to a limit.
[Magician communication protocol §1.6](https://download.dobot.cc/product-manual/dobot-magician/pdf/en/Dobot-Communication-Protocol-V1.1.5.pdf#page=17) ·
[Magician homing procedure](https://download.dobot.cc/DobotStudio-pro/20230816/Dobot%20Magician%20V2%20User%20Guide%20%28DobotLab-based%29%20V2.3.1.pdf#page=107)

| Axis | Published travel | JESTER measured envelope | JESTER command range |
|---|---:|---:|---:|
| J1 base | −90° to 90° | −75° to 75° | −73° to 73° |
| J2 rear arm | 0° to 85° | 30° to 60° | 32° to 58° |
| J3 forearm | −10° to 90° | 30° to 60° | 32° to 58° |
| J4 wrist | −90° to 90° | −75° to 75° | −73° to 73° |

The travel column uses Dobot’s narrower user-guide figures. The software range
keeps the two links near their default home angles and reserves 2° of tracking
margin on each joint. Valid leader samples are clamped. A follower start
outside the measured envelope is refused. The driver configures and reads back
30°/s and 60°/s² PTP joint parameters and checks fresh pose and alarm telemetry.
Protocol errors, expired samples, alarms, and measured trajectory violations
latch a fault in JESTER and trigger a software stop attempt. Check the hardware
before restarting. [Magician user guide §2.4.1](https://download.dobot.cc/DobotStudio-pro/20230816/Dobot%20Magician%20V2%20User%20Guide%20%28DobotLab-based%29%20V2.3.1.pdf#page=14)

These checks bound JESTER’s commands and monitor reported motion. Physical
stopping still depends on the firmware and USB link. Validate clearance for
your mounts, tools, cables, and bench with no payload. If homing refuses a valid
but out-of-envelope arm, use the forearm unlock to return it near the shared
pose with motion paused and the workspace clear. Use a physical stop for a
hardware fault or failed stop acknowledgement.

## Interface and telemetry

The Dear PyGui desktop displays both arms’ measured XY positions and marks the
follower’s verified home. The side panel shows USB ports, Cartesian positions,
joint angles, home status, and follower suction. The TCP separation readout
compares the XYZ values reported by each arm in its own base frame.

$$
\Delta = \sqrt{(X_L-X_F)^2 + (Y_L-Y_F)^2 + (Z_L-Z_F)^2}
$$

The terminal’s `status both` command prints both arms’ poses, port assignments,
home status, and suction state.

### Desktop keybindings

| Key | Action |
|---|---|
| **Esc** | Pause and clear active motion |
| **S** | Toggle follower suction |
| **Q** | Exit and release both serial connections |

## Verification

Run the fake-serial tests with `uv run --locked python -m unittest discover -s tests -v`.
For the first bench check, use `--status` to confirm port assignments and joint
readings. Home one unloaded arm at a time, then start following with small
leader movements. Verify pause, suction, and both directions of role swapping
with clear swept volumes.
