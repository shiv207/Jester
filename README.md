# JESTER

Dual Dobot Magician teleoperation. The leader supplies four measured joint
angles and the follower mirrors them within JESTER’s operating envelope.
Both interfaces show the physical port assigned to each role.

## Connect and operate

Install with Python 3.12 or later and `uv`.

```sh
uv sync
uv run python main.py --list-ports
uv run python main.py --status --leader /dev/cu.usbserial-1410 --follower /dev/cu.usbserial-1420
uv run python main.py --terminal --leader /dev/cu.usbserial-1410 --follower /dev/cu.usbserial-1420
```

Pass the actual ports shown by `--list-ports`. Automatic assignment works when
exactly two USB serial candidates are present. `--swap` reverses the initial
assignment. Omit `--terminal` for the desktop telemetry and controls.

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

Use `pause` → `swap` → `start` to reverse direction. The desktop also accepts
**Esc** to pause, **S** for follower suction, and **Q** to quit. JESTER stops
its active queue and turns off suction it enabled on exit. Remove any payload
before exiting.

For standalone homing, run one of:

```sh
uv run python main.py --home both --leader PORT_A --follower PORT_B
uv run python main.py --home follower --follower PORT_B
```

## Home and limits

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
30°/s and 60°/s² PTP joint parameters, validates fresh pose and alarm telemetry,
and allows one queued move at a time. Follow moves step at most 4° per axis.
Protocol errors, expired samples, alarms, and measured trajectory violations
latch a fault and trigger a software stop attempt. Check the hardware before
restarting. [Magician user guide §2.4.1](https://download.dobot.cc/DobotStudio-pro/20230816/Dobot%20Magician%20V2%20User%20Guide%20%28DobotLab-based%29%20V2.3.1.pdf#page=14)

These checks bound JESTER’s commands and monitor reported motion. Physical
stopping still depends on the firmware and USB link. Validate clearance for
your mounts, tools, cables, and bench with no payload. If homing refuses a valid
but out-of-envelope arm, use the forearm unlock to return it near the shared
pose with motion paused and the workspace clear. Use a physical stop for a
hardware fault or failed stop acknowledgement.

## Verification

Run the fake-serial tests with `uv run --locked python -m unittest discover -s tests -v`.
For the first bench check, use `--status` to confirm port assignments and joint
readings. Home one unloaded arm at a time, then start following with small
leader movements. Verify pause, suction, and both directions of role swapping
with clear swept volumes.
