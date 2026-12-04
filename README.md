# JESTER

Dual Dobot Magician teleoperation system.

JESTER establishes a real-time master-slave relationship between two Dobot Magician robotic arms. By capturing the end-effector position vector from the leader arm ("Monkey Do"), JESTER replicates every movement onto the follower arm ("Monkey Follow") with minimal latency and high positional fidelity.

![Teleop Workflow](git_assets/overview_1.png)

---

## Architecture

The system operates through an integrated four-stage pipeline designed for low latency and smooth trajectory execution.

1. **Leader Arm (Master / "Monkey Do")**  
   Physical motion applied to the master arm serves as the spatial input for the teleoperation system.

2. **Position Vector Extraction (Read XYZ)**  
   Cartesian position vectors $(X, Y, Z, R)$ and joint angles $(J_1, J_2, J_3, J_4)$ are continuously requested from the leader arm's end effector via high-speed serial communication. An exponential moving average filter conditions the signal, suppressing high-frequency noise and hand tremor.

3. **Follower Replication (Slave / "Monkey Follow")**  
   Spatial offsets relative to a synchronized neutral origin are mapped directly to the follower arm. Non-blocking linear move commands stream updates at 50 Hz, achieving an approximate 12 ms control loop latency.

4. **End Effector Control**  
   Auxiliary tools, including the follower arm's pneumatic suction cup, are managed independently through keyboard hotkeys or the telemetry interface.

---

## Technical Specifications

### Position Vector Pipeline

#### 1. Leader Telemetry Extraction
The system polls the leader arm over a 115,200 baud USB serial interface using the `GET_POSE` command protocol. The 32-byte payload is unpacked into 32-bit floating-point Cartesian coordinates:

$$
\mathbf{P}_{\text{raw}} = \begin{bmatrix} X \\ Y \\ Z \\ R \end{bmatrix}
$$

To prevent micro-jitter from affecting smooth playback, the incoming pose updates pass through an Exponential Moving Average (EMA) filter with smoothing factor $\alpha = 0.4$:

$$
\mathbf{P}_{\text{filtered}}^{(t)} = \alpha \cdot \mathbf{P}_{\text{raw}}^{(t)} + (1 - \alpha) \cdot \mathbf{P}_{\text{filtered}}^{(t-1)}
$$

#### 2. Follower Movement Replication
- **Synchronized Homing**: Upon initialization, both master and slave arms home to a shared neutral pose $(X: 200\text{ mm}, Y: 0\text{ mm}, Z: 50\text{ mm}, R: 0^\circ)$.
- **Relative Delta Mapping**: Spatial displacements on the master arm relative to neutral dictate target positions for the slave arm:

$$
\begin{aligned}
X_{\text{target}} &= \text{NEUTRAL}_X + (X_{\text{leader}} - \text{NEUTRAL}_X) \\
Y_{\text{target}} &= \text{NEUTRAL}_Y + (Y_{\text{leader}} - \text{NEUTRAL}_Y) \\
Z_{\text{target}} &= \text{NEUTRAL}_Z + (Z_{\text{leader}} - \text{NEUTRAL}_Z)
\end{aligned}
$$

- **Workspace Envelope Constraints**: Output coordinates are bounded to hardware safety envelopes:
  - $X \in [120.0\text{ mm}, 300.0\text{ mm}]$
  - $Y \in [-250.0\text{ mm}, 250.0\text{ mm}]$
  - $Z \in [-40.0\text{ mm}, 140.0\text{ mm}]$
- **Deadband Filtering**: Displacements smaller than $2.0\text{ mm}$ are ignored to avoid serial bus saturation and unnecessary motor oscillation.
- **Asynchronous Execution**: Motion updates are dispatched using non-blocking linear PTP instructions (`MOVL_XYZ` with `wait=False`) for fluid trajectory tracking.

---

## Interface & Telemetry

The desktop interface, rendered with Dear PyGui, provides real-time telemetry and diagnostic metrics:

- **2D Spatial Scope**: Live XY plane visualization showing master, slave, and neutral spatial vectors.
- **Telemetry Console**: Real-time position tracking, Z-depth status indicators, active port connections, and Euclidean position error:

$$
\Delta = \sqrt{(X_{\text{leader}} - X_{\text{follower}})^2 + (Y_{\text{leader}} - Y_{\text{follower}})^2 + (Z_{\text{leader}} - Z_{\text{follower}})^2}
$$

- **End Effector Diagnostics**: Direct status monitor and toggle for end-effector suction attachments.

---

## Getting Started

### Requirements
- Python 3.12 or later
- `uv` package manager
- Two Dobot Magician robotic arms connected via USB serial

### Quick Start

1. Install dependencies:
   ```bash
   uv sync
   ```

2. Discover connected serial devices:
   ```bash
   uv run python main.py --list-ports
   ```

3. Launch teleoperation:
   ```bash
   uv run python main.py
   ```

### Command Line Options

```bash
# Explicitly assign leader and follower serial ports
uv run python main.py --leader /dev/cu.usbserial-1410 --follower /dev/cu.usbserial-1420

# Swap master and slave assignments
uv run python main.py --swap
```

---

## Keybindings

| Key | Function |
| :--- | :--- |
| **S** | Toggle follower suction cup |
| **Q** | Safely exit application and release serial connections |

> **Safety Notice**: Ensure both workspace envelopes are clear before launching. Both robotic arms execute homing maneuvers to `X: 200mm, Y: 0mm, Z: 50mm` on initialization.
