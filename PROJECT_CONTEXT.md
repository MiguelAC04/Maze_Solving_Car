# PROJECT CONTEXT: 4x4 Maze Solving Car

> **Note for Future Agents & Developers:**
> This document contains the complete context, architectural specifications, physical parameters, algorithms, hardware pinouts, communication protocols, and operational workflows of this project. Read this thoroughly before undertaking any task.
> **STRICT USER CONSTRAINT:** NEVER MODIFY OR WRITE CODE WITHOUT EXPLICIT PERMISSION FROM THE USER. Always formulate a proposal, explain the changes, and request confirmation first.

---

## 1. Project Overview & Identity

* **Domain:** Introduction to Artificial Intelligence (University Coursework).
* **System:** Two-wheeled differential drive robotic car controlled over Bluetooth (HC-06) from a PC, operating in a physical $4 \times 4$ orthogonal maze.
* **Target Arena:** $4 \times 4$ grid, cell size $40 \times 40\text{ cm}$ (total arena size: $160 \times 160\text{ cm}$).
* **Car Dimensions:** $23\text{ cm}$ (length) $\times 16\text{ cm}$ (width).
* **Floor Surface:** Smooth (tile / polished wood / plastic), low friction, high wheel-slip risk during sudden torque changes.

---

## 2. Intelligent Agent Formulation (PEAS)

| Element | Description |
|---|---|
| **P (Performance Measure)** | Reach the maze goal $(x_g, y_g)$ from start $(x_s, y_s)$ without wall collisions, with minimal moves/turns. |
| **E (Environment)** | Known or unknown planar orthogonal maze with $40\text{ cm}$ corridors, physical walls, and right angles. |
| **A (Actuators)** | 2 DC hobby gear motors driven through an L298N dual H-bridge (PWM speed + direction). |
| **S (Sensors)** | 3 HC-SR04 ultrasonic distance sensors (Left, Center, Right) + HC-06 Bluetooth UART telemetry. |

### Architectural Hierarchy (Two-Tier Model-Based Agent)
1. **Cognitive Tier (PC / Python Brain):**
   * Holds the $4 \times 4$ maze state $(x, y) \in [0..3]^2$ and heading $\theta \in \{\text{N, E, S, W}\}$.
   * Executes AI path planning (**BFS**, **DFS**, and **A\*** with Manhattan distance).
   * Verifies actual sensor signatures against expected walls (**Sensor-Based Localization / Auto-Correction**).
   * Provides an interactive graphical maze editor (Tkinter) and live telemetry visualizer.
2. **Reflex / Actuator Tier (Arduino Nano Firmware):**
   * Low-level motor control primitives (kick-start, crawl pulse, active electrical braking, corridor centering).
   * Executes discrete atomic RPC actions (`N` = 1 cell forward, `L` = 90° spin left, `R` = 90° spin right, `U` = 180° spin, `S` = stop).
   * Retains full fallback to direct manual keyboard driving (`W, A, S, D, Q, E, Space, 1-9`).
   * Streams telemetry (`L:.. C:.. R:.. M:..`) and transmits completion acknowledgments (`ACK:DONE`).

---

## 3. Physical & Kinematic Specifications

```
                    ▲ FRONT (Faces forward)
               +-------------+
               |  (1) [C]    | <-- Center Ultrasonic (D9/D10)
   (2) [L]     |  (11) Caster|     (3) [R]
 Left Ultrasonic|             | Right Ultrasonic (D11/D12)
   (D7/D8)     |             | (4) Bluetooth Module (overhangs right)
               |  (6) 2x18650|
               |             |
               |  (8) L298N  |
    [Motor 2]  |             |  [Motor 1]
  Left Wheel   |  (10) Axle  | Right Wheel (D5/D4)
   (D3/D2)     |  (9) Nano   |
               +-------------+
                <-- 16 cm -->
   |<------------- 23 cm ------------->|
```

* **Drive Axle Location (Asymmetric Pivot):**
  * The two drive wheels are located in the **rear third** of the chassis ($\approx 17\text{ cm}$ behind the front bumper, $\approx 6\text{ cm}$ from the rear).
  * A passive caster wheel is mounted under the front.
  * In-place spin center of rotation (ICR) is at the **rear axle midpoint**, NOT the car body center!
* **Front Corner Swing Geometry:**
  * Distance from drive axle to front corners: $L = 17\text{ cm}$, $W/2 = 8\text{ cm}$.
  * Swing radius: $R_{\text{front\_corner}} = \sqrt{17^2 + 8^2} \approx \mathbf{18.8\text{ cm}}$.
  * Corridor width is $40\text{ cm}$ (centerline is $20\text{ cm}$ from walls).
  * **Critical Clearance Warning:** An $18.8\text{ cm}$ swing leaves **only $1.2\text{ cm}$ of clearance to the outer wall** during a spin!
  * **Front Wall Stopping Target:** The car must stop with $d_C \approx 7 - 9\text{ cm}$ before spinning so the axle is properly aligned and the front bumper clears the turn.
* **Side Sensor to Axle Offset:**
  * Side sensors are mounted near the front, $\approx 11 - 12\text{ cm}$ ahead of the drive wheels.

---

## 4. Hardware Wiring & Pinout

| Function | Component Pin | Arduino Nano Pin | Notes |
|---|---|---|---|
| **Bluetooth RX** | HC-06 TX | **A0** | SoftwareSerial RX |
| **Bluetooth TX** | HC-06 RX | **A1** | Through 1kΩ / 2kΩ voltage divider (5V -> 3.3V) |
| **Motor 1 (Right Wheel)** | L298N IN1 | **D5** (PWM) | Speed & forward direction |
| **Motor 1 (Right Wheel)** | L298N IN2 | **D4** (Plain) | Reverse direction (inverted PWM) |
| **Motor 2 (Left Wheel)** | L298N IN3 | **D3** (PWM) | Speed & forward direction |
| **Motor 2 (Left Wheel)** | L298N IN4 | **D2** (Plain) | Reverse direction (inverted PWM) |
| **Right Sensor** | HC-SR04 Trig / Echo | **D11 / D12** | |
| **Center Sensor** | HC-SR04 Trig / Echo | **D9 / D10** | |
| **Left Sensor** | HC-SR04 Trig / Echo | **D7 / D8** | |
| **Power** | 2x 18650 Li-ion | GND, VIN / 5V | Common ground across all components |

* **L298N Jumper Note:** `ENA` and `ENB` jumpers are fitted. Speed is controlled directly by PWM on the `IN` pins.
* **Active Electrical Braking:** Driving both `IN1=HIGH, IN2=HIGH` (or both `LOW`) shorts motor windings and clamps back-EMF, halting inertia instantly on smooth floors.

---

## 5. Repository File Structure

```
Maze_Solving_Car/
├── arduino_controller/
│   └── arduino_controller.ino     # Firmware: pulse engine, active brake, RPC executor, manual drive
├── remote_conn_controller/
│   ├── car_client.py              # Bluetooth client, telemetry stream, ACK parsing, manual commands
│   ├── maze_planner.py            # 4x4 Grid model, BFS, DFS, A* (Manhattan), sensor localization
│   ├── maze_gui.py                # Tkinter GUI (canvas editor, visualizer, manual WASD tab)
│   ├── run_maze.py                # Unified launcher (GUI / CLI headless mode)
│   ├── car_monitor.py             # Standalone Windows console keyboard driver (msvcrt)
│   ├── presets/                   # Saved 4x4 maze JSON files
│   │   ├── spiral_user_maze.json  # User's actual test maze layout
│   │   ├── simple_s_curve.json    # S-curve demo preset
│   │   └── spiral_4x4.json        # Classic inward spiral preset
│   └── requirements.txt           # pyserial>=3.5, pynput>=1.7.6
├── maze_car_top_view.png          # Hardware component top-view diagram
├── mymaze.json                    # User-saved maze layout
├── README.md                      # General documentation
└── PROJECT_CONTEXT.md             # This comprehensive developer & agent handbook
```

---

## 6. Embedded Firmware Details (`arduino_controller.ino`)

### Tunable Parameters (Top of File)
* `KICK_PWM = 240`: High PWM burst ($25\text{ ms}$) to overcome static friction without tire burnout on smooth floor.
* `CRAWL_PWM = 100`: Sustained forward crawl PWM (default minimum speed, level 1).
* `TURN_PWM = 210`: High-torque PWM for in-place rotations against wheel scrub friction.
* `STEER_BIAS = 25`: Differential PWM nudge applied during roll phase for corridor centering.
* `CELL_FAST_PULSES = 6`: Fast cruise pulses covering bulk cell distance (~28-32 cm).
* `CELL_SLOW_PULSES = 3`: Precision approach pulses (~8-12 cm) to find the wall/target without overshooting.
* `SLOW_KICK_PWM = 200`: Kick PWM for slow approach phase.
* `SLOW_CRAWL_PWM = 90`: Sustained crawl PWM for slow approach phase (above motor stall threshold).
* `PULSE_ROLL_MS = 80`: Duration of sustained crawl per pulse.
* `BRAKE_MS = 50`: Active electrical brake duration.
* `SETTLE_MS = 40`: Rest duration before ultrasonic ping to eliminate acoustic noise and vibration.
* `TURN_90_MS = 170`: In-place 90° spin duration (calibrated with `'T'` key).
* `NUDGE_MS = 30`: In-place ~5° micro-turn trim pulse duration (keys `[` / `]`).
* `FRONT_STOP_CM = 8`: Stop distance to front wall.
* `OPEN_CM = 30`: Distance threshold for an open passage.
* `SIDE_MIN_CM = 5`: Proximity threshold to steer away from a wall.
* `BALANCE_CM = 3`: Maximum tolerated difference between left and right walls.

### Discrete Step Mechanics (`updatePulse`)
Every forward move is composed of non-blocking micro-phases:
1. `PHASE_KICK` ($0 \dots 25\text{ ms}$): Drive at `KICK_PWM`.
2. `PHASE_ROLL` ($25 \dots 85\text{ ms}$): Drive at `CRAWL_PWM + bias`.
3. `PHASE_BRAKE` ($85 \dots 110\text{ ms}$): Motors clamped with active electrical brake.
4. `PHASE_SETTLE` ($110 \dots 130\text{ ms}$): Stationary ultrasonic read `readSensors()`, then emit telemetry.

### Action Protocol
| Command Byte | Action | Description | Response |
|---|---|---|---|
| `'N'` | Advance 1 Cell | Executes up to 5 pulses with wall centering; stops early if $d_C \le 8\text{ cm}$. | `ACK:DONE N L:<cm> C:<cm> R:<cm>` |
| `'L'` | Turn 90° Left | Spin left for `TURN_90_MS`, brake, settle. | `ACK:DONE L L:<cm> C:<cm> R:<cm>` |
| `'R'` | Turn 90° Right | Spin right for `TURN_90_MS`, brake, settle. | `ACK:DONE R L:<cm> C:<cm> R:<cm>` |
| `'U'` | Turn 180° | Spin right for $2 \times \text{TURN\_90\_MS}$, brake. | `ACK:DONE U L:<cm> C:<cm> R:<cm>` |
| `'S'` / `' '` | Emergency Halt | Clamps brakes immediately, cancels any active pulse. | `ACK:STOP` |
| `'M'` | Manual Mode | Sets mode to `MANUAL`, stops motors. | `MODE: MANUAL` |
| `'P'` | RPC Auto Mode | Sets mode to `RPC_AUTO`. | `MODE: RPC_AUTO` |
| `'T'` | Calibration Turn | Executes one timed 90° spin. | `ACK:DONE T ...` |
| `'<'` / `'['` | Micro-Nudge Left | Executes a ~5° spin left for `NUDGE_MS` (heading trim). | `ACK:DONE < ...` |
| `'>'` / `']'` | Micro-Nudge Right | Executes a ~5° spin right for `NUDGE_MS` (heading trim). | `ACK:DONE > ...` |
| `'F', 'B', 'L', 'R', 'G', 'I'` | Manual Drive | Automatically sets mode to `MANUAL` and drives. | |
| `'1'` to `'9'` | Speed Level | Sets speed from 100 to 255. | `SPEED: <val>` |

---

## 7. Python AI Planning & Localization Details

### Coordinate System & Headings
* Cartesian grid: $x \in [0, 3]$ (West to East), $y \in [0, 3]$ (South to North).
  * $(0, 0)$ is the South-West (bottom-left) corner.
  * $(3, 3)$ is the North-East (top-right) corner.
* Headings:
  * `0 = NORTH` ($\Delta x = 0, \Delta y = +1$)
  * `1 = EAST`  ($\Delta x = +1, \Delta y = 0$)
  * `2 = SOUTH` ($\Delta x = 0, \Delta y = -1$)
  * `3 = WEST`  ($\Delta x = -1, \Delta y = 0$)

### Algorithms in `maze_planner.py`
1. **BFS (`solve_bfs`):** Uses FIFO queue (`collections.deque`). Guarantees optimal (shortest) cell count path in unweighted graphs.
2. **DFS (`solve_dfs`):** Uses LIFO stack. Explores deep paths, useful for demonstrating tree exploration.
3. **A\* Search (`solve_astar`):** Uses priority queue (`heapq`) with evaluation function $f(n) = g(n) + h(n)$, where $h(n) = |x_n - x_g| + |y_n - y_g|$ (admissible Manhattan distance).

### Sensor-Based Localization (`localize_and_verify`)
* **Expected Percept:** At any $(x, y, \theta)$, queries `maze.get_expected_percept()` to get `(wall_L, wall_C, wall_R)`.
* **Actual Percept:** Evaluates `(dL < 28, dC < 28, dR < 28)`.
* **Auto-Correction:** If actual percept mismatches the assumed step position, compares against adjacent candidate cells along the planned route (e.g. overshot cell $(0, 2)$ instead of $(0, 1)$). If a candidate signature matches $100\%$, updates the car's state $(x, y)$ on the GUI dynamically and realigns the action sequence.

---

## 8. Operational Commands Reference

### Launching the Graphical User Interface (GUI):
```bash
python Maze_Solving_Car/remote_conn_controller/run_maze.py
```
* **Features:** Click to toggle walls, set Start/Goal, select BFS/DFS/A*, load presets (`spiral_user_maze.json`), connect Bluetooth, run autonomous plan, or switch to the **Manual Driving (WASD)** tab.
* **Emergency Hotkeys:** Press **Spacebar** or **Escape** at any time to instantly trigger Emergency Stop.

### Headless CLI Execution:
```bash
# Test path planning dry-run (no robot required):
python Maze_Solving_Car/remote_conn_controller/run_maze.py --cli --algo astar --dry-run

# Run live with physical robot over Bluetooth:
python Maze_Solving_Car/remote_conn_controller/run_maze.py --cli --preset Maze_Solving_Car/remote_conn_controller/presets/spiral_user_maze.json --algo astar --port COM13
```

### Standalone Console Keyboard Controller:
```bash
python Maze_Solving_Car/remote_conn_controller/car_monitor.py
```
*(Uses native Windows `msvcrt` for non-blocking console keystrokes).*

---

## 9. Current Status & Git Working State

* **Branch:** `main` tracking `origin/main` (`https://github.com/MiguelAC04/Maze_Solving_Car.git`).
* **Last Pushed Commit:** `e28b237` – *"feat: Add discrete pulse engine, active braking, auto-port detection and chassis diagram"*.
* **Current Working Copy Modifications (Awaiting user's next commit command):**
  * `arduino_controller/arduino_controller.ino` (Calibrated 1-cell distance, default manual mode, live continuous sensing).
  * `remote_conn_controller/maze_planner.py` (Full search algorithms + localization).
  * `remote_conn_controller/car_client.py` (RPC protocol + safe logging).
  * `remote_conn_controller/maze_gui.py` (GUI + manual driving tab + stop hotkeys).
  * `remote_conn_controller/run_maze.py` (Unified entry point).
  * `remote_conn_controller/presets/` (Maze configurations).
  * `mymaze.json` (User-saved maze layout).

---

## 10. Rules for Any AI Agent Working on This Repo
1. **NEVER CODE WITHOUT ASKING FOR PERMISSION:** Always propose changes, explain the physical/software impact, and wait for the user's explicit confirmation before editing any file.
2. **Respect the Rear-Axle Kinematics:** Never command in-place turns without ensuring the car has reached the intersection center ($d_C \approx 8\text{ cm}$), or the front corners will strike the walls.
3. **Smooth Surface Dynamics:** Never eliminate active electrical braking; coasting on smooth floors will destroy step precision.
4. **Preserve Dual Modes:** Always maintain both manual driving and autonomous RPC capabilities.
