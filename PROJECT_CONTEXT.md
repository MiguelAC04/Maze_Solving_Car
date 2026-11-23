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
| **E (Environment)** | Known planar orthogonal maze with $40\text{ cm}$ corridors, physical walls, and right angles. |
| **A (Actuators)** | 2 DC hobby gear motors driven through an L298N dual H-bridge (PWM speed + direction). |
| **S (Sensors)** | 3 HC-SR04 ultrasonic distance sensors (Left, Center, Right) + HC-06 Bluetooth UART telemetry. |

### Architectural Hierarchy (Two-Tier Model-Based Agent)
1. **Cognitive Tier (PC / Python Brain):**
   * Holds the $4 \times 4$ maze state $(x, y) \in [0..3]^2$ and the believed car pose (cell + heading $\theta \in \{\text{N, E, S, W}\}$).
   * Executes AI path planning (**BFS**, **DFS**, and **A\*** with Manhattan distance).
   * Verifies actual sensor signatures against expected walls (**sensor-based localization**) and replans from a corrected pose.
   * Provides an interactive graphical maze editor and mission controller (Tkinter) with a manual driving tab.
2. **Reflex / Actuator Tier (Arduino Nano Firmware):**
   * Low-level motor control primitives (kick-start, crawl pulse, active electrical braking, corridor centering).
   * Executes discrete atomic RPC actions (`N` = 1 cell forward, `L` = 90° spin left, `R` = 90° spin right, `U` = 180° spin, `S` = stop) and heading trims (`<`, `>`).
   * Keeps full manual keyboard driving (`W, A, S, D, Q, E, Space, 1-9` on the PC, mapped to firmware bytes `F, B, A, D, G, I, S, 1-9`).
   * Streams telemetry (`L:.. C:.. R:.. M:..`) and sends completion acknowledgments (`ACK:DONE <action> L C R`) with filtered sensor readings.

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
  * **Front Wall Stopping Target:** The car must stop with $d_C \approx 7 - 9\text{ cm}$ before spinning so the axle is properly aligned and the front bumper clears the turn. A stop at $d_C \le 3\text{ cm}$ (seen in practice when the stop check lands late) leaves almost no clearance.
* **Side Sensor to Axle Offset:**
  * Side sensors are mounted near the front, $\approx 11 - 12\text{ cm}$ ahead of the drive wheels.
  * Because they sit near the front edge of the cell when the car is stopped at a front wall, they can read a wall end or corner post at an opening (readings of $15 - 25\text{ cm}$ where the model says "open").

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
│   ├── car_client.py              # Bluetooth client: telemetry, ACK matching, one-action-in-flight lock
│   ├── maze_planner.py            # 4x4 Grid model, BFS, DFS, A* (Manhattan), sensor localization
│   ├── maze_gui.py                # Tkinter GUI (editor, planner, executor, localization, manual tab)
│   ├── run_maze.py                # Unified launcher (GUI / CLI headless mode)
│   ├── car_monitor.py             # Standalone Windows console keyboard driver (msvcrt)
│   ├── presets/                   # Saved 4x4 maze JSON files
│   │   ├── spiral_user_maze.json  # User's actual test maze layout (GUI default)
│   │   ├── simple_s_curve.json    # S-curve demo preset (CLI default)
│   │   └── spiral_4x4.json        # Classic inward spiral preset
│   └── requirements.txt           # pyserial>=3.5, pynput>=1.7.6 (pynput is unused)
├── maze_car_top_view.png          # Hardware component top-view diagram
├── mymaze.json                    # User-saved maze layout (same as spiral_user_maze.json)
├── README.md                      # General documentation (setup, usage, protocol, calibration)
└── PROJECT_CONTEXT.md             # This comprehensive developer & agent handbook
```

---

## 6. Embedded Firmware Details (`arduino_controller.ino`)

### Tunable Parameters (Top of File)
* `KICK_PWM = 240`, `KICK_MS = 25`: High PWM burst to overcome static friction without tire burnout on smooth floor.
* `CRAWL_PWM = 100`: Sustained forward crawl PWM in fast pulses (speed level 1).
* `TURN_PWM = 210`: High-torque PWM for in-place rotations against wheel scrub friction.
* `STEER_BIAS = 25`: Differential PWM nudge applied during the roll phase for corridor centering.
* `CELL_FAST_PULSES = 5`, `CELL_SLOW_PULSES = 3`: One cell move is 5 fast pulses plus 3 precision pulses (8 in total).
* `SLOW_KICK_PWM = 180`, `SLOW_CRAWL_PWM = 70`: Kick and crawl PWM of the slow approach pulses.
* `PULSE_ROLL_MS = 80`: Duration of sustained crawl per pulse.
* `BRAKE_MS = 50`: Active electrical brake duration.
* `SETTLE_MS = 40`: Rest duration before the ultrasonic ping, to eliminate acoustic noise and vibration.
* `TURN_90_MS = 300`: In-place 90° spin duration (calibrate with the `T` command).
* `NUDGE_MS = 30`: In-place ~5° trim pulse duration (may need raising to move the car at all on a smooth floor).
* `SENSE_MS = 80`, `TELEM_MS = 200`: Idle sensing and telemetry intervals. `MANUAL_TIMEOUT_MS = 400`: manual watchdog.
* `PING_GAP_MS = 8`: Gap between the three pings of a filtered reading.
* `FRONT_STOP_CM = 8`, `OPEN_CM = 30`, `SIDE_MIN_CM = 5`, `BALANCE_CM = 3`: Front stop and corridor centering thresholds.
* `PULSES_PER_CELL = 5`: Unused (superseded by the fast/slow pulse constants).

### Discrete Step Mechanics (`updatePulse`)
Every forward move is composed of non-blocking micro-phases:
1. `PHASE_KICK` ($0 \dots 25\text{ ms}$): Drive at kick PWM.
2. `PHASE_ROLL` ($25 \dots 105\text{ ms}$): Drive at crawl PWM + steering bias.
3. `PHASE_BRAKE` ($105 \dots 155\text{ ms}$): Motors clamped with active electrical brake.
4. `PHASE_SETTLE` ($155 \dots 195\text{ ms}$): Stationary filtered ultrasonic read, then telemetry.

After each pulse the front distance is checked. The cell move ends when $d_C \le 8\text{ cm}$ or all 8 pulses are done. The stop is only evaluated at pulse ends, so the car can finish closer to the wall than the target.

### Sensor Reading
* `readSensors()`: one ping per sensor (idle sensing and telemetry).
* `readSensorsFiltered()`: median of three pings per sensor (ACKs and end-of-pulse stop decision). Adds up to about 100 ms per call, while the car is stationary.

### Timing Safety
All elapsed-time checks go through `since(now, t)`, which returns 0 instead of wrapping around when a timestamp was taken after `now`. In `loop()`, `now` is captured after `handleCommands()`.

### Action Protocol
| Command Byte | Action | Description | Response |
|---|---|---|---|
| `'N'` | Advance 1 Cell | 8 pulses with wall centering. Stops early if $d_C \le 8\text{ cm}$. Sets RPC mode. | `ACK:DONE N L:<cm> C:<cm> R:<cm>` |
| `'L'` | Turn 90° Left | Spin left for `TURN_90_MS`, brake, settle. Blocking. | `ACK:DONE L ...` |
| `'R'` | Turn 90° Right | Spin right for `TURN_90_MS`, brake, settle. Blocking. | `ACK:DONE R ...` |
| `'U'` | Turn 180° | Spin right for $2 \times$ `TURN_90_MS`, brake, settle. Blocking. | `ACK:DONE U ...` |
| `'S'` / `' '` | Emergency Halt | Clamps brakes immediately, cancels any active pulse sequence. | `ACK:STOP` |
| `'M'` | Manual Mode | Sets mode to `MANUAL`, stops motors. | `MODE: MANUAL` |
| `'P'` | RPC Mode | Sets mode to `RPC_AUTO`. | `MODE: RPC_AUTO` |
| `'T'` | Calibration Turn | One timed 90° right spin, with settle. | `ACK:DONE T ...` |
| `'<'` / `'['` | Trim Left | ~5° spin left for `NUDGE_MS`. | `ACK:DONE < ...` |
| `'>'` / `']'` | Trim Right | ~5° spin right for `NUDGE_MS`. | `ACK:DONE > ...` |
| `'F'`, `'B'`, `'A'`, `'D'`, `'G'`, `'I'`, `'H'`, `'J'` | Manual Drive | Switches to `MANUAL` and drives. `A`/`D` spin left/right, `G`/`I` curve left/right, `H`/`J` reverse curves. | none |
| `'1'` to `'9'` | Speed Level | Sets manual speed from 100 to 255. | `SPEED: <val>` |

**Protocol note:** `L` and `R` are reserved for the 90° RPC turns. Manual spins use `A` and `D`. Firmware and PC code must be updated together.

---

## 7. Python AI Planning, Execution & Localization Details

### Coordinate System & Headings
* Cartesian grid: $x \in [0, 3]$ (West to East), $y \in [0, 3]$ (South to North).
  * $(0, 0)$ is the South-West (bottom-left) corner.
  * $(3, 3)$ is the North-East (top-right) corner.
* Headings: `0 = NORTH` ($\Delta y = +1$), `1 = EAST` ($\Delta x = +1$), `2 = SOUTH` ($\Delta y = -1$), `3 = WEST` ($\Delta x = -1$).
* Maze file: `h_walls[x][y]` is the wall between $(x,y)$ and $(x,y+1)$. `v_walls[x][y]` is the wall between $(x,y)$ and $(x+1,y)$.

### Algorithms in `maze_planner.py`
1. **BFS (`solve_bfs`):** FIFO queue. Shortest path in cell count.
2. **DFS (`solve_dfs`):** LIFO stack. Explores deep paths.
3. **A\* (`solve_astar`):** Priority queue, $f(n) = g(n) + h(n)$ with $h$ = Manhattan distance.
4. **`path_to_actions`:** Converts a path into `N`/`L`/`R`/`U` actions and a pose list. `poses[i]` is the pose after the first $i$ actions, so there are always `len(actions) + 1` poses.

### Plan Execution (`maze_gui.py`)
* The plan cursor (`current_action_idx`) **always advances by exactly one action**. Localization never rewinds it.
* The cell the car should occupy is `planned_path[count of 'N' in actions[:next_idx]]`.
* Run settings (simulate, auto-correct, step delay) are copied by `_snapshot_cfg()` when a run starts. Worker threads do not read Tk variables.
* Only one worker thread (a run or a single step) may be alive. Maze editing, preset loading, replanning and switching to the Manual tab are refused while it is.
* `calculate_path` plans from the **believed car pose** (`car_pos`, `car_heading`). **Reset Car to Start** restores the start cell and the selected heading.
* `log()` is safe to call from any thread.

### Sensor-Based Localization (`localize_and_verify`, used by `_verify_position`)
* **Expected percept:** `maze.get_expected_percept(x, y, heading)` gives `(wall_L, wall_C, wall_R)`.
* **Actual percept:** `(dL < 28, dC < 28, dR < 28)`.
* Runs **only after an `N` action**.
* **Match:** nothing to do.
* **Mismatch matching the previous or next route cell, with a mixed signature (1 or 2 walls):** the GUI takes a second telemetry reading at least 0.15 s later (stationary car). If it agrees, the believed position is corrected and `_replan_from()` builds a new plan from that cell and heading.
* **Mismatch matching nothing:** a second reading is also taken. If it confirms the mismatch, the run pauses (`is_paused`) so the user can trim and resume. The car is not moved by the software.
* **All-open or all-walled signatures** are low confidence and never change the position.
* A missing second reading (no telemetry within 1 s) leaves the position unchanged.

### Bluetooth Client (`car_client.py`)
* One action in flight at a time (`_cmd_lock`). Nudges use `block=False` and are rejected if another action is pending.
* An `ACK:DONE` releases the waiter only if its action name matches the command sent (`[`/`]` count as `<`/`>`). Other, late or malformed ACKs are logged and ignored.
* `ACK:STOP` and `emergency_stop()` release the waiter immediately (the call returns failure).
* Action timeout is 15 s for plan steps and 4 to 5 s for trims.

---

## 8. Operational Commands Reference

### Launching the Graphical User Interface (GUI):
```bash
cd remote_conn_controller
python run_maze.py
```
* **Features:** click to toggle walls, set Start/Goal, select BFS/DFS/A*, load/save presets, connect Bluetooth, **Run Plan / Pause / Step 1 / Reset Car to Start**, 5° trim buttons, sensor self-correction toggle, simulation mode, and the **Manual Driving (WASD)** tab.
* **Emergency Hotkeys:** **Space** or **Escape** at any time aborts the plan and stops the car.
* **Keys:** driving and speed keys work only on the Manual tab and when no plan runs, and are ignored while typing in a text field. `[` and `]` (trim) work on both tabs.

### Headless CLI Execution:
```bash
cd remote_conn_controller
# Plan only (no robot):
python run_maze.py --cli --algo astar --dry-run --preset presets/spiral_user_maze.json

# Live run with the robot (no localization in the CLI):
python run_maze.py --cli --preset presets/spiral_user_maze.json --algo astar --port COM13
```

### Standalone Console Keyboard Controller:
```bash
python remote_conn_controller/car_monitor.py [--port COM13] [--debug]
```
*(Uses native Windows `msvcrt` for non-blocking console keystrokes.)*

---

## 9. Current Status & Git Working State

* **Branch:** `main` tracking `origin/main` (`https://github.com/MiguelAC04/Maze_Solving_Car.git`).
* **Bug-fix history (in order):**
  * `7c775fe`: correct cell index for localization, confirm corrections with a second reading and replan instead of rewinding the cursor.
  * `2ae556d`: match ACKs to the awaited action, serialize actions, release the waiter on stop, block double runs.
  * `b54328f`: firmware timing underflow fix, manual spin on `A`/`D`, `T` settle delay, median-of-3 sensor reads.
  * `d413930`: scoped key handling, editing locks, Reset Car to Start, planning from the believed pose, thread-safe settings snapshot.
* **Verified so far:** planner and GUI logic by simulation; client ACK handling against a fake serial port; firmware syntax against stub Arduino headers. On the car, phases 1 and 2 were tested and worked. Phases 3 and 4 (new firmware and key handling) still need on-car testing.

### Open Issues / Possible Next Work
* **Front-stop overshoot:** the stop is evaluated only at pulse ends, so the car can stop at $d_C \approx 2 - 3\text{ cm}$. Needs tuning on the car (`FRONT_STOP_CM`, slow-pulse count or PWM).
* **ACK sequence numbers:** ACKs carry no sequence number. A late ACK from a timed-out action could match a new action of the same type.
* **Opening detection:** side sensors can read a wall end or post at an opening. The 28 cm localization threshold is a compromise and could be tuned from measured readings.
* **Blocking turns:** a stop command during a spin takes effect after the spin (up to about 0.6 s).
* **`NUDGE_MS = 30`:** may not move the car on a smooth floor. Calibrate.
* **Housekeeping:** `pynput` (`requirements.txt`), `PULSES_PER_CELL` (firmware) and `MazeGrid.toggle_wall` are unused. The CLI fails if its default preset is missing, while the GUI ignores a missing preset silently.

---

## 10. Rules for Any AI Agent Working on This Repo
1. **NEVER CODE WITHOUT ASKING FOR PERMISSION:** Always propose changes, explain the physical/software impact, and wait for the user's explicit confirmation before editing any file.
2. **Respect the Rear-Axle Kinematics:** Never command in-place turns without ensuring the car has reached the intersection center ($d_C \approx 8\text{ cm}$), or the front corners will strike the walls.
3. **Smooth Surface Dynamics:** Never eliminate active electrical braking; coasting on smooth floors will destroy step precision.
4. **Preserve Dual Modes:** Always maintain both manual driving and autonomous RPC capabilities.
5. **Keep the two sides in sync:** any change to command bytes or the ACK format must be made in the firmware, `car_client.py`, `maze_gui.py` and `car_monitor.py` together, and documented in `README.md` and this file.
6. **Never rewind the plan cursor from localization.** Correct the believed pose and replan.
