# Bluetooth Maze-Solving Car

A two-wheeled robot that solves a 4×4 orthogonal maze. A **PC program plans the route** (BFS, DFS or A\*) and sends the car one order at a time over Bluetooth: a straight of one or more cells, a 90° turn or a U-turn. **Each order carries the sensor readings the car should see when it is done.** The **Arduino executes the order in closed loop**: it keeps its distance to the side walls while driving, stops on the expected front distance, and after a turn rotates in place until the readings match. It then reports the distances measured by three ultrasonic sensors, and the PC uses them to check, and if needed correct, where it thinks the car is. The car can also be driven manually from the keyboard.

- **Arduino side** (`arduino_controller/arduino_controller.ino`): motor control, pulsed forward steps with active braking, three ultrasonic sensors, order parser, closed-loop straight and turn execution, telemetry and acknowledgments.
- **PC side** (`remote_conn_controller/`): maze editor and mission-control GUI (Tkinter), path planning, sensor-based localization, Bluetooth client, headless CLI and a console keyboard driver.

For the full developer handbook (physical parameters, firmware constants, protocol details, rules for contributors) see [`PROJECT_CONTEXT.md`](PROJECT_CONTEXT.md).

---

## Table of contents

1. [Overview](#1-overview)
2. [Hardware](#2-hardware)
3. [Wiring](#3-wiring)
4. [Repository structure](#4-repository-structure)
5. [Software setup](#5-software-setup)
6. [Pairing the HC-06 and finding the COM port](#6-pairing-the-hc-06-and-finding-the-com-port)
7. [Running the system](#7-running-the-system)
8. [Controls](#8-controls)
9. [Architecture and protocol](#9-architecture-and-protocol)
10. [Planning and localization](#10-planning-and-localization)
11. [Firmware tuning constants](#11-firmware-tuning-constants)
12. [Calibration and testing checklist](#12-calibration-and-testing-checklist)
13. [Troubleshooting](#13-troubleshooting)
14. [Known limitations](#14-known-limitations)

---

## 1. Overview

### The car as an intelligent agent (PEAS)

| Element | Description |
|---|---|
| **Performance** | Reach the goal cell from the start cell without hitting walls, with few moves and turns |
| **Environment** | A 4×4 grid maze, 40 cm cells, right-angle walls, smooth low-friction floor |
| **Actuators** | Two DC motors driven by an L298N bridge (forward, reverse, spin, curve, active brake) |
| **Sensors** | Three HC-SR04 ultrasonic sensors (left, center, right) |

The system is a **two-tier, model-based agent**:

1. **PC (cognitive tier):** holds the maze model, the car's believed pose `(x, y, heading)`, plans the route and verifies the pose against the sensors.
2. **Arduino (reflex tier):** executes each order in closed loop against the readings it expects (lane keeping, front-distance stop, square-up after turns) and acknowledges it with fresh sensor readings.

### Modes

| Mode | How to enter | Behavior |
|---|---|---|
| **Manual** | `M`, or any manual driving key | The car obeys the driving keys. If no command arrives for 0.4 s it stops (dead-man watchdog). |
| **RPC (autonomous)** | `P`, or any `@` order line | The car executes the orders sent by the PC and answers each with `ACK:START` and then `ACK:DONE`. |

The firmware boots in Manual mode. In both modes it streams a telemetry line every 200 ms.

---

## 2. Hardware

| Component | Quantity | Role |
|---|---|---|
| Arduino Nano V3 | 1 | Microcontroller |
| HC-06 Bluetooth module | 1 | Wireless serial link to the PC |
| L298N H-bridge module | 1 | Drives the two motors |
| DC gear motors (one per wheel) | 2 | Locomotion |
| HC-SR04 ultrasonic sensor | 3 | Left, center and right distance |
| 18650 Li-ion cells | 2 | Power supply |

Chassis: 23 cm long × 16 cm wide. The drive wheels are in the **rear third** of the chassis and a passive caster sits at the front, so an in-place spin pivots around the rear axle, not the body center. The front corners swing about 18.8 cm from the axle, which leaves only about 1 cm of clearance in a 40 cm corridor. The car must therefore be close to the front wall (about 8 cm) before it turns. A top view of the components is in `maze_car_top_view.png`.

---

## 3. Wiring

### 3.1 Pin map

| Function | Component pin | Arduino Nano pin |
|---|---|---|
| Bluetooth receive | HC-06 **TX** | **A0** |
| Bluetooth transmit | HC-06 **RX** | **A1** (through a voltage divider, see note) |
| Right sensor | Trig / Echo | D11 / D12 |
| Center sensor | Trig / Echo | D9 / D10 |
| Left sensor | Trig / Echo | D7 / D8 |
| Motor 1 (right wheel) | L298N IN1 / IN2 | D5 (PWM) / D4 |
| Motor 2 (left wheel) | L298N IN3 / IN4 | D3 (PWM) / D2 |

All grounds (batteries, L298N, Nano, HC-06, sensors) must be connected together. The L298N `ENA` and `ENB` jumpers stay fitted, so speed is controlled by PWM on the IN pins.

> **Why A0/A1 and not A6/A7?** On the Nano, A6 and A7 are analog-input-only pins and cannot transmit through `SoftwareSerial`. A0 to A5 work as ordinary digital pins.

> **Voltage divider on the HC-06 RX.** The Nano outputs 5 V and the HC-06 RX expects 3.3 V. Put a 1 kΩ resistor in series from A1 and a 2 kΩ resistor from the HC-06 RX pin to GND. The HC-06 RX is the junction between them.

### 3.2 Connection diagram

```mermaid
flowchart LR
    BAT["2 x 18650 batteries"] --> L298N
    subgraph Car
        NANO["Arduino Nano"]
        HC06["HC-06 Bluetooth"]
        L298N["L298N bridge"]
        MR["Motor 1 - right wheel"]
        ML["Motor 2 - left wheel"]
        SR["HC-SR04 right"]
        SC["HC-SR04 center"]
        SL["HC-SR04 left"]
    end
    HC06 -->|"TX to A0"| NANO
    NANO -->|"A1 to RX via divider"| HC06
    NANO -->|"D5 D4 (IN1 IN2)"| L298N
    NANO -->|"D3 D2 (IN3 IN4)"| L298N
    L298N --> MR
    L298N --> ML
    SR -->|"Trig D11 / Echo D12"| NANO
    SC -->|"Trig D9 / Echo D10"| NANO
    SL -->|"Trig D7 / Echo D8"| NANO
```

---

## 4. Repository structure

```
Maze_Solving_Car/
├── arduino_controller/
│   └── arduino_controller.ino     # Firmware (the folder name must match the .ino name)
├── remote_conn_controller/
│   ├── run_maze.py                # Entry point: GUI (default) or headless CLI (--cli)
│   ├── maze_gui.py                # Tkinter mission control: editor, planner, executor, manual driving
│   ├── maze_planner.py            # Maze model, BFS / DFS / A*, action generation, localization
│   ├── car_client.py              # Bluetooth client: telemetry, ACK matching, manual commands
│   ├── car_monitor.py             # Standalone Windows console keyboard driver (msvcrt)
│   ├── presets/                   # Saved maze layouts (JSON)
│   └── requirements.txt
├── maze_car_top_view.png          # Component layout diagram
├── mymaze.json                    # User-saved maze layout
├── README.md
└── PROJECT_CONTEXT.md             # Developer and contributor handbook
```

---

## 5. Software setup

### 5.1 Arduino firmware

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Open `arduino_controller/arduino_controller.ino`.
3. Select **Tools > Board > Arduino Nano** and **Tools > Processor > ATmega328P** (use *ATmega328P (Old Bootloader)* if the upload fails with a sync error, which is common on Nano clones).
4. Select the USB port under **Tools > Port** and click **Upload**.

> **Flash the firmware that matches the PC code.** Manual spinning uses the bytes `A` (left) and `D` (right). Older firmware used `L`/`R` for both manual spins and 90° turns.

### 5.2 Python (PC side)

Requirements: **Windows 10/11** and **Python 3.8 or later** with Tkinter (included in the standard Windows installer). The Bluetooth port auto-detection and `car_monitor.py` are Windows-specific.

```
cd remote_conn_controller
pip install -r requirements.txt
```

`requirements.txt` lists `pyserial` and `pynput`. Only `pyserial` is used by the current code.

---

## 6. Pairing the HC-06 and finding the COM port

Pairing makes Windows treat the HC-06 as a wireless serial cable.

1. Power the car. The HC-06 LED must **blink rapidly**. Disconnect the HC-06 from any phone, because it accepts one connection at a time.
2. Open **Settings > Bluetooth & devices**, turn Bluetooth on, click **Add device > Bluetooth**, select **HC-06** and enter the PIN **`1234`** (or **`0000`**).
3. Windows shows the device as **Paired**. It says "Connected" only while a program has the COM port open.
4. Find the port. In **More Bluetooth settings > COM Ports**, use the **Outgoing** port (the PC starts the connection). Alternatively, look under **Ports (COM & LPT)** in Device Manager, or run `python -m serial.tools.list_ports -v` and look for `BTHENUM` entries.

The GUI, the CLI and `car_monitor.py` all auto-detect the outgoing HC-06 port. You can also give it explicitly: type it in the GUI port box, or pass `--port COM13`. The first connection can take 5 to 10 s, after which the HC-06 LED turns solid.

---

## 7. Running the system

Use a real Windows console (PowerShell or cmd), and close any other program that holds the COM port.

### 7.1 GUI (recommended)

```
cd remote_conn_controller
python run_maze.py
```

1. **Edit the maze:** click an internal border to toggle a wall. Choose **Set Start** or **Set Goal** and click a cell. Pick the initial heading. Save or load presets with the buttons.
2. **Plan:** choose A\*, BFS or DFS. The path and the order list appear immediately (`N3` = 3 cells straight, `L`/`R`/`U` turns). The log shows each order line with its expected readings.
3. **Connect:** choose or leave the port and click **Connect Car**. Tick **Simulate** to dry-run the plan on screen without a car.
4. **Place the car** on the start cell facing the selected heading, with the rear axle near the cell centre (the front sensor about 8 cm from the cell's front edge, the same pose the car has after a move). Then click **Run Plan**. Use **Pause**, **Step 1** (one order), the 5° **trim** buttons, and **Reset Car to Start** (puts the believed pose back at the start so you can run again).
5. **Emergency stop:** `Space`, `Esc` or the red button stops the car and aborts the plan.

The **Manual Driving** tab drives the car with the keyboard (see [section 8](#8-controls)).

### 7.2 Headless CLI

```
cd remote_conn_controller

# Plan only, no car required
python run_maze.py --cli --algo astar --dry-run --preset presets/spiral_user_maze.json

# Execute on the car
python run_maze.py --cli --preset presets/spiral_user_maze.json --algo astar --port COM13
```

The CLI sends the same orders as the GUI, so the car corrects itself in the same way, but the CLI does not run PC-side localization or replanning. The default preset is `presets/simple_s_curve.json`.

### 7.3 Console keyboard driver

```
python car_monitor.py [--port COM13] [--debug]
```

Drives the car and prints telemetry in a console window (`msvcrt`, Windows only). The window needs keyboard focus.

---

## 8. Controls

### 8.1 Manual driving keys (GUI Manual tab and `car_monitor.py`)

| Key | Byte sent | Action |
|---|---|---|
| `W` / `S` | `F` / `B` | Forward / reverse |
| `A` / `D` | `A` / `D` | Spin left / right in place (continuous) |
| `Q` / `E` | `G` / `I` | Curve forward-left / forward-right |
| `[` / `]` | `<` / `>` | Heading trim: a short spin of about 5° |
| `Space` | `S` | Stop |
| `1` to `9` | `1`..`9` | Speed level for manual driving (100 to 255 PWM) |
| `P` / `M` | `P` / `M` | RPC mode / Manual mode (`car_monitor.py`) |
| `T` | `T` | One timed 90° right turn, used to calibrate `TURN_90_MS` (`car_monitor.py`) |
| `Esc`, `X` | none | Quit (`car_monitor.py`) |

The firmware also understands `H` (reverse-left) and `J` (reverse-right), with no key assigned.

### 8.2 GUI key behavior

- Driving and speed keys act only on the **Manual Driving tab** and only when no plan is running. They are ignored while you type in the port box or the step-delay field.
- The heading trim keys `[` and `]` work on both tabs, so you can trim while a plan is paused.
- Holding a key resends it every 80 ms. Releasing it sends a stop. The firmware also stops by itself if nothing arrives for 400 ms.
- Maze editing, preset loading and replanning are locked while a plan runs. Switching to the Manual tab during a run is refused.

---

## 9. Architecture and protocol

```mermaid
flowchart LR
    GUI["maze_gui.py / run_maze.py"] --> PLAN["maze_planner.py: BFS / DFS / A*, localization"]
    GUI --> CLI["car_client.py"]
    CLI -->|"virtual COM port"| WBT["Windows Bluetooth stack"]
    WBT -. "2.4 GHz radio" .-> HC["HC-06"]
    HC -->|"UART 9600 baud"| NANO["Arduino Nano firmware"]
    NANO -->|"ACKs and telemetry"| HC
    US["3 x HC-SR04"] --> NANO
    NANO --> DRV["L298N + 2 motors"]
```

### 9.1 Orders (PC to car, one line each)

An order is one line that starts with `@` and ends with a newline. It names the action and the readings the car should see when the action is done. Fields are separated by commas, because a space is the stop byte.

```
@N3,L16,C8,R16     straight 3 cells: keep 16 cm from the side walls, stop when the front reads 8 cm
@R,L16,C48,R-      right turn: afterwards the left wall should read ~16 cm and the front ~48 cm
```

| Field | Straight (`N<cells>`) | Turn (`L`, `R`, `U`) |
|---|---|---|
| `L<cm>` / `R<cm>` | Distance to hold to that side wall. `-` if that side has no wall anywhere along the run. | Expected side reading after the turn. `-` if no wall. |
| `C<cm>` | Front reading at which to stop. `-` if the wall ahead is beyond sensor range (the car then counts pulses). | Expected front reading after the turn. `-` if beyond range. |

The PC computes the distances in `maze_planner.py` from the cell size (40 cm), the side-sensor span (8 cm, so 16 cm to a side wall when centred) and the front stop distance (8 cm, plus 40 cm per open cell beyond).

| Reply | Meaning |
|---|---|
| `ACK:START <action>` | The line arrived intact and the car started the order. |
| `ACK:DONE <action> L:<cm> C:<cm> R:<cm>` | Order finished. Readings are a median of three pings per sensor, car stationary. |
| `ACK:STOP` | A stop byte arrived during the order. The car brakes immediately. |
| `ACK:ERR bad order line` | The line was damaged or malformed. The car did not move. |
| `NOTE: <text>` | Something the car could not verify (for example, expected walls not found during a square-up). |

### 9.2 Single-byte commands (case-insensitive)

| Byte | Action | Reply |
|---|---|---|
| `<` or `[` / `>` or `]` | About 5° trim left / right | `ACK:DONE < ...` / `ACK:DONE > ...` |
| `T` | One timed 90° right turn (calibration) | `ACK:DONE T ...` |
| `S` or space | Stop immediately, cancel any move | `ACK:STOP` |
| `M` / `P` | Manual / RPC mode | `MODE: MANUAL` / `MODE: RPC_AUTO` |
| `F` `B` `A` `D` `G` `I` `H` `J` | Manual driving (switches to Manual mode) | none |
| `1` to `9` | Manual speed level | `SPEED: <pwm>` |

Bare `N`, `L`, `R` and `U` bytes are ignored. Moves only come as `@` lines, so a line whose `@` was lost can never start a move.

### 9.3 Telemetry (car to PC)

`L:<cm> C:<cm> R:<cm> M:<A or M>` every 200 ms in both modes. Distances are clipped to 100 cm. `M:A` means RPC mode and `M:M` means Manual mode. Event lines (`MODE: ...`, `SPEED: ...`, `Ready ...`) are also sent.

### 9.4 Acknowledgment handling (`car_client.py`)

- Only **one action can be in flight**. A second action is rejected (nudges) or waits (plan steps).
- `SoftwareSerial` drops incoming bytes while the car transmits, so an order line can arrive damaged. If no `ACK:START` (or `ACK:DONE`) arrives within 0.8 s, or the car answers `ACK:ERR`, the client sends the line again, up to 3 times. A resend cannot run an order twice: while an order runs, the car ignores every byte except stop bytes.
- A reply releases the waiter only if its action name matches the order sent. Stale, unexpected or malformed ACKs are logged and ignored.
- `ACK:STOP` and the emergency stop release the waiter immediately. The emergency stop sends `S` twice, 60 ms apart.
- Time limit per order: 20 s plus 6 s per cell.

### 9.5 Order execution (firmware)

Every motion is built from **pulses**: kick (25 ms at high PWM), roll (80 ms at crawl PWM), active brake (50 ms, motor windings shorted so the car does not coast on the smooth floor), settle (40 ms), then a median-of-3 reading and a telemetry line. Every wait checks for a stop byte, so straights, turns and searches can all be interrupted.

**Straight order (`@N<cells>,...`)**

1. **Align before driving.** If both side walls are in view and `L + R` is more than 4 cm above the expected corridor width (`L + R` from the order), the car is diagonal and it squares up between the side walls. If the side walls cannot be used and a front wall should be within 60 cm but is not seen, it squares up on the front wall. Then the front reading is compared with the expected start distance (`C + 40 × cells`); a mismatch is reported with a `NOTE`.
2. **Drive pulses with lane keeping.** Before each pulse the car computes its lateral error from each side wall it sees near the hold distance (both walls: half the difference; one wall: distance error to that wall). Steering is 6 PWM per cm of error plus 8 PWM per cm the error changed since the last pulse, at most 40 PWM. The side sensors sit about 11 cm ahead of the rear axle, so a tilt also shows up as error, and correcting it corrects the heading. Gaps in a wall are skipped automatically.
3. **Stop on the front target.** The remaining distance is `front reading − C` once the front reading is 60 cm or less, otherwise the planned distance minus the pulses driven (6 cm per fast pulse, 3 cm per slow pulse). The last 12 cm use slow pulses. The car never drives closer than 6 cm to anything ahead, and stops after 16 pulses per cell at most.

**Turn order (`@L`, `@R`, `@U`)**

1. If the front reads less than 8 cm, the car backs up with slow pulses, so the front corners clear the wall during the spin.
2. Timed spin (`TURN_90_MS`, twice for `U`).
3. **Square-up** on the expected walls within reach (front only if 60 cm or less). A flat wall keeps returning an echo at almost the same distance until it is tilted about 30 to 45°, so the car rotates in small steps (`SQUARE_STEP_MS`) to find the range of headings where all expected walls are seen at about their expected distance, then stops in the middle of that range. It searches at most 8 steps to each side. If the walls never match, it returns to the heading it started from and sends a `NOTE`. Without any wall in reach, the next straight corrects the heading while driving.

---

## 10. Planning and localization

### 10.1 Coordinates and planners

The maze is a grid with `x` from west to east and `y` from south to north. Cell `(0, 0)` is the bottom-left (south-west) corner. Headings are `0` north, `1` east, `2` south and `3` west.

- **BFS:** FIFO queue, shortest path in number of cells.
- **DFS:** LIFO stack, any path (demonstrates depth-first exploration).
- **A\*:** priority queue with Manhattan distance, shortest path.

`path_to_actions` converts the path into actions: `N` for a cell move, and `L`, `R` or `U` to face the next cell first. `build_orders` then merges consecutive `N` moves into one straight order and attaches the expected readings to every order (see [section 9.1](#91-orders-pc-to-car-one-line-each)).

### 10.2 Maze file format

```json
{
  "maze":  { "width": 4, "height": 4, "h_walls": [[...]], "v_walls": [[...]] },
  "start": [0, 0], "goal": [3, 3], "heading": "NORTH"
}
```

`h_walls[x][y]` is the wall between `(x, y)` and `(x, y+1)`. `v_walls[x][y]` is the wall between `(x, y)` and `(x+1, y)`. The outer boundary is implicit.

### 10.3 Sensor-based localization

After each completed **straight order** the GUI compares the three distances with the walls the maze model predicts at the cell where the straight should end. A distance below 28 cm counts as a wall. Turns and trims are never used to localize.

1. **Signature matches:** nothing to do.
2. **Mismatch that matches a neighboring cell on the route** (the car overshot or undershot): the GUI waits for a **second, independent stationary reading**. If the second reading agrees, it corrects the believed position and **replans from the corrected cell and heading**. The plan cursor is never rewound.
3. **Mismatch that matches nothing:** if the second reading also mismatches, the run **pauses** so you can trim the heading and resume.
4. **Ambiguous signatures** (all open or all walled) are logged and the assumed position is kept.

Untick **Sensor Self-Correction** to disable it. The setting is read when a run starts.

---

## 11. Firmware tuning constants

Defined at the top of `arduino_controller.ino`.

| Constant | Default | Meaning |
|---|---|---|
| `KICK_PWM` / `KICK_MS` | 240 / 25 ms | High-power burst that starts the wheels moving |
| `CRAWL_PWM` | 100 | Sustained forward PWM in fast pulses |
| `SLOW_KICK_PWM` / `SLOW_CRAWL_PWM` | 180 / 70 | Kick and crawl PWM of slow pulses (last 12 cm of a straight, backing up) |
| `PULSE_ROLL_MS` | 80 ms | Duration of the roll phase of a pulse |
| `BRAKE_MS` / `SETTLE_MS` | 50 / 40 ms | Active brake time and rest time before pinging |
| `TURN_PWM` | 210 | Spin PWM (needs high torque against wheel scrub) |
| `TURN_90_MS` | 300 ms | 90° spin duration. **Always calibrate.** |
| `NUDGE_MS` | 30 ms | Duration of a manual heading trim (about 5°) |
| `SQUARE_STEP_MS` | 40 ms | One rotation step of the square-up search (aim for about 6 to 8°) |
| `SQUARE_MAX_STEPS` | 8 | Square-up searches at most this many steps to each side |
| `FAST_PULSE_CM` / `SLOW_PULSE_CM` | 6 / 3 cm | Distance per pulse, used when no front wall is in reliable range. **Calibrate.** |
| `SLOW_ZONE_CM` / `ARRIVED_CM` | 12 / 1 cm | Slow pulses inside the last 12 cm; done when 1 cm or less remains |
| `FRONT_RELIABLE_CM` | 60 cm | Front readings beyond this are not used to stop or to square up |
| `FRONT_SAFETY_CM` | 6 cm | Never drive closer than this to anything ahead |
| `SPIN_ROOM_FRONT_CM` | 8 cm | Back up before a spin if the front reads less |
| `MAX_PULSES_PER_CELL` | 16 | Safety limit for a straight |
| `FRONT_MATCH_CM` | 12 cm | A front reading matches if within ±12 cm of the expected one |
| `SIDE_MATCH_CM` | 8 cm | A side wall is in view if it reads at most expected + 8 cm |
| `SIDE_SUM_TOLERANCE_CM` | 4 cm | `L + R` matches the corridor width within ±4 cm (absorbs error in the 8 cm sensor span) |
| `STEER_PWM_PER_CM` / `STEER_PWM_PER_CM_CHANGE` / `STEER_MAX_PWM` | 6 / 8 / 40 | Lane-keeping gains and limit |
| `SENSE_MS` / `TELEM_MS` | 80 / 200 ms | Idle sensing interval and telemetry interval |
| `PING_GAP_MS` | 8 ms | Gap between the three pings of a filtered reading |
| `ORDER_LINE_TIMEOUT_MS` | 80 ms | An order line whose bytes stop arriving for this long is rejected |
| `MANUAL_TIMEOUT_MS` | 400 ms | Manual-mode dead-man watchdog |

The PC-side geometry lives at the top of `maze_planner.py`: `CELL_CM = 40`, `SIDE_SENSOR_SPAN_CM = 8`, `FRONT_WALL_STOP_CM = 8`, `SENSOR_MAX_CM = 100`.

---

## 12. Calibration and testing checklist

Test from the bottom up, so each failure points to one cause.

1. **Sensors (USB serial monitor, 9600 baud):** put an object about 10 cm from each sensor in turn. Only the matching value (`L`, `C` or `R`) should change. A value stuck at 100 or 2 points to a miswired Trig or Echo.
2. **Radio link:** run `python car_monitor.py` or connect from the GUI. Telemetry should stream and the HC-06 LED should turn solid.
3. **Manual driving, wheels lifted:** press `M`, then test `W`, `S`, `A`, `D`, `Q`, `E`. If a direction is reversed, swap the roles of motor 1 and motor 2 in `drive()`. Space must stop the wheels.
4. **Turn calibration, on the floor, at the working battery level:** press `T` and adjust `TURN_90_MS` in steps of about 20 ms until it turns exactly 90°. Four presses should return the car to its original heading. Then check that `NUDGE_MS` actually moves the car about 5° on your floor, and raise it if it does not.
5. **Pulse distance:** in a corridor whose far wall is beyond 100 cm, use **Step 1** on a 1-cell straight. The car should travel about 40 cm. If not, scale `FAST_PULSE_CM` and `SLOW_PULSE_CM`. Then check a straight that ends at a wall: it should stop with the front reading about 8 cm.
6. **Square-up step:** check that one `SQUARE_STEP_MS` rotation turns the car about 6 to 8°. Smaller steps are more precise but make every turn slower. After a turn next to a wall, the ACK readings should be close to the order's expected values.
7. **Lane keeping:** start a straight with the car 5 cm off-centre and slightly tilted. It should drift back to the centre within about one cell without oscillating. If it oscillates, lower `STEER_PWM_PER_CM` or raise `STEER_PWM_PER_CM_CHANGE`. If it corrects too slowly, raise `STEER_PWM_PER_CM`.
8. **Simulation:** tick **Simulate** in the GUI and run the plan to check the planner and the display.
9. **Short plan, then the full maze:** use **Step 1** for the first runs. Read the `NOTE:` and `[LOCALIZATION]` log lines. Occasional warnings usually come from the sensors seeing a wall end or a corner post at an opening.

---

## 13. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `could not open port` or `PermissionError` | Wrong (incoming) COM port, port held by another program, or HC-06 connected to a phone | Use the **Outgoing** port, close other programs, disconnect the phone |
| Port opens but the LED keeps blinking | Not connected yet | Wait up to 10 s, re-pair the device |
| LED solid but no telemetry | HC-06 TX/RX swapped, wrong pins or missing common GND | Check [section 3](#3-wiring) |
| Garbled characters | Baud mismatch | The HC-06 default and the code are both 9600 |
| Link drops or Arduino resets when the motors start | Voltage drop from the motor surge | Charge the batteries, check holder contacts, add a 470 to 1000 µF capacitor across the supply |
| `A` / `D` do nothing | Old firmware on the car | Flash the current firmware ([section 5.1](#51-arduino-firmware)) |
| `A` / `D` trigger 90° turns | Old PC code with new firmware, or the reverse | Update both sides together |
| A move ends with `timed out` | Garbled ACK over `SoftwareSerial`, or the car lost power | The plan stops. Place the car by hand, press **Reset Car to Start** and run again |
| Car stops very close to the front wall (`C:2` or `C:3`) | Slow pulses still too long for the floor | Lower `SLOW_CRAWL_PWM` or raise `SLOW_ZONE_CM`. Before the next spin the car backs up to 8 cm by itself. |
| `Car did not confirm` lines in the log | Order line damaged while the car was transmitting | Harmless if a resend succeeds. If all 3 attempts fail, check the link and battery. |
| `NOTE: square-up: expected walls not found` | The walls are not where the maze model says, or `SQUARE_STEP_MS` does not move the car | Check the maze layout in the GUI, then calibrate `SQUARE_STEP_MS` |
| Every turn takes several seconds | The square-up search | Expected. Larger `SQUARE_STEP_MS` is faster but less precise |
| `LOCALIZATION` mismatch pause with a correct position | A side reading hits a wall end or post at an opening | Check the readings, trim the heading and resume |
| Typing in the port box moves the car | Old GUI version | Update to the current code |
| Car does not move at low speed levels | Motors stall under minimum torque | Raise the manual speed level or the PWM constants |

---

## 14. Known limitations

- **Heading is only measured against walls.** There are no encoders or gyroscope. After a turn the square-up search finds the heading only within about one search step, and only when an expected wall is within reach; lane keeping then removes the rest while driving. A straight with no front wall within 60 cm counts pulses, so its length still depends on the battery. A gyroscope (for example an MPU6050) or wheel encoders would be the natural upgrade.
- **Square-up is slow.** It rotates in steps of about 7° and reads the sensors after each one, which adds about 2 to 5 s per turn.
- **A very diagonal start is not detected.** If the car is tilted so much that both side echoes are lost, the `L + R` check cannot trigger and the straight starts with lane keeping only.
- **Opening detection is unreliable.** A side sensor can read a wall end, a corner post or a wall beyond an opening at 15 to 25 cm. The localization threshold (28 cm) is a compromise.
- **ACKs have no sequence number.** A late ACK from a timed-out action could in principle match a new action of the same kind. A timeout stops the run, which makes this unlikely.
- **`SoftwareSerial` is half-duplex.** While the Arduino transmits, it can miss incoming bytes. Held keys are resent every 50 to 80 ms, and the car has a 0.4 s watchdog to compensate.
- **The CLI does not localize.** Use the GUI for plans that need sensor-based correction.
- **Windows only** for `car_monitor.py` (`msvcrt`) and Bluetooth port auto-detection.
- **Unused items.** `pynput` is listed in `requirements.txt` but not used. `MazeGrid.toggle_wall` in the planner is unused.
