# Bluetooth Maze-Solving Car

A small two-wheeled robot car that finds its way through a 4×4 maze. A computer works out the route and sends the car instructions over Bluetooth. The car follows each instruction, checks with its distance sensors that it ended up where it should, and reports back. The car can also be driven by hand from the keyboard.

This is a university project for the course *Introduction to Artificial Intelligence*.

---

## Table of contents

1. [How it works](#1-how-it-works)
2. [The car](#2-the-car)
3. [Wiring](#3-wiring)
4. [Repository structure](#4-repository-structure)
5. [Software setup](#5-software-setup)
6. [Connecting over Bluetooth](#6-connecting-over-bluetooth)
7. [Running the system](#7-running-the-system)
8. [Controls](#8-controls)
9. [Architecture and communication protocol](#9-architecture-and-communication-protocol)
10. [How the car executes an order](#10-how-the-car-executes-an-order)
11. [Route planning and localization](#11-route-planning-and-localization)
12. [Tuning constants](#12-tuning-constants)
13. [Calibration and testing checklist](#13-calibration-and-testing-checklist)
14. [Troubleshooting](#14-troubleshooting)
15. [Known limitations](#15-known-limitations)
16. [Glossary](#16-glossary)

---

## 1. How it works

The maze is a square of 4 × 4 cells on the floor. Each cell is 40 cm wide, so the whole maze is 160 × 160 cm. Walls run only in straight lines and meet at right angles.

The work is split between two "brains":

- **The computer (the planner).** You draw the maze on screen and mark where the car starts and where it must go. The program searches for a route and turns it into a list of simple orders: "go straight 3 cells", "turn right", "turn around". It also keeps track of where it believes the car is.
- **The car (the executor).** An Arduino board on the car receives one order at a time. Each order also says what the car should "see" when it finishes, for example "a wall 8 cm in front of you, a wall 16 cm to your left, nothing on your right". The car drives, compares what its sensors measure with what it was told to expect, corrects itself, and replies with its final measurements.

When the car's measurements do not match the computer's expectations, the computer works out where the car really is and plans a new route from there. If it cannot tell, it pauses and lets a person fix the car's position.

### 1.1 The car as an intelligent agent (PEAS)

In artificial intelligence, an **agent** is anything that perceives its surroundings through sensors and acts on them through actuators. An agent is usually described by its Performance measure, Environment, Actuators and Sensors (PEAS):

| Element | In this project |
|---|---|
| **Performance** | Reach the goal cell from the start cell without touching walls, along a shortest route (fewest cells) |
| **Environment** | A known 4×4 maze with 40 cm corridors, right-angle walls and a smooth, slippery floor |
| **Actuators** | Two electric motors, one per wheel, controlled through a motor driver board |
| **Sensors** | Three ultrasonic distance sensors (left, front, right) |

### 1.2 What kind of environment it faces

| Property | Value | Why |
|---|---|---|
| **Observability** | Partially observable | The car only measures the distance to the nearest wall in three directions. It cannot sense which cell it is in. |
| **Determinism** | Stochastic (uncertain) | The same order can give different results: wheels slip, battery level changes speed, a turn may end a few degrees off. |
| **Episodes** | Sequential | Each move changes where the car is, and so affects every later decision. |
| **Dynamics** | Static | The maze does not change while the car drives. |
| **States and actions** | Discrete for planning, continuous for driving | The planner thinks in cells and four headings; the motors work with real distances and angles. |
| **Agents** | Single agent | No other robot competes or cooperates. |
| **Knowledge** | Known | The maze layout is drawn by the user before the run, so the car does not need to explore. |

### 1.3 Why it is a model-based, goal-based agent


 Keeps an **internal model** of the world and of its own state, updated with each percept. It stores the maze map and its believed **pose** (cell and heading). 

Because the environment is only partially observable, the agent needs its model: three distances cannot identify the cell, but "the map" plus "where I was" plus "what I just did" can. The agent repeats this cycle:

1. **Perceive:** read the three distances after each order.
2. **Update the model:** compare the readings with the walls the map predicts at the believed pose. If they disagree and match a nearby cell, correct the pose ([section 11.5](#115-sensor-based-localization)).
3. **Decide:** if the pose changed, search for a new route from the corrected pose; otherwise keep the current plan.
4. **Act:** send the next order to the car.

The work is split into two tiers. The **PC** is the deliberative tier: it holds the model, plans and localizes. The **Arduino** is the reactive tier: inside each order it reacts to its sensors many times per second (keeping to the lane, stopping at the right distance, squaring up after turns), much like a reflex agent with a small model of what the order expects it to see.

### 1.4 The problem it solves: a search problem

Planning the route is a classic **search problem**. Because the map is known and the walls do not move, the planner treats the problem as fully observable and deterministic: it assumes each move ends exactly in the next cell. The real world does not always obey this assumption, which is why the car checks its readings and replans while driving (the cycle above). Formally:

| Component | Definition in this project |
|---|---|
| **States** | The 16 cells `(x, y)`, with `x` and `y` from 0 to 3 |
| **Initial state** | The start cell chosen in the GUI (or the corrected pose when replanning) |
| **Actions** | Move to the neighboring cell to the north, east, south or west, only if no wall is in between |
| **Transition model** | Moving from `(x, y)` north leads to `(x, y+1)`, east to `(x+1, y)`, and so on |
| **Goal test** | The current cell is the goal cell |
| **Path cost** | 1 per cell moved; the best route is the one with the fewest cells |

The maze is therefore a **graph**: cells are nodes and open passages between neighboring cells are edges. The heading is not part of the search. After a route is found, it is converted into the car's real actions: go straight, turn left, turn right or turn around. Turns do not count in the path cost, so when two routes have the same length, the planner does not prefer the one with fewer turns.

### 1.5 The search algorithms

The planner offers three algorithms, so they can be compared on the same maze. All three are **graph searches**: they remember which cells they already reached and never expand a cell twice, so they cannot loop forever. If the goal cannot be reached, all three report that no route exists.

| Algorithm | Strategy | Complete? | Optimal? |
|---|---|---|---|
| **BFS** (breadth-first search) | **Uninformed.** Uses a first-in-first-out queue: explores every cell 1 move away, then 2 moves away, and so on. | Yes | Yes, because every move costs the same |
| **DFS** (depth-first search) | **Uninformed.** Uses a last-in-first-out stack: follows one corridor as deep as it can, then backtracks. | Yes, in a finite maze | No. It returns the first route it finds, which may be longer than necessary. |
| **A\*** (A-star) | **Informed.** Uses a priority queue ordered by `f(n) = g(n) + h(n)`, where `g(n)` is the number of moves made so far and `h(n)` is an estimate of the moves left. | Yes | Yes |

*Complete* means the algorithm always finds a route when one exists. *Optimal* means the route it finds is the shortest possible.

**The A\* heuristic.** The estimate `h(n)` is the **Manhattan distance** to the goal: `|x − x_goal| + |y − y_goal|`, the number of moves needed if there were no walls. Walls can only make the real route longer, never shorter, so this estimate never overestimates the remaining cost (it is **admissible**). It also never drops by more than 1 from one cell to its neighbor (it is **consistent**). These two properties guarantee that A\* finds the shortest route, while usually examining fewer cells than BFS because it heads toward the goal first.

With only 16 cells all three algorithms answer instantly. The difference is educational: BFS and A\* always give a shortest route, while DFS shows how an uninformed depth-first strategy can produce longer, winding routes.

### 1.6 Operating modes

| Mode | How to enter it | What happens |
|---|---|---|
| **Manual** | Press `M`, or any driving key | The car follows the keyboard. If no key arrives for 0.4 s, it stops by itself (safety cut-off). |
| **Autonomous (RPC)** | Press `P`, or send any order from the planner | The car runs the orders sent by the computer and confirms each one. |

The car starts in Manual mode. In both modes it sends its sensor readings to the computer every 200 ms.

---

## 2. The car

### 2.1 Components

| Component | Quantity | Role |
|---|---|---|
| Arduino Nano V3 | 1 | The car's small onboard computer |
| HC-06 Bluetooth module | 1 | Wireless link to the PC |
| L298N motor driver | 1 | Lets the Arduino power the motors forward, backward and brake |
| DC gear motors | 2 | One per wheel |
| HC-SR04 ultrasonic sensors | 3 | Measure distance to walls on the left, front and right |
| 18650 lithium batteries | 2 | Power supply |

A top-view picture of the layout is in [`maze_car_top_view.png`](maze_car_top_view.png).

### 2.2 Size and shape, and why turning is delicate

The car is **23 cm long and 16 cm wide**. Its two driven wheels sit in the **rear third** of the body (about 17 cm behind the front bumper and 6 cm from the back), and a free-rolling caster wheel supports the front.

```
          FRONT
     +-------------+
     |   [front    |   front sensor
 [L] |    sensor]  | [R]   side sensors, near the front
     |   caster    |
     |   batteries |
     |   driver    |
  (o)|=== axle ====|(o)   driven wheels, rear third
     |   Arduino   |
     +-------------+
       <- 16 cm ->      length: 23 cm
```

Because the wheels are at the back, the car **spins around its rear axle**, not around its middle. While spinning, the front corners trace a circle of about **18.8 cm** radius. A corridor is 40 cm wide, so the centre is 20 cm from each wall, leaving only **about 1 cm of room** for the corners. For this reason the car must drive up close to the wall ahead, with the front sensor reading about **8 cm**, before it turns. That places the rear axle near the centre of the cell. If it stops too close (3 cm or less), it backs up a little before spinning.

The side sensors are mounted near the front, about 11 cm ahead of the axle. When the car stops in front of a wall, they sit near the edge of the cell and can sometimes see the end of a wall or a corner post where the maze says there is an opening (readings of 15 to 25 cm).

### 2.3 The floor

If the floor in which the car is placed is smooth the wheels slip easily. To keep each movement precise, the car never just lets the motors coast. It **brakes electrically**: it connects the two motor terminals together, which stops the wheels almost instantly.

---

## 3. Wiring

### 3.1 Pin map

| Function | Component pin | Arduino Nano pin |
|---|---|---|
| Bluetooth receive | HC-06 **TX** | **A0** |
| Bluetooth transmit | HC-06 **RX** | **A1** (through a voltage divider, see below) |
| Right sensor | Trig / Echo | D11 / D12 |
| Center sensor | Trig / Echo | D9 / D10 |
| Left sensor | Trig / Echo | D7 / D8 |
| Motor 1 (right wheel) | L298N IN1 / IN2 | D5 (PWM) / D4 |
| Motor 2 (left wheel) | L298N IN3 / IN4 | D3 (PWM) / D2 |

- **Common ground:** the grounds of the batteries, L298N, Nano, HC-06 and sensors must all be connected together.
- **Speed control:** the L298N `ENA` and `ENB` jumpers stay fitted. Speed is set by PWM on the IN pins.
- **Why A0/A1 and not A6/A7?** On the Nano, A6 and A7 can only read analog values and cannot send serial data. A0 to A5 work as normal digital pins.
- **Voltage divider:** the Nano outputs 5 V but the HC-06 RX pin expects 3.3 V. Put a 1 kΩ resistor in series from A1, and a 2 kΩ resistor from the HC-06 RX pin to GND. The HC-06 RX connects at the point between the two resistors.

### 3.2 Connection diagram

```mermaid
flowchart LR
    BAT["2 x 18650 batteries"] --> L298N
    subgraph Car
        NANO["Arduino Nano"]
        HC06["HC-06 Bluetooth"]
        L298N["L298N driver"]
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
│   └── arduino_controller.ino     # Car firmware (folder name must match the .ino name)
├── remote_conn_controller/
│   ├── run_maze.py                # Start here: opens the GUI, or runs without a window (--cli)
│   ├── maze_gui.py                # Window: maze editor, planner, run controls, manual driving
│   ├── maze_planner.py            # Maze model, BFS / DFS / A*, order generation, localization
│   ├── car_client.py              # Bluetooth link: sends orders, waits for confirmations
│   ├── car_monitor.py             # Simple console keyboard driver (Windows only)
│   ├── presets/                   # Saved mazes
│   │   ├── spiral_user_maze.json  # The real test maze (loaded by default in the GUI)
│   │   ├── simple_s_curve.json    # S-shaped demo (default for the CLI)
│   │   └── spiral_4x4.json        # Classic inward spiral
│   └── requirements.txt
├── maze_car_top_view.png          # Picture of the component layout
├── mymaze.json                    # A user-saved maze (same as spiral_user_maze.json)
└── README.md
```

---

## 5. Software setup

### 5.1 Car firmware (Arduino)

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Open `arduino_controller/arduino_controller.ino`.
3. Choose **Tools > Board > Arduino Nano** and **Tools > Processor > ATmega328P**. If uploading fails with a sync error (common with Nano clones), choose *ATmega328P (Old Bootloader)*.
4. Choose the USB port under **Tools > Port** and click **Upload**.

> The firmware and the PC programs must come from the same version of this repository. Older firmware used different command letters, so mixing versions makes the car behave unexpectedly.

### 5.2 PC programs (Python)

You need **Windows 10 or 11** and **Python 3.8 or later** (the standard Windows installer includes Tkinter, used for the window). Bluetooth port detection and `car_monitor.py` only work on Windows.

```
cd remote_conn_controller
pip install -r requirements.txt
```

Only `pyserial` is actually used. `pynput` is also listed but not needed.

---

## 6. Connecting over Bluetooth

Pairing makes Windows treat the car's Bluetooth module as a wireless cable, reachable through a "COM port".

1. Turn the car on. The HC-06 light should **blink quickly**. Disconnect it from any phone first, because it accepts only one connection.
2. On the PC, open **Settings > Bluetooth & devices > Add device > Bluetooth**, select **HC-06** and enter the PIN **`1234`** (or **`0000`**).
3. Windows shows it as **Paired**. It only says "Connected" while a program is using it.
4. Find the port number: in **More Bluetooth settings > COM Ports**, use the one marked **Outgoing**. You can also run `python -m serial.tools.list_ports -v` and look for `BTHENUM` entries.

All the programs detect the port automatically. You can also type it in the GUI or pass `--port COM13`. The first connection can take 5 to 10 s, after which the HC-06 light stays on.

---

## 7. Running the system

Use a normal Windows console (PowerShell or cmd), and close any other program that uses the COM port.

### 7.1 Graphical interface (recommended)

```
cd remote_conn_controller
python run_maze.py
```

1. **Draw the maze.** Click between two cells to add or remove a wall. Use **Set Start** and **Set Goal**, then click a cell. Choose which way the car faces at the start. Save and load mazes with the preset buttons.
2. **Plan.** Pick A\*, BFS or DFS. The route and the order list appear right away (`N3` means 3 cells straight, `L`/`R`/`U` are left, right and U-turns).
3. **Connect.** Click **Connect Car**. To try the plan without a car, tick **Simulate** instead.
4. **Place the car** on the start cell, facing the chosen direction, with the front sensor about 8 cm from the front edge of the cell. Click **Run Plan**.
5. **During the run:** **Pause**, **Step 1** (run only the next order), the 5° **trim** buttons to straighten the car, and **Reset Car to Start** to run again.
6. **Emergency stop:** `Space`, `Esc` or the red button stops the car and cancels the plan at any time.

The **Manual Driving** tab lets you drive with the keyboard (see [section 8](#8-controls)).

### 7.2 Without a window (CLI)

```
cd remote_conn_controller

# Plan only, no car needed
python run_maze.py --cli --algo astar --dry-run --preset presets/spiral_user_maze.json

# Run on the car
python run_maze.py --cli --preset presets/spiral_user_maze.json --algo astar --port COM13
```

The CLI sends the same orders as the GUI, so the car still corrects itself while driving. However, the CLI does not check the car's position afterwards or replan. Use the GUI for that.

### 7.3 Console keyboard driver

```
python car_monitor.py [--port COM13] [--debug]
```

Drives the car and prints its sensor readings in a console window. The window must have keyboard focus.

---

## 8. Controls

### 8.1 Driving keys (GUI Manual tab and `car_monitor.py`)

| Key | Action |
|---|---|
| `W` / `S` | Forward / backward |
| `A` / `D` | Spin left / right in place |
| `Q` / `E` | Curve forward-left / forward-right |
| `[` / `]` | Small turn of about 5° left / right (to straighten the car) |
| `Space` | Stop |
| `1` to `9` | Speed, from slowest to fastest |
| `P` / `M` | Autonomous / Manual mode (`car_monitor.py`) |
| `T` | One 90° right turn, used for calibration (`car_monitor.py`) |
| `Esc`, `X` | Quit (`car_monitor.py`) |

### 8.2 How the GUI handles keys

- Driving and speed keys only work on the **Manual Driving tab** and when no plan is running. They are ignored while you type in a text box.
- The trim keys `[` and `]` work on both tabs, so you can straighten the car while a plan is paused.
- Holding a key repeats it every 80 ms. Releasing it sends a stop.
- While a plan runs, you cannot edit the maze, load presets, replan or switch to the Manual tab.

---

## 9. Architecture and communication protocol

This section and the following ones describe the system in technical detail.

```mermaid
flowchart LR
    GUI["maze_gui.py / run_maze.py"] --> PLAN["maze_planner.py: BFS / DFS / A*, localization"]
    GUI --> CLI["car_client.py"]
    CLI -->|"virtual COM port"| WBT["Windows Bluetooth"]
    WBT -. "radio" .-> HC["HC-06"]
    HC -->|"serial, 9600 baud"| NANO["Arduino Nano firmware"]
    NANO -->|"confirmations and telemetry"| HC
    US["3 x HC-SR04"] --> NANO
    NANO --> DRV["L298N + 2 motors"]
```

### 9.1 Orders (PC to car)

An order is one line of text, at most 23 characters, that starts with `@` and ends with a newline. Letters can be upper or lower case. Fields are separated by commas, never spaces, because a space means "stop".

```
@N3,L16,C8,R16     straight 3 cells, keep 16 cm from both side walls, stop when the front reads 8 cm
@R,L16,C48,R-      turn right; afterwards expect the left wall at ~16 cm, the front at ~48 cm, no right wall
```

| Field | In a straight (`N<cells>`, up to 8 cells) | In a turn (`L`, `R`, `U`) |
|---|---|---|
| `L<cm>` / `R<cm>` | Distance to keep from that side wall. `-` if that side has no wall anywhere along the way. | Side reading expected after the turn. `-` if no wall. |
| `C<cm>` | Front reading at which to stop. `-` if the wall ahead is beyond 100 cm. | Front reading expected after the turn. `-` if beyond range. |

The expected distances come from the maze geometry in `maze_planner.py`:

- Cell size `CELL_CM = 40`.
- The two side sensors are about 8 cm apart (`SIDE_SENSOR_SPAN_CM`), so a centred car reads **16 cm** to each side wall (`SIDE_WALL_HOLD_CM`). A straight holds 16 cm on any side that has a wall somewhere along the run.
- The front stop distance is **8 cm** (`FRONT_WALL_STOP_CM`), plus 40 cm for each open cell ahead. Beyond 100 cm (`SENSOR_MAX_CM`) nothing is expected.

### 9.2 Replies (car to PC)

| Reply | Meaning |
|---|---|
| `ACK:START <action>` | The order arrived intact and the car started it |
| `ACK:DONE <action> L:<cm> C:<cm> R:<cm>` | The order finished. The readings are taken with the car standing still. |
| `ACK:STOP` | A stop arrived during the order; the car braked |
| `ACK:ERR bad order line` | The line arrived damaged; the car did not move |
| `NOTE: <text>` | A check the car could not confirm, for example walls not found where expected |

**Telemetry:** `L:<cm> C:<cm> R:<cm> M:<A or M>` every 200 ms in both modes. Distances are capped at 100 cm. `M:A` means autonomous mode, `M:M` manual. The car also sends event lines such as `MODE: ...`, `SPEED: ...` and `Ready ...`.

### 9.3 Single-letter commands

| Byte | Action | Reply |
|---|---|---|
| `S` or space | Stop immediately, also in the middle of an order | `ACK:STOP` |
| `M` / `P` | Manual / autonomous mode | `MODE: MANUAL` / `MODE: RPC_AUTO` |
| `T` | One timed 90° right turn (calibration, no correction) | `ACK:DONE T ...` |
| `<` or `[` / `>` or `]` | About 5° trim left / right | `ACK:DONE < ...` / `ACK:DONE > ...` |
| `F` `B` | Manual forward / backward (keys `W` `S`) | none |
| `A` `D` | Manual spin left / right | none |
| `G` `I` / `H` `J` | Manual curve forward-left / right, backward-left / right | none |
| `1` to `9` | Manual speed level (PWM 100 to 255) | `SPEED: <pwm>` |

Bare `N`, `L`, `R` and `U` letters are ignored. Moves only come inside `@` lines, so a line that lost its `@` can never start a move. Any change to these commands must be made in the firmware and in all the PC programs at the same time.

### 9.4 Reliable delivery (`car_client.py`)

- **One action at a time.** A second action either waits (plan steps) or is rejected (trims).
- **Resending.** The Arduino's serial link cannot receive while it transmits, so an order can arrive damaged. If no `ACK:START` arrives within 0.8 s, or the car answers `ACK:ERR`, the client sends the line again, up to 3 times. This cannot run an order twice, because during an order the car ignores everything except stop bytes.
- **Matching.** A reply only counts if its action matches the order sent. Late, unexpected or garbled replies are logged and ignored.
- **Stopping.** `ACK:STOP` or the emergency stop ends the wait at once. The emergency stop sends `S` twice, 60 ms apart.
- **Time limits:** 20 s plus 6 s per cell for an order, 4 to 5 s for a trim.

---

## 10. How the car executes an order

### 10.1 Building blocks

- **Pulse.** Every forward or backward movement is made of short pulses: a strong 25 ms push to overcome friction, 80 ms of steady low power, a 50 ms electrical brake, 40 ms of rest, then a sensor reading. Fast pulses move about 6 cm; slow pulses (used in the last 12 cm and for backing up) move about 3 cm.
- **Spin.** The wheels turn in opposite directions for a set time (300 ms for 90°), then brake, rest and read.
- **Filtered reading.** Each decision during an order uses the middle value of three pings per sensor, taken while the car stands still. This removes occasional bad echoes. Idle telemetry uses a single ping.
- **Stop at any moment.** Every wait checks for a stop byte, so straights, turns and searches can all be interrupted.
- **Match test.** The readings "match" the expected ones when the front is within ±12 cm of its target, each expected side wall reads at most 8 cm beyond its target, and, with walls on both sides, left + right is within ±4 cm of the corridor width. The left + right sum depends only on how tilted the car is, not on whether it is off-centre.

### 10.2 Straight order (`@N<cells>,...`)

1. **Straighten up first.** If both side walls are visible and left + right is too large, the car is diagonal, so it rotates until it is square between them. If side walls cannot be used but a front wall should be within 60 cm and is not seen, it squares up on the front wall instead. It then checks the front reading against the expected starting distance and sends a `NOTE` if they disagree.
2. **Drive with lane keeping.** Before each pulse, the car measures how far it is from the centre using the side walls it can see (with both walls, half their difference; with one, the error to that wall). It steers by 6 PWM per cm of error plus 8 PWM per cm the error changed since the last pulse, at most 40 PWM. Because the side sensors are ahead of the axle, a tilt also shows up as an error, so this corrects the heading too. Gaps in the walls are skipped automatically.
3. **Stop on target.** When the front wall is within 60 cm, the remaining distance is "front reading minus target". Otherwise the car counts pulses. It uses slow pulses for the last 12 cm, never gets closer than 6 cm to anything ahead, and gives up after 16 pulses per cell.

### 10.3 Turn order (`@L`, `@R`, `@U`)

1. If the front reads less than 8 cm, the car backs up with slow pulses so its corners can clear the wall.
2. It spins for the calibrated time (twice for a U-turn).
3. **Square-up.** A flat wall keeps echoing at nearly the same distance until the sensor is tilted 30 to 45° away from it. So the car rotates in small steps (about 6 to 8° each), first right then left, to find the range of headings where all expected walls match, and stops in the middle of that range. It tries at most 8 steps each way. If nothing matches, it returns to where it started and sends a `NOTE`. If no wall is within reach, the next straight corrects the heading while driving.

### 10.4 Simulation results

A computer model of the car, its sensors and the maze ran this firmware unchanged (the simulator is not part of the repository). On the real test maze, with deliberate errors of 4 cm and 12° at the start, ±15 % pulse length and ±12 % turn angle, the car finished every run without touching a wall and ended within 4 cm of its target. The previous firmware, which did not check its sensors while moving, touched walls 3 to 8 times per run. These figures come from the model, not from the real car.

---

## 11. Route planning and localization

### 11.1 Coordinates

- `x` goes from 0 to 3, west to east. `y` goes from 0 to 3, south to north.
- Cell `(0, 0)` is the bottom-left (south-west) corner; `(3, 3)` is the top-right.
- Headings: `0` north, `1` east, `2` south, `3` west.

### 11.2 From route to orders

The search problem and the BFS, DFS and A\* algorithms are described in [sections 1.4 and 1.5](#14-the-problem-it-solves-a-search-problem). The route is converted into actions (`N` for one cell forward; `L`, `R` or `U` to face the next cell). Consecutive `N` moves are merged into one straight order, and every order gets its expected readings.

### 11.3 Maze file format

```json
{
  "maze":  { "width": 4, "height": 4, "h_walls": [[...]], "v_walls": [[...]] },
  "start": [0, 0], "goal": [3, 3], "heading": "NORTH"
}
```

`h_walls[x][y]` is the wall between `(x, y)` and the cell above it, `(x, y+1)`. `v_walls[x][y]` is the wall between `(x, y)` and the cell to its right, `(x+1, y)`. The outer border is always walled and is not stored.

### 11.4 Running a plan (GUI)

- The GUI plans from where it **believes** the car is, not always from the start cell. **Reset Car to Start** restores the start cell and heading.
- The plan advances exactly one order at a time and never steps backwards.
- In **Simulate** mode each order "answers" with its own expected readings (100 where there is no wall).
- The run settings (simulate, self-correction, step delay) are read once, when the run starts.
- Only one run or single step can be active at a time.

### 11.5 Sensor-based localization

After each **straight** order, the GUI compares the three final readings with the walls the maze predicts at the cell where the car should be. A reading below **28 cm** counts as a wall. Turns and trims are not used for this.

1. **Readings match:** nothing to do.
2. **Readings match the previous or next cell on the route** (the car stopped short or went too far), and the pattern is distinctive (one or two walls): the GUI takes a second reading at least 0.15 s later. If it agrees, the GUI corrects the believed position and **plans a new route** from there.
3. **Readings match no nearby cell:** after a confirming second reading, the run **pauses** so you can straighten the car and resume. The software does not move the car to fix it.
4. **Ambiguous patterns** (all open or all walls) never change the position. If the second reading does not arrive within 1 s, the position is also left unchanged.

Untick **Sensor Self-Correction** to turn this off.

---

## 12. Tuning constants

These values control how the car moves. They are defined at the top of `arduino_controller.ino`. The defaults were tuned in simulation and should be checked on your own car and floor (see [section 13](#13-calibration-and-testing-checklist)).

| Constant | Default | Meaning |
|---|---|---|
| `KICK_PWM` / `KICK_MS` | 240 / 25 ms | Strong push that starts the wheels moving |
| `CRAWL_PWM` | 100 | Steady power in fast pulses |
| `SLOW_KICK_PWM` / `SLOW_CRAWL_PWM` | 180 / 70 | Push and steady power of slow pulses |
| `PULSE_ROLL_MS` | 80 ms | Duration of the steady part of a pulse |
| `BRAKE_MS` / `SETTLE_MS` | 50 / 40 ms | Brake time and rest time before reading |
| `TURN_PWM` | 210 | Power used to spin |
| `TURN_90_MS` | 300 ms | Spin time for 90°. **Always calibrate.** |
| `NUDGE_MS` | 30 ms | Spin time for a 5° trim. May need raising on a slippery floor. |
| `SQUARE_STEP_MS` / `SQUARE_MAX_STEPS` | 40 ms / 8 | Size of one square-up step (aim for 6 to 8°) and maximum steps each way |
| `FAST_PULSE_CM` / `SLOW_PULSE_CM` | 6 / 3 cm | Distance per pulse, used when no front wall is in range. **Calibrate.** |
| `SLOW_ZONE_CM` / `ARRIVED_CM` | 12 / 1 cm | Slow pulses in the last 12 cm; done when 1 cm or less remains |
| `FRONT_RELIABLE_CM` | 60 cm | Front readings farther than this are not trusted |
| `FRONT_SAFETY_CM` | 6 cm | Never drive closer than this to anything ahead |
| `SPIN_ROOM_FRONT_CM` / `BACKUP_MAX_PULSES` | 8 cm / 4 | Back up before a spin if the front reads less; at most 4 pulses |
| `MAX_PULSES_PER_CELL` / `MAX_ORDER_CELLS` | 16 / 8 | Safety limits for a straight |
| `FRONT_MATCH_CM` / `SIDE_MATCH_CM` / `SIDE_SUM_TOLERANCE_CM` | 12 / 8 / 4 cm | How close readings must be to count as a match |
| `STEER_PWM_PER_CM` / `STEER_PWM_PER_CM_CHANGE` / `STEER_MAX_PWM` | 6 / 8 / 40 | Lane-keeping strength and limit |
| `SENSE_MS` / `TELEM_MS` | 80 / 200 ms | Idle sensor reading and telemetry intervals |
| `PING_GAP_MS` | 8 ms | Pause between the three pings of a filtered reading |
| `ORDER_LINE_TIMEOUT_MS` | 80 ms | An order line that stalls this long is rejected |
| `MANUAL_TIMEOUT_MS` | 400 ms | Manual-mode safety cut-off |

---

## 13. Calibration and testing checklist

Test one layer at a time, so each problem has a single likely cause.

1. **Sensors** (Arduino IDE serial monitor, 9600 baud): hold an object about 10 cm from each sensor in turn. Only the matching value (`L`, `C` or `R`) should change. A value stuck at 100 or 2 means a Trig or Echo wire is wrong.
2. **Bluetooth link:** run `python car_monitor.py` or connect from the GUI. Readings should stream and the HC-06 light should stay on.
3. **Manual driving, wheels off the ground:** press `M`, then try `W`, `S`, `A`, `D`, `Q`, `E`. If a direction is reversed, swap motor 1 and motor 2 in the `drive()` function. `Space` must stop the wheels.
4. **Turning, on the floor, with charged batteries:** press `T` and adjust `TURN_90_MS` in steps of about 20 ms until the car turns exactly 90°. Four presses should bring it back to its original direction. Check that a trim (`[` or `]`) visibly moves the car; if not, raise `NUDGE_MS`.
5. **Pulse distance:** in a corridor with no wall within 100 cm ahead, use **Step 1** on a 1-cell straight. The car should travel about 40 cm; if not, scale `FAST_PULSE_CM` and `SLOW_PULSE_CM`. A straight ending at a wall should stop with the front reading about 8 cm.
6. **Square-up step:** one `SQUARE_STEP_MS` step should turn the car about 6 to 8°. After a turn next to a wall, the final readings should be close to the expected ones.
7. **Lane keeping:** start a straight with the car 5 cm off-centre and slightly tilted. It should return to the centre within about one cell without zig-zagging. If it zig-zags, lower `STEER_PWM_PER_CM` or raise `STEER_PWM_PER_CM_CHANGE`. If it corrects too slowly, raise `STEER_PWM_PER_CM`.
8. **Simulation:** tick **Simulate** in the GUI and run the plan to check the planner and display.
9. **Short plan, then the full maze:** use **Step 1** at first and read the `NOTE:` and `[LOCALIZATION]` lines in the log. Occasional warnings usually come from a side sensor seeing a wall end at an opening.

---

## 14. Troubleshooting

| Problem | Likely cause | Fix |
|---|---|---|
| `could not open port` or `PermissionError` | Wrong (incoming) COM port, port used by another program, or HC-06 connected to a phone | Use the **Outgoing** port, close other programs, disconnect the phone |
| Port opens but the light keeps blinking | Not connected yet | Wait up to 10 s, or pair again |
| Light steady but no readings arrive | HC-06 TX/RX swapped, wrong pins, or missing common ground | Check [section 3](#3-wiring) |
| Garbled characters | Speed mismatch | Both the HC-06 and the code use 9600 baud |
| Link drops or the Arduino restarts when the motors start | Battery voltage drops under load | Charge the batteries, check the holder contacts, add a 470 to 1000 µF capacitor across the supply |
| `A` / `D` do nothing, or trigger 90° turns | Firmware and PC code from different versions | Flash the current firmware and update the PC code together |
| A move ends with `timed out` | A reply was lost, or the car lost power | The plan stops. Place the car by hand, press **Reset Car to Start** and run again |
| Car stops very close to the wall (`C:2` or `C:3`) | Slow pulses too long for this floor | Lower `SLOW_CRAWL_PWM` or raise `SLOW_ZONE_CM`. The car backs up by itself before the next turn. |
| `Car did not confirm` in the log | An order arrived damaged | Harmless if a resend succeeds. If all 3 attempts fail, check the link and battery. |
| `NOTE: square-up: expected walls not found` | The real walls differ from the drawn maze, or a square-up step does not move the car | Check the maze in the GUI, then calibrate `SQUARE_STEP_MS` |
| Every turn takes several seconds | The square-up search | Expected. A larger `SQUARE_STEP_MS` is faster but less precise. |
| Localization pause although the car is in the right place | A side sensor sees a wall end at an opening | Check the readings, trim the heading and resume |
| Car does not move at low speeds | Motors lack power to start | Raise the speed level or the PWM constants |

---

## 15. Known limitations

- **No wheel encoders or gyroscope.** The car only knows its direction from the walls. Square-up is accurate to about one search step, and only when a wall is within reach. A straight without a front wall within 60 cm counts pulses, so its length depends on battery level. A gyroscope (such as an MPU6050) or wheel encoders would be the natural upgrade.
- **Square-up is slow:** about 2 to 5 s per turn.
- **A very tilted start goes unnoticed.** If both side echoes are lost, the tilt check cannot trigger, and the straight relies on lane keeping alone.
- **Openings are hard to detect.** A side sensor can read a wall end, a corner post or a farther wall at 15 to 25 cm. The 28 cm wall threshold is a compromise.
- **Replies carry no sequence number.** A late reply from a timed-out action could in theory match a new action of the same kind. A timeout stops the run, so this is unlikely.
- **The car's serial link cannot send and receive at once.** It can miss bytes while transmitting. Resends, repeated key presses and the 0.4 s safety cut-off compensate for this.
- **The CLI does not check the car's position.** Use the GUI for that.
- **Windows only** for `car_monitor.py` and automatic Bluetooth port detection.
- **Unused items:** `pynput` in `requirements.txt` and `MazeGrid.toggle_wall` in the planner.

---

## 16. Glossary

| Term | Meaning |
|---|---|
| **ACK** | Acknowledgment: a short message the car sends to confirm it received or finished an order |
| **Arduino Nano** | A small, cheap programmable board that runs the car's program (the firmware) |
| **Baud** | Speed of a serial link, in symbols per second |
| **COM port** | The name Windows gives to a serial connection, such as `COM13` |
| **Firmware** | The program that runs on the car's Arduino |
| **H-bridge (L298N)** | A circuit that lets a small board drive a motor in both directions and brake it |
| **Heading** | The direction the car faces: north, east, south or west |
| **Heuristic** | A quick estimate that guides a search toward the goal, such as "how many moves if there were no walls" |
| **Localization** | Working out where the car actually is from its sensor readings |
| **Manhattan distance** | Distance counted in grid steps, horizontally plus vertically, with no diagonals |
| **Pose** | The car's position (cell) together with its heading |
| **PWM** | Pulse-width modulation: switching power on and off very fast to control motor speed (0 to 255 here) |
| **RPC** | Remote procedure call: the PC asks the car to perform an action. Used here as the name of the autonomous mode. |
| **Square-up** | Small rotations that line the car up straight with the walls |
| **Telemetry** | Sensor readings the car streams to the PC continuously |
| **Ultrasonic sensor (HC-SR04)** | Measures distance by sending a sound pulse and timing its echo |
