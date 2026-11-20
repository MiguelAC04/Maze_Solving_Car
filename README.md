# Bluetooth Maze Car

A small two-wheeled robot that can be **driven manually from a PC keyboard** or **solve a right-angle maze by itself**, while streaming its three distance sensor readings to the PC over Bluetooth.

- **Arduino side** (`arduino_controller.ino`): motor control, ultrasonic sensing, autonomous right-hand wall following, Bluetooth command parser and telemetry.
- **PC side** (`car_monitor.py`): reads the keyboard, sends commands to the car through the HC-06 virtual COM port, and prints the telemetry in the terminal.

---

## Table of contents

1. [Overview](#1-overview)
2. [Hardware](#2-hardware)
3. [Wiring](#3-wiring)
4. [Repository structure](#4-repository-structure)
5. [Software setup](#5-software-setup)
6. [Pairing the HC-06 with Windows 11 and finding the COM port](#6-pairing-the-hc-06-with-windows-11-and-finding-the-com-port)
7. [Running the system](#7-running-the-system)
8. [Car controls](#8-car-controls)
9. [Structure of the scripts](#9-structure-of-the-scripts)
10. [Autonomous mode in detail](#10-autonomous-mode-in-detail)
11. [Calibration and testing checklist](#11-calibration-and-testing-checklist)
12. [Troubleshooting](#12-troubleshooting)
13. [Known limitations](#13-known-limitations)

---

## 1. Overview

The system has two operating modes, selected from the keyboard at any moment:

| Mode | Key | Behavior |
|---|---|---|
| **Manual** | `M` | The car obeys the driving keys (`W A S D Q E`). If commands stop arriving for 0.4 s, it stops by itself (dead-man watchdog). |
| **Autonomous** | `P` | The car follows the **right-hand wall rule**: turn right whenever the right side opens, otherwise go straight, turn left if the front is blocked, and U-turn at a dead end. |

In **both** modes the car sends a telemetry line every 200 ms:

```
L:23 C:100 R:15 M:M
```

`L`, `C`, `R` are the left, center and right distances in cm (clipped to 100). `M` is the mode: `M` manual, `A` autonomous.

### The car as an intelligent agent (PEAS)

| Element | Description |
|---|---|
| **Performance** | Reach the maze exit without colliding |
| **Environment** | Planar maze with right-angle walls |
| **Actuators** | Two DC motors (forward, reverse, spin, curve) |
| **Sensors** | Three HC-SR04 ultrasonic sensors (left, center, right) |

The autonomous mode is a **simple reflex agent with a small internal state**: the percept is the triple (left, center, right) and the state is the current phase of a maneuver (see [section 10](#10-autonomous-mode-in-detail)).

---

## 2. Hardware

| Component | Quantity | Role |
|---|---|---|
| Arduino Nano V3 | 1 | Microcontroller |
| HC-06 Bluetooth module | 1 | Wireless serial link to the PC |
| L298N H-bridge module | 1 | Drives the two motors |
| DC motors (one per wheel) | 2 | Locomotion |
| HC-SR04 ultrasonic sensor | 3 | Left, center and right distance |
| 18650 Li-ion cells | 2 | Power supply |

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
| Motor 1 (right wheel) | L298N IN1 / IN2 | D5 / D4 |
| Motor 2 (left wheel) | L298N IN3 / IN4 | D3 / D2 |

All grounds (batteries, L298N, Nano, HC-06, sensors) must be connected together. The L298N `ENA` and `ENB` jumpers stay fitted, so the speed is controlled by PWM on the IN pins.

> **Why A0/A1 and not A6/A7?** On the Arduino Nano, A6 and A7 are *analog-input-only* pins: they cannot act as digital outputs, so `SoftwareSerial` cannot transmit through them. A0 to A5 work as ordinary digital pins.

> **Voltage divider on the HC-06 RX.** The Nano outputs 5 V while the HC-06 RX input expects 3.3 V. Place a 1 kΩ resistor in series from A1 and a 2 kΩ resistor from the HC-06 RX pin to GND (the HC-06 RX is the junction between them).


### 3. Connection diagram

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
.
├── arduino_controller/
│   └── arduino_controller.ino    # Arduino sketch (car firmware)
├── arduino_controller/
│   └── car_monitor.py # PC script: keyboard to Bluetooth, telemetry monitor
│   └── requirements.txt            
└── README.md
```

> The Arduino IDE requires a sketch to live in a folder with the **same name** as the `.ino` file, which is why `arduino_controller.ino` sits inside `arduino_controller/`.

---

## 5. Software setup

### 5.1 Arduino (firmware)

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Open `arduino_controller/arduino_controller.ino`.
3. Select **Tools > Board > Arduino Nano**.
4. Select **Tools > Processor > ATmega328P** (use *ATmega328P (Old Bootloader)* if the upload fails with a sync error; this is common on Nano clones).
5. Select the USB port under **Tools > Port**, then click **Upload**.
6. **Disconnect the HC-06 TX wire from A0 during upload only if** the upload fails with Bluetooth connected. With `SoftwareSerial` on A0/A1 this is normally not needed.

### 5.2 Python (PC script)

Requirements: **Windows 10/11** and **Python 3.8 or later**. The script uses `msvcrt`, which exists only on Windows.

```
pip install pyserial
```

---

## 6. Pairing the HC-06 with Windows 11 and finding the COM port

Pairing makes Windows treat the HC-06 as a **wireless serial cable**. When the Python script opens the resulting COM port, whatever it writes travels by radio to the HC-06, which forwards it to the Arduino.

### 6.1 Before you start

- Power the car. The HC-06 LED must **blink rapidly** (waiting for a connection).
- **Disconnect the HC-06 from any phone.** It accepts only one connection at a time.

### 6.2 Pair the module

1. Open **Settings** (`Win + I`) and go to **Bluetooth & devices**.
2. Turn **Bluetooth** on.
3. Click **Add device**, then **Bluetooth**.
4. Select **HC-06** in the list.
5. Enter the PIN **`1234`** (if rejected, try **`0000`**).
6. Windows shows the device as **Paired**. It will *not* say "Connected" until a program opens the COM port, which is normal.

### 6.3 Find the COM port to use in the script

**Method A: Bluetooth settings (recommended)**

1. In **Settings > Bluetooth & devices > Devices**, scroll to **Related settings** and click **More Bluetooth settings**.
2. Open the **COM Ports** tab.
3. Windows lists two entries for the HC-06: **Incoming** and **Outgoing**. **Use the `Outgoing` port**, because the PC script is the one that starts the connection.
4. If the tab is empty, click **Add...**, choose **Outgoing**, click **Browse...**, select **HC-06**, and confirm.

**Method B: Device Manager**

1. Right-click the Start button and open **Device Manager**.
2. Expand **Ports (COM & LPT)**.
3. Look for **Standard Serial over Bluetooth link (COMx)**. There may be two; try the other one if one fails to open.

**Method C: command line**

```
python -m serial.tools.list_ports -v
```

The entries that belong to the HC-06 show a Bluetooth address (`BTHENUM` in the hardware ID).

### 6.4 Set the port in the script

Open `car_monitor.py` and edit the first configuration line:

```python
PORT  = "COM13"          # outgoing COM port of the HC-06
```

Replace `COM13` with the number you found.

### 6.5 Optional: verify the link before using the script

```
python -m serial.tools.miniterm COM13 9600
```

Within a few seconds (the first connection can take 5 to 10 s) the HC-06 LED turns **solid** and lines like `L:23 C:100 R:15 M:M` start to appear. Close it with `Ctrl + ]` before running `car_monitor.py`, because only one program can hold the port.

---

## 7. Running the system

1. Charge the batteries and place the car on a safe surface (lifted wheels for the first test).
2. Power the car and confirm the HC-06 LED is blinking.
3. Open **PowerShell** or **cmd** (not IDLE, an IDE "Run" panel, WSL or Git Bash: `msvcrt` needs a real Windows console).
4. Go to the repository folder and run:

```
python car_monitor.py
```

5. You should see a banner similar to:

```
SCRIPT v4 (msvcrt) | P: autonomous | M: manual | W/A/S/D: drive | Q/E: forward-left/right | Space: stop | T: test turn | Esc or X: quit
```

followed by the telemetry stream. The terminal window **must have the keyboard focus** for the keys to reach the script.

6. Press `M` for manual driving or `P` for autonomous mode.
7. Quit with `Esc`, `X` or `Ctrl + C`. The script sends a stop command before closing the port.

> The `DEBUG = True` flag prints every received key as `[key] 'w'`. Set it to `False` once everything works.

---

## 8. Car controls

| Key | Byte sent | Action | Works in |
|---|---|---|---|
| `P` | `P` | Switch to **autonomous** mode | both |
| `M` | `M` | Switch to **manual** mode (and stop) | both |
| `W` | `F` | Forward | manual |
| `S` | `B` | Reverse | manual |
| `A` | `L` | Spin left in place | manual |
| `D` | `R` | Spin right in place | manual |
| `Q` | `G` | Forward-left curve | manual |
| `E` | `I` | Forward-right curve | manual |
| `Space` | `S` | Stop (also clears the held key) | manual |
| `1` to `9` | `1`..`9` | Set speed level (1 = slowest, 9 = fastest; default 200/255) | both |
| `T` | `T` | Calibration turn (requires the optional sketch change in [section 11](#11-calibration-and-testing-checklist)) | manual |
| `Esc`, `X`, `Ctrl+C` | none | Quit the script | n/a |

The Arduino also understands `H` (reverse-left) and `J` (reverse-right), but no key is assigned to them in the PC script.

### How "holding a key" works

A Windows console reports key **presses** and automatic **key repeats**, but not key **releases**. The script therefore gives each press a short life:

- A new press moves the car for `HOLD_FIRST` = 0.3 s.
- Each key repeat extends the movement by `HOLD_REPEAT` = 0.15 s.
- When the repeats stop (you released the key), the deadline expires and the script sends `S`.

Consequences:

- A tap moves the car about 0.3 s; holding the key gives continuous motion.
- Two movement keys cannot be held at the same time; use `Q` and `E` for curves.
- If holding a key makes the car stutter, raise `HOLD_FIRST` to 0.35 or 0.4. You can also shorten the Windows keyboard *Repeat delay* in the keyboard settings.
- The Arduino stops the car by itself if no command arrives for 0.4 s, which also covers a lost Bluetooth link or a crashed script.

---

## 9. Structure of the scripts

### 9.1 System architecture

```mermaid
flowchart LR
    KB["Keyboard"] --> PY["car_monitor.py (PC)"]
    PY -->|"virtual COM port"| WBT["Windows Bluetooth stack"]
    WBT -. "2.4 GHz radio" .-> HC["HC-06"]
    HC -->|"UART 9600 baud"| NANO["Arduino Nano: arduino_controller.ino"]
    NANO -->|"telemetry text"| HC
    US["3 x HC-SR04"] -->|"distances"| NANO
    NANO -->|"drive signals"| DRV["L298N + 2 motors"]
```

Data flows in two directions: **commands** (single characters) from the PC to the car, and **telemetry** (text lines) from the car to the PC.

### 9.2 PC script flow (`car_monitor.py`)

```mermaid
flowchart TD
    A["Start: open COM port at 9600 baud"] --> B["Start reader thread: print telemetry lines"]
    B --> C{"Key waiting?"}
    C -- yes --> D["Read key"]
    D --> E{"Which key?"}
    E -- "Esc, Ctrl+C or X" --> Z["Send S, close port, exit"]
    E -- "W A S D Q E" --> F["Set held command and deadline"]
    E -- "P or M" --> G["Send P or M, clear held command"]
    E -- "Space" --> H["Send S, clear held command"]
    E -- "T" --> I["Send T"]
    E -- "1 to 9" --> J["Send speed level"]
    C -- no --> K
    F --> K
    G --> K
    H --> K
    I --> K
    J --> K
    K{"Held command and deadline not expired?"}
    K -- yes --> L["Resend command"]
    K -- "expired" --> M["Send S, clear held command"]
    K -- "no held command" --> N
    L --> N["Sleep 50 ms"]
    M --> N
    N --> C
```

The script has two concurrent parts: the **main loop** (keyboard to commands) and the **reader thread** (telemetry to screen).

### 9.3 Arduino firmware flow (`arduino_controller.ino`)

```mermaid
flowchart TD
    S["setup: serial ports, pins, motors stopped"] --> L["loop"]
    L --> H["handleCommands: read Bluetooth and USB"]
    H --> SE{"80 ms since last reading?"}
    SE -- yes --> RS["readSensors: right, center, left"]
    SE -- no --> TE
    RS --> TE{"200 ms since last telemetry?"}
    TE -- yes --> TL["sendTelemetry"]
    TE -- no --> MD
    TL --> MD{"Mode?"}
    MD -- "AUTO" --> AU["autonomous: state machine"]
    MD -- "MANUAL" --> WD{"No command for 400 ms?"}
    WD -- yes --> ST["Stop motors"]
    WD -- no --> L
    AU --> L
    ST --> L
```

The loop never blocks for long: sensor reads take about 40 ms in total (three sensors with a 15 ms gap to avoid echo crosstalk), and every maneuver in autonomous mode is a timed state, not a `delay()`. This keeps the car responsive to a `M` or `P` key at any moment.

### 9.4 Command and telemetry protocol

| Direction | Content | Notes |
|---|---|---|
| PC to car | One ASCII character per command | Case-insensitive. Movement commands are ignored in autonomous mode; `P`, `M` and speed digits always work. |
| Car to PC | `L:<cm> C:<cm> R:<cm> M:<M or A>` plus a newline | Every 200 ms, in both modes. Also sent to the USB serial monitor. |
| Car to PC | `MODE: AUTONOMOUS`, `MODE: MANUAL`, `SPEED: <0-255>`, `EXIT FOUND` | Event messages |

---

## 10. Autonomous mode in detail

### 10.1 The algorithm: right-hand rule

Priorities evaluated in the `FOLLOW` state, in this order:

1. **Exit:** all three distances exceed `EXIT_CM` (60 cm): stop, print `EXIT FOUND`, return to manual mode.
2. **Right is open** (right distance above `OPEN_CM`): turn right. If the front is still clear, first advance briefly (`PRE_TURN`) so the car is centered on the junction before turning.
3. **Front is blocked** (center distance below `FRONT_STOP_CM`): turn left if the left side is open; otherwise make a U-turn (dead end).
4. **Otherwise** go straight, correcting the heading to stay centered between the walls.

### 10.2 State machine

```mermaid
stateDiagram-v2
    [*] --> FOLLOW
    FOLLOW --> PRE_TURN: right open and front clear
    FOLLOW --> TURNING: right open and front close, or front blocked
    PRE_TURN --> TURNING: advance time done or front close
    TURNING --> POST_TURN: turn time done
    POST_TURN --> FOLLOW: post-turn time done or front close
    FOLLOW --> [*]: all sensors open, exit found
```

`POST_TURN` drives forward while ignoring side openings, so the car does not detect the junction it just left.

### 10.3 Tunable constants (top of `arduino_controller.ino`)

| Constant | Default | Meaning | Adjust when |
|---|---|---|---|
| `FRONT_STOP_CM` | 8 | Front distance that counts as a wall | The car hits the front wall (raise it) |
| `OPEN_CM` | 20 | Side distance that counts as an opening. Must be larger than the corridor wall gap | Measure your corridor first |
| `SIDE_MIN_CM` | 4 | Too close to a side wall: steer away | The car scrapes a wall |
| `BALANCE_CM` | 3 | Tolerated left/right difference when centering | The car zigzags (raise it) |
| `EXIT_CM` | 60 | All sensors beyond this means "outside the maze" | Maze is wider than expected |
| `TURN_90_MS` | 350 | Time of a 90 degree spin | **Always calibrate** |
| `ADVANCE_MS` | 250 | Forward time before a turn | Clips the inner corner (raise) or turns early (lower) |
| `POST_TURN_MS` | 400 | Forward time after a turn | Re-detects the same opening (raise) |
| `MAX_CM` | 100 | Readings are clipped to this value | Rarely |
| `speed` | 200 | Default motor power (0 to 255) | Car is too fast or too weak |

The ultrasonic sensors are only reliable above about 2 cm, which is why `FRONT_STOP_CM` is kept well above that limit and readings below 2 cm are clamped to 2.

---

## 11. Calibration and testing checklist

Test from the bottom up, so that every failure points to a single cause.

**Stage 1: sensors (USB only)**
Open the Arduino Serial Monitor at 9600 baud. Place an object about 10 cm in front of each sensor, one at a time: only the matching value (`L`, `C` or `R`) must change. A value stuck at 100 or 2 indicates a miswired Trig or Echo.

**Stage 2: radio link**
Pair the HC-06 ([section 6](#6-pairing-the-hc-06-with-windows-11-and-finding-the-com-port)), then run `python car_monitor.py`. Telemetry must stream and the HC-06 LED must turn solid.

**Stage 3: manual mode, wheels lifted**
Press `M`, then test `W`, `S`, `A`, `D`, `Q`, `E`. If the car spins the wrong way, swap the roles of motor 1 and motor 2 in `drive(m1, m2)`. Press `X`: the wheels must stop.

**Stage 4: speed and turn calibration, on the floor**
1. Find the lowest speed level (`1` to `9`) at which the car starts moving from rest. Spinning needs more torque than driving straight.
2. Calibrate `TURN_90_MS`. Add this line inside the `switch (c)` of `handleCommands()` (optional calibration command):

```cpp
case 'T': drive(-1, 1); delay(TURN_90_MS); drive(0, 0); break;   // one timed right turn
```

   Then press `T` once and adjust `TURN_90_MS` in steps of about 20 ms until the turn is exactly 90 degrees. Final check: pressing `T` four times must leave the car facing its original direction.
3. Calibrate with a **fully charged** battery and at the **same speed level** you will use in the maze, because motor speed changes as the battery drains.

**Stage 5: autonomous mode**
First with the wheels lifted (act as the maze with your hands), then on the floor: straight corridor, one right corner, one left corner, dead end, and finally the full maze. Press `M` at any moment to stop the car.

---

## 12. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `could not open port` or `PermissionError` | Wrong (incoming) COM port, port held by another program, or HC-06 connected to a phone | Use the **Outgoing** port; close other programs; disconnect the phone |
| Port opens but HC-06 LED keeps blinking | Not connected yet | Wait up to 10 s; re-pair the device |
| LED solid but no telemetry | HC-06 TX/RX swapped, wrong pins, or missing common GND | Check the wiring in [section 3](#3-wiring) |
| Garbled characters | Baud rate mismatch | The HC-06 default is 9600; the code uses 9600 |
| Link drops or Arduino resets when the motors start | Voltage drop from the motor current surge | Charge the batteries; check the battery holder contacts; add a 470 to 1000 uF capacitor across the supply |
| Pressing keys prints nothing with `DEBUG = True` | Script is not reading the real console | Run from plain PowerShell or cmd; make sure no old Python process is running (`tasklist \| findstr python`, then `taskkill /F /IM python.exe`) |
| Car stutters while a key is held | `HOLD_FIRST` shorter than the keyboard repeat delay | Raise `HOLD_FIRST` to 0.35 to 0.4, or shorten the Windows repeat delay |
| Car does not move at low speed levels | Motors stall under the minimum torque | Raise the lower bound in `map(c - '0', 1, 9, 100, 255)` |
| Autonomous turns are inaccurate | Open-loop timing and battery level | Recalibrate `TURN_90_MS` at the working speed and charge level |

---

## 13. Known limitations

- **Turns are open-loop.** There are no encoders or gyroscope; a 90 degree turn is a duration, so errors accumulate as the battery drains. A gyroscope (for example an MPU6050) would be the natural upgrade.
- **Wall following is not a complete maze solver.** It finds an exit connected to the outer wall, but it does not produce the shortest path and fails if the goal is inside an island of walls. A solver with memory (flood fill, Tremaux) would make the agent model-based.
- **The exit detection is an assumption:** "all three sensors see open space". Adjust `EXIT_CM` to your maze.
- **The Bluetooth link is half-duplex in software** (`SoftwareSerial`): while the Arduino transmits, it may miss incoming bytes. The PC resends held commands every 50 ms and the car has a 0.4 s watchdog to compensate.
- **The PC script runs on Windows only** because it uses `msvcrt`.