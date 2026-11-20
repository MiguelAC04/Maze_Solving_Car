import msvcrt, serial, threading, time

PORT  = "COM13"          # outgoing COM port of the HC-06
DEBUG = True            # prints every key the script receives (set False when it works)

KEYS = {'w': 'F', 's': 'B', 'a': 'L', 'd': 'R', 'q': 'G', 'e': 'I'}
HOLD_FIRST  = 0.3       # seconds of motion after a new key press
HOLD_REPEAT = 0.15      # extension for each key-repeat event while the key is held

ser = serial.Serial(PORT, 9600, timeout=0.1)
running = True

def reader():                                   # print the car's telemetry
    while running:
        try:
            line = ser.readline().decode(errors='ignore').strip()
            if line: print(line)
        except serial.SerialException:
            break

threading.Thread(target=reader, daemon=True).start()
print("SCRIPT v4 (msvcrt) | P: autonomous | M: manual | W/A/S/D: drive | "
      "Q/E: forward-left/right | Space: stop | T: test turn | Esc or X: quit")

cmd, deadline, mode = None, None, 0.0
try:
    while True:
        if msvcrt.kbhit():
            ch = msvcrt.getwch()
            if DEBUG: print(f"[key] {ch!r}")
            k = ch.lower()
            if ch in ('\x1b', '\x03') or k == 'x':      # Esc, Ctrl+C or X
                break
            elif k in KEYS:
                c, now = KEYS[k], time.time()
                if c == cmd and now < deadline:         # key repeat: still held
                    deadline = now + HOLD_REPEAT
                else:                                   # new press
                    cmd, deadline = c, now + HOLD_FIRST
            elif ch == ' ':
                cmd = None; ser.write(b'S')
            elif k == 'p':
                cmd = None; ser.write(b'P')
            elif k == 'm':
                cmd = None; ser.write(b'M')
            elif k == 't':
                ser.write(b'T')
            elif k in '123456789':
                ser.write(k.encode())              # set the speed level

        now = time.time()
        if cmd and now < deadline:
            ser.write(cmd.encode())                     # resend while "held"
        elif cmd:                                       # expired: key was released
            ser.write(b'S'); cmd = None
        time.sleep(0.05)
finally:
    running = False
    try: ser.write(b'S')
    except Exception: pass
    ser.close()