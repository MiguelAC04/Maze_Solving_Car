import argparse
import msvcrt
import re
import sys
import threading
import time
import serial
import serial.tools.list_ports as lp

KEYS = {'w': 'F', 's': 'B', 'a': 'A', 'd': 'D', 'q': 'G', 'e': 'I'}
HOLD_FIRST = 0.3        # seconds of motion after a new key press
HOLD_REPEAT = 0.15      # extension for each key-repeat event while the key is held


def find_outgoing_bluetooth_ports():
    """Scans for paired Bluetooth SPP outgoing (client) COM ports with non-zero remote MAC."""
    candidates = []
    for p in lp.comports():
        hwid = p.hwid or ""
        if "BTHENUM" in hwid.upper():
            m = re.search(r'&([0-9A-Fa-f]{12})_', hwid) or re.search(r'([0-9A-Fa-f]{12})_', hwid)
            if m:
                mac = m.group(1).upper()
                if mac != "000000000000":
                    candidates.append((p.device, mac, p.description))
    return candidates


def resolve_port(requested_port=None):
    """Returns the port to use, automatically detecting the outgoing HC-06 port if not specified."""
    if requested_port:
        return requested_port, None

    candidates = find_outgoing_bluetooth_ports()
    if not candidates:
        all_ports = [p.device for p in lp.comports()]
        print("[!] No outgoing Bluetooth SPP ports detected.")
        if all_ports:
            print(f"    Available system ports: {', '.join(all_ports)}")
        else:
            print("    No COM ports found at all.")
        print("    Ensure the HC-06 is paired in Windows Bluetooth settings.")
        return None, None

    if len(candidates) == 1:
        port, mac, desc = candidates[0]
        print(f"[*] Auto-detected Bluetooth HC-06 on {port} (MAC: {mac})")
        return port, mac

    print("[*] Multiple Bluetooth outgoing ports found:")
    for i, (port, mac, desc) in enumerate(candidates):
        print(f"    [{i + 1}] {port} - MAC: {mac} ({desc})")
    selected_port, selected_mac, _ = candidates[0]
    print(f"[*] Defaulting to {selected_port} (use --port to specify another)")
    return selected_port, selected_mac


def connect_serial(port, baudrate=9600, timeout_sec=15.0):
    """Attempts to connect to the serial port with a timeout."""
    start_time = time.time()
    print(f"[*] Connecting to {port} (timeout: {timeout_sec:.0f}s)...")

    while time.time() - start_time < timeout_sec:
        # Check if user wants to cancel early during connection
        if msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch in ('\x1b', '\x03') or ch.lower() == 'x':
                print("\n[!] Connection canceled by user.")
                return None

        try:
            ser = serial.Serial(port, baudrate, timeout=0.1)
            print(f"[+] Successfully connected to {port}!")
            return ser
        except (serial.SerialException, OSError) as e:
            remaining = timeout_sec - (time.time() - start_time)
            if remaining > 0:
                print(f"[-] Waiting for {port} to be ready... ({remaining:.1f}s remaining, Esc to cancel)", end="\r")
                time.sleep(1.0)

    print(f"\n[!] Connection timed out after {timeout_sec:.0f}s.")
    print("    Make sure the car is powered ON and the HC-06 LED is blinking (ready to connect).")
    return None


def main():
    parser = argparse.ArgumentParser(description="Maze Solving Car - PC Bluetooth Monitor & Controller")
    parser.add_argument("-p", "--port", type=str, default=None, help="COM port (e.g. COM3). Auto-detected if omitted.")
    parser.add_argument("-b", "--baud", type=int, default=9600, help="Baud rate (default: 9600)")
    parser.add_argument("-t", "--timeout", type=float, default=15.0, help="Connection timeout in seconds (default: 15.0)")
    parser.add_argument("-d", "--debug", action="store_true", help="Print received keyboard keys")
    args = parser.parse_args()

    port, mac = resolve_port(args.port)
    if not port:
        sys.exit(1)

    ser = connect_serial(port, args.baud, args.timeout)
    if not ser:
        sys.exit(1)

    running = True
    connection_lost = threading.Event()

    def reader():
        while running and not connection_lost.is_set():
            try:
                line = ser.readline().decode(errors='ignore').strip()
                if line:
                    print(line)
            except (serial.SerialException, OSError):
                connection_lost.set()
                break

    reader_thread = threading.Thread(target=reader, daemon=True)
    reader_thread.start()

    print("\n" + "=" * 80)
    print("SCRIPT v5 (Auto-Port) | P: autonomous | M: manual | W/A/S/D: drive")
    print("Q/E: curve left/right | [ / ]: 5 deg trim | Space: stop | 1-9: speed | Esc/X: quit")
    print("=" * 80 + "\n")

    cmd, deadline = None, None
    try:
        while True:
            if connection_lost.is_set():
                print(f"\n[!] Connection lost to {port}. Attempting to reconnect (timeout: {args.timeout:.0f}s)...")
                try:
                    ser.close()
                except Exception:
                    pass
                connection_lost.clear()
                ser = connect_serial(port, args.baud, args.timeout)
                if not ser:
                    print("[!] Reconnect failed. Exiting.")
                    break
                # Restart reader thread for the new serial connection
                reader_thread = threading.Thread(target=reader, daemon=True)
                reader_thread.start()

            if msvcrt.kbhit():
                ch = msvcrt.getwch()
                if args.debug:
                    print(f"[key] {ch!r}")
                k = ch.lower()

                if ch in ('\x1b', '\x03') or k == 'x':  # Esc, Ctrl+C or X
                    break
                elif k in KEYS:
                    c, now = KEYS[k], time.time()
                    if c == cmd and deadline and now < deadline:  # key repeat: still held
                        deadline = now + HOLD_REPEAT
                    else:  # new press
                        cmd, deadline = c, now + HOLD_FIRST
                elif ch == ' ':
                    cmd = None
                    try:
                        ser.write(b'S')
                    except Exception:
                        pass
                elif k == 'p':
                    cmd = None
                    try:
                        ser.write(b'P')
                    except Exception:
                        pass
                elif k == 'm':
                    cmd = None
                    try:
                        ser.write(b'M')
                    except Exception:
                        pass
                elif k == 't':
                    try:
                        ser.write(b'T')
                    except Exception:
                        pass
                elif k in ('[', '<'):
                    try:
                        ser.write(b'<')
                    except Exception:
                        pass
                elif k in (']', '>'):
                    try:
                        ser.write(b'>')
                    except Exception:
                        pass
                elif k in '123456789':
                    try:
                        ser.write(k.encode())  # set speed level
                    except Exception:
                        pass

            now = time.time()
            if cmd and deadline and now < deadline:
                try:
                    ser.write(cmd.encode())  # resend while held
                except (serial.SerialException, OSError):
                    connection_lost.set()
            elif cmd:
                try:
                    ser.write(b'S')  # expired: key released
                except Exception:
                    pass
                cmd = None

            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        running = False
        print("\n[*] Shutting down...")
        try:
            ser.write(b'S')
        except Exception:
            pass
        try:
            ser.close()
        except Exception:
            pass
        print("[*] Port closed. Goodbye!")


if __name__ == "__main__":
    main()
