import re
import threading
import time
import serial
import serial.tools.list_ports as lp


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


def _normalize_action(char):
    """Maps a command character to the action name the car reports in its ACK."""
    c = char.upper()
    return {'[': '<', ']': '>'}.get(c, c)


class CarBluetoothClient:
    """Manages serial connection, telemetry streaming, manual driving, and synchronous RPC commands."""

    def __init__(self, on_telemetry=None, on_log=None):
        self.ser = None
        self.running = False
        self.on_telemetry = on_telemetry  # Callback: fn(dL, dC, dR, mode)
        self.on_log = on_log              # Callback: fn(text)
        self._reader_thread = None

        # One atomic action may be in flight at a time (_cmd_lock). _state_lock guards the fields
        # shared with the reader thread.
        self._cmd_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._ack_event = threading.Event()
        self._expected_action = None   # ACK action name we are waiting for, or None when idle
        self._ack_sensors = None       # (dL, dC, dR) from the matching ACK
        self._stopped = False          # set by emergency_stop / ACK:STOP to release the waiter

    def log(self, msg):
        if self.on_log:
            self.on_log(msg)
        else:
            print(f"[*] {msg}")

    def connect(self, port=None, baudrate=9600):
        if not port:
            candidates = find_outgoing_bluetooth_ports()
            if not candidates:
                self.log("[!] No Bluetooth outgoing COM port detected. Please pair HC-06 in Windows Bluetooth settings.")
                return False
            port = candidates[0][0]

        self.log(f"Connecting to {port} (baud {baudrate})...")
        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.1)
            self.running = True
            self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
            self._reader_thread.start()
            self.log(f"[+] Connected to {port} successfully!")
            return True
        except Exception as e:
            self.log(f"[!] Failed to connect to {port}: {e}")
            self.ser = None
            return False

    def disconnect(self):
        self.running = False
        if self.ser:
            try:
                self.ser.write(b'S')
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.log("[-] Disconnected from car.")

    def is_connected(self):
        return self.ser is not None and self.ser.is_open

    def emergency_stop(self):
        """Immediately halts all motors and releases any thread waiting for an ACK."""
        with self._state_lock:
            self._stopped = True
            self._ack_event.set()
        if self.is_connected():
            try:
                self.ser.write(b'S')
                self.log("[!] Emergency STOP sent.")
            except Exception as e:
                self.log(f"[!] Error sending stop: {e}")

    def send_manual_cmd(self, char_cmd):
        """Sends a manual driving character ('F', 'B', 'L', 'R', 'S', '1'-'9', etc.)."""
        if self.is_connected():
            try:
                self.ser.write(char_cmd.upper().encode())
            except Exception as e:
                self.log(f"[!] Error sending manual command: {e}")

    def send_action_and_wait(self, action_char, timeout_sec=15.0, block=True):
        """
        Sends an atomic action ('N', 'L', 'R', 'U', '<', '>') and blocks until the matching
        ACK:DONE arrives. Only one action can be in flight: with block=False a second caller is
        rejected instead of waiting.
        Returns: (success: bool, dL: int, dC: int, dR: int). Fails on timeout, rejection or stop.
        """
        fail = (False, 100, 100, 100)
        if not self.is_connected():
            self.log("[!] Cannot send action: Not connected to car.")
            return fail

        if not self._cmd_lock.acquire(blocking=block):
            self.log(f"[!] Action '{action_char}' rejected: another action is still in progress.")
            return fail
        try:
            expected = _normalize_action(action_char)
            with self._state_lock:
                self._expected_action = expected
                self._ack_sensors = None
                self._stopped = False
                self._ack_event.clear()

            try:
                self.ser.write(action_char.upper().encode())
                self.log(f"-> Sent action: '{action_char}' (waiting for car ACK)...")
            except Exception as e:
                self.log(f"[!] Serial write failed: {e}")
                with self._state_lock:
                    self._expected_action = None
                return fail

            signaled = self._ack_event.wait(timeout=timeout_sec)
            with self._state_lock:
                stopped = self._stopped
                sensors = self._ack_sensors
                self._expected_action = None   # ACKs that arrive after this point are ignored

            if stopped:
                self.log(f"[!] Action '{action_char}' interrupted by stop.")
                return fail
            if not signaled or sensors is None:
                self.log(f"[!] Action '{action_char}' timed out after {timeout_sec:.1f}s.")
                return fail

            dL, dC, dR = sensors
            self.log(f"[+] ACK:DONE for '{expected}' (L:{dL} C:{dC} R:{dR})")
            return True, dL, dC, dR
        finally:
            self._cmd_lock.release()

    def nudge_left(self):
        """Sends a 5-degree left micro-turn nudge (rejected if another action is in progress)."""
        return self.send_action_and_wait('<', timeout_sec=5.0, block=False)

    def nudge_right(self):
        """Sends a 5-degree right micro-turn nudge (rejected if another action is in progress)."""
        return self.send_action_and_wait('>', timeout_sec=5.0, block=False)

    def _reader_loop(self):
        """Asynchronously reads lines, parses telemetry and ACK events."""
        while self.running and self.ser:
            try:
                raw = self.ser.readline().decode(errors='ignore').strip()
                if not raw:
                    continue

                # ACK:STOP releases whoever is waiting for an action to finish
                if raw.startswith("ACK:STOP"):
                    with self._state_lock:
                        if self._expected_action is not None:
                            self._stopped = True
                            self._ack_event.set()
                    self.log(f"[CAR] {raw}")
                    continue

                # Parse ACK:DONE <ACTION> L:<cm> C:<cm> R:<cm>; only the awaited action releases the waiter
                if raw.startswith("ACK:DONE"):
                    parts = raw.split()
                    try:
                        action = parts[1]
                        sensors = (int(parts[2].split(':')[1]),
                                   int(parts[3].split(':')[1]),
                                   int(parts[4].split(':')[1]))
                    except (IndexError, ValueError):
                        self.log(f"[!] Malformed ACK ignored: {raw}")
                        continue
                    with self._state_lock:
                        if self._expected_action is not None and _normalize_action(action) == self._expected_action:
                            self._ack_sensors = sensors
                            self._ack_event.set()
                            matched = True
                        else:
                            matched = False
                    self.log(f"[CAR] {raw}" if matched else f"[CAR] {raw} (unexpected ACK ignored)")
                    continue

                # Parse Telemetry: L:12 C:40 R:12 M:A
                if raw.startswith("L:") and "C:" in raw and "R:" in raw:
                    m = re.search(r'L:(\d+)\s+C:(\d+)\s+R:(\d+)\s+M:([AM])', raw)
                    if m:
                        dL = int(m.group(1))
                        dC = int(m.group(2))
                        dR = int(m.group(3))
                        mode = m.group(4)
                        if self.on_telemetry:
                            self.on_telemetry(dL, dC, dR, mode)
                    continue

                # Normal log / status prints (mode changes, speed, ready, etc.)
                self.log(f"[CAR] {raw}")

            except (serial.SerialException, OSError):
                self.log("[!] Serial link broken.")
                break
            except Exception:
                pass
