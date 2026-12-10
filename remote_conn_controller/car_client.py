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


# The car's SoftwareSerial port drops incoming bytes while it is transmitting, so an order
# line can arrive damaged. The car confirms every good line with ACK:START; without it the
# line is sent again. A resend cannot run an order twice: while an order runs, the car
# ignores everything except stop bytes.
ORDER_RECEIPT_TIMEOUT_S = 0.8
ORDER_SEND_ATTEMPTS = 3


def order_timeout_s(order):
    """Generous time limit for one order: square-up searches can take several seconds."""
    return 20.0 + 6.0 * order.cells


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
        self._receipt_event = threading.Event()   # set when the car answers an order line
        self._receipt_ok = False                   # True for ACK:START (or DONE), False for ACK:ERR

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
        """Immediately halts all motors and releases any thread waiting for an ACK.
        The stop byte is sent twice, 60 ms apart, in case the car was transmitting and missed
        the first one."""
        with self._state_lock:
            self._stopped = True
            self._ack_event.set()
            self._receipt_event.set()
        if self.is_connected():
            try:
                self.ser.write(b'S')
                time.sleep(0.06)
                self.ser.write(b'S')
                self.log("[!] Emergency STOP sent.")
            except Exception as e:
                self.log(f"[!] Error sending stop: {e}")

    def send_manual_cmd(self, char_cmd):
        """Sends a manual driving character ('F', 'B', 'A', 'D', 'S', '1'-'9', etc.)."""
        if self.is_connected():
            try:
                self.ser.write(char_cmd.upper().encode())
            except Exception as e:
                self.log(f"[!] Error sending manual command: {e}")

    def send_action_and_wait(self, action_char, timeout_sec=15.0, block=True):
        """
        Sends a single-byte action ('<', '>', 'T') and blocks until the matching ACK:DONE arrives.
        Only one action can be in flight: with block=False a second caller is rejected instead
        of waiting.
        Returns: (success: bool, dL: int, dC: int, dR: int). Fails on timeout, rejection or stop.
        """
        return self._run_action(action_char.upper().encode(), _normalize_action(action_char),
                                label=action_char, timeout_sec=timeout_sec, block=block,
                                needs_receipt=False)

    def send_order_and_wait(self, order, block=True):
        """
        Sends one order line (see maze_planner.Order.to_line) and blocks until the car reports
        it done. The line is resent if the car does not confirm it (ACK:START).
        Returns: (success: bool, dL: int, dC: int, dR: int) with the car's final readings.
        """
        line = order.to_line()
        return self._run_action((line + "\n").encode(), order.action, label=line,
                                timeout_sec=order_timeout_s(order), block=block,
                                needs_receipt=True)

    def _run_action(self, payload, expected, label, timeout_sec, block, needs_receipt):
        fail = (False, 100, 100, 100)
        if not self.is_connected():
            self.log("[!] Cannot send action: Not connected to car.")
            return fail

        if not self._cmd_lock.acquire(blocking=block):
            self.log(f"[!] Action '{label}' rejected: another action is still in progress.")
            return fail
        try:
            with self._state_lock:
                self._expected_action = expected
                self._ack_sensors = None
                self._stopped = False
                self._ack_event.clear()

            sent = self._send_until_received(payload, label) if needs_receipt else self._write(payload, label)
            if not sent:
                with self._state_lock:
                    self._expected_action = None
                return fail

            signaled = self._ack_event.wait(timeout=timeout_sec)
            with self._state_lock:
                stopped = self._stopped
                sensors = self._ack_sensors
                self._expected_action = None   # ACKs that arrive after this point are ignored

            if stopped:
                self.log(f"[!] Action '{label}' interrupted by stop.")
                return fail
            if not signaled or sensors is None:
                self.log(f"[!] Action '{label}' timed out after {timeout_sec:.1f}s.")
                return fail

            dL, dC, dR = sensors
            self.log(f"[+] ACK:DONE for '{label}' (L:{dL} C:{dC} R:{dR})")
            return True, dL, dC, dR
        finally:
            self._cmd_lock.release()

    def _write(self, payload, label):
        try:
            self.ser.write(payload)
            self.log(f"-> Sent '{label}' (waiting for car ACK)...")
            return True
        except Exception as e:
            self.log(f"[!] Serial write failed: {e}")
            return False

    def _send_until_received(self, payload, label):
        """Writes an order line until the car confirms it. Returns False if it never does."""
        for attempt in range(1, ORDER_SEND_ATTEMPTS + 1):
            with self._state_lock:
                self._receipt_ok = False
                self._receipt_event.clear()
            if not self._write(payload, label):
                return False
            self._receipt_event.wait(timeout=ORDER_RECEIPT_TIMEOUT_S)
            with self._state_lock:
                received, stopped = self._receipt_ok, self._stopped
            if stopped:
                return True   # the waiter reports the stop
            if received:
                return True
            self.log(f"[!] Car did not confirm '{label}' (attempt {attempt}/{ORDER_SEND_ATTEMPTS}).")
        self.log(f"[!] Giving up on '{label}': the car never confirmed it.")
        return False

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
                            self._receipt_event.set()
                    self.log(f"[CAR] {raw}")
                    continue

                # ACK:START <action> confirms an order line; ACK:ERR means it arrived damaged
                if raw.startswith("ACK:START") or raw.startswith("ACK:ERR"):
                    parts = raw.split()
                    started = raw.startswith("ACK:START")
                    with self._state_lock:
                        if self._expected_action is not None and (
                                not started or (len(parts) > 1 and parts[1] == self._expected_action)):
                            self._receipt_ok = started
                            self._receipt_event.set()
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
                            self._receipt_ok = True        # a DONE also proves the line arrived
                            self._receipt_event.set()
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
