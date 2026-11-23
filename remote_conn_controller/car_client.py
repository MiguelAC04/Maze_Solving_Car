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


class CarBluetoothClient:
    """Manages serial connection, telemetry streaming, manual driving, and synchronous RPC commands."""

    def __init__(self, on_telemetry=None, on_log=None):
        self.ser = None
        self.running = False
        self.on_telemetry = on_telemetry  # Callback: fn(dL, dC, dR, mode)
        self.on_log = on_log              # Callback: fn(text)
        self._reader_thread = None

        self._ack_event = threading.Event()
        self._last_ack_action = None
        self._last_ack_sensors = (100, 100, 100)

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
        """Immediately halts all motors."""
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

    def send_action_and_wait(self, action_char, timeout_sec=15.0):
        """
        Sends an atomic action ('N', 'L', 'R', 'U', '<', '>') and blocks until ACK:DONE is received.
        Returns: (success: bool, dL: int, dC: int, dR: int)
        """
        if not self.is_connected():
            self.log("[!] Cannot send action: Not connected to car.")
            return False, 100, 100, 100

        self._ack_event.clear()
        self._last_ack_action = None

        try:
            cmd = action_char.upper().encode()
            self.ser.write(cmd)
            self.log(f"-> Sent action: '{action_char}' (waiting for car ACK)...")
        except Exception as e:
            self.log(f"[!] Serial write failed: {e}")
            return False, 100, 100, 100

        signaled = self._ack_event.wait(timeout=timeout_sec)
        if not signaled:
            self.log(f"[!] Action '{action_char}' timed out after {timeout_sec:.1f}s.")
            return False, 100, 100, 100

        dL, dC, dR = self._last_ack_sensors
        self.log(f"[+] ACK:DONE for '{self._last_ack_action}' (L:{dL} C:{dC} R:{dR})")
        return True, dL, dC, dR

    def nudge_left(self):
        """Sends a 5-degree left micro-turn nudge."""
        return self.send_action_and_wait('<', timeout_sec=5.0)

    def nudge_right(self):
        """Sends a 5-degree right micro-turn nudge."""
        return self.send_action_and_wait('>', timeout_sec=5.0)

    def _reader_loop(self):
        """Asynchronously reads lines, parses telemetry and ACK events."""
        while self.running and self.ser:
            try:
                raw = self.ser.readline().decode(errors='ignore').strip()
                if not raw:
                    continue

                # Parse ACK:DONE <ACTION> L:<cm> C:<cm> R:<cm>
                if raw.startswith("ACK:DONE"):
                    parts = raw.split()
                    if len(parts) >= 5:
                        action = parts[1]
                        try:
                            dL = int(parts[2].split(':')[1])
                            dC = int(parts[3].split(':')[1])
                            dR = int(parts[4].split(':')[1])
                            self._last_ack_action = action
                            self._last_ack_sensors = (dL, dC, dR)
                            self._ack_event.set()
                        except Exception:
                            pass
                    self.log(f"[CAR] {raw}")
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
