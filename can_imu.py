# --- FISH LITE PCB OVER CAN: accel, gyro and orientation for the GUI's IMU 2 panel ---
# Called from my_app.py's hardware loop. A background thread does the reading, so a quiet or
# unplugged bus never slows the servos. The PCB is optional, like every device in sensors.py.
#
# bass-can.service (can-up.sh) starts can0; this file only listens on it.
# Wiring (Adafruit 5877 CAN Bus BFF, MCP25625 on SPI0): see README section 2.
# Settings: /etc/default/bass-can

import math
import os
import threading
import time

try:
    import can                  # python-can
    import read_imu
except ImportError:
    can = None

CHANNEL = "can0"
RETRY_S = 2.0
STALE_S = 1.0                   # no IMU report for this long -> "no data"
NET_DIR = "/sys/class/net"
BUS_STATE_FILE = "/run/bass-can/status"     # written by can-up.sh


def node_from_env():
    """CAN_NODE=1-15 picks one PCB; empty means the first one heard."""
    text = os.environ.get("CAN_NODE", "").strip()
    if not text:
        return None
    if text.isdigit() and 1 <= int(text) <= 15:
        return int(text)
    print(f"CAN_NODE={text!r} is not 1-15; using the first node heard.")
    return None


def open_socketcan():
    # The kernel drops everything but the IMU reports, so other traffic costs no Python time
    filters = [{"can_id": base, "can_mask": 0x7F0, "extended": False} for base in read_imu.REPORTS]
    return can.Bus(interface="socketcan", channel=CHANNEL, can_filters=filters)


def quat_to_euler(x, y, z, w):
    """Roll, pitch, yaw in degrees, or None for an all-zero quaternion."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-6:
        return None
    x, y, z, w = x / n, y / n, z / n, w / n
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return tuple(math.degrees(a) for a in (roll, pitch, yaw))


class CanImu:
    def __init__(self, open_bus=open_socketcan, net_dir=NET_DIR, state_file=BUS_STATE_FILE):
        self.open_bus = open_bus
        self.if_dir = os.path.join(net_dir, CHANNEL)
        self.state_file = state_file
        self.node = node_from_env()
        self.lock = threading.Lock()
        self.values = {}
        self.last_report = None
        self.last_error = None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        if can is None:
            print("python-can not installed: the Fish Lite PCB won't be read (re-run setup.sh).")
            return
        while True:
            if os.path.isdir(self.if_dir):
                try:
                    with self.open_bus() as bus:
                        print(f"Listening for the Fish Lite PCB on {CHANNEL}.")
                        while True:
                            msg = bus.recv(timeout=1.0)
                            if msg is not None:
                                self._handle(msg)
                except Exception as e:      # e.g. can0 went down while can-up.sh tries bitrates
                    if str(e) != self.last_error:
                        self.last_error = str(e)
                        print(f"CAN read stopped, retrying every {RETRY_S:.0f}s: {e}")
            time.sleep(RETRY_S)

    def _handle(self, msg):
        report = read_imu.parse(msg)
        if report is None:
            return
        node, base, v = report
        if self.node is None:
            self.node = node
            print(f"Fish Lite PCB online: node {node}.")
        if node != self.node:
            return
        if base == read_imu.ACCEL:
            new = dict(zip(("accX", "accY", "accZ"), v))
        elif base == read_imu.GYRO:         # rad/s on the bus, deg/s in the GUI
            new = dict(zip(("gyrX", "gyrY", "gyrZ"), map(math.degrees, v)))
        else:
            new = dict(zip(("roll", "pitch", "yaw"), quat_to_euler(*v) or ()))
        with self.lock:
            self.values.update(new)
            self.last_report = time.monotonic()

    def _why_no_data(self):
        """(status, what to check) while no IMU reports are arriving."""
        if can is None:
            return "offline", "python-can not installed, re-run setup.sh"
        if not os.path.isdir(self.if_dir):
            return "offline", "CAN converter not found: check its SPI wiring and 3V/5V, then reboot"
        try:
            with open(self.state_file) as f:
                state = f.read().strip()
        except OSError:
            state = "can0 is not started"
        who = f"node {self.node}" if self.node else "the PCB"
        return "no data", f"nothing from {who} ({state})"

    def update(self, telemetry):
        with self.lock:
            telemetry["imu2"].update(self.values)
            ok = self.last_report is not None and time.monotonic() - self.last_report < STALE_S
        status, detail = ("ok", f"node {self.node} online") if ok else self._why_no_data()
        # Replaced in one go so the web thread never sees half an update
        telemetry["can"] = {"status": status, "node": self.node, "detail": detail}
