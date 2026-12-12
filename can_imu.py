# --- FISH LITE PCBS OVER CAN: IMU, bend, temperature, humidity and servo state for the GUI ---
# Called from my_app.py's hardware loop. A background thread does the reading, so a quiet or
# unplugged bus never slows the servos. Each PCB is optional, like every device in sensors.py.
# can_servo.py uses the same connection to move the PCBs' servos.
#
# The message formats come from fish_control.py, the PCBs' own command-line tool.
# bass-can.service (can-up.sh) starts can0; this file only listens and sends on it.
# Wiring (Adafruit 5877 CAN Bus BFF, MCP25625 on SPI0): see README section 2.
# Settings: /etc/default/bass-can

import math
import os
import threading
import time

import fish_control

try:
    import can                  # python-can
except ImportError:
    can = None

CHANNEL = "can0"
DEFAULT_NODES = (1, 2)
RETRY_S = 2.0
# A reading older than this is not shown. The PCBs send heartbeat and environment less often.
STALE_S = 1.0
MAX_AGE_S = {"heartbeat": 1.5, "environment": 2.5}
NET_DIR = "/sys/class/net"
BUS_STATE_FILE = "/run/bass-can/status"     # written by can-up.sh


def nodes_from_env():
    """CAN_NODES=1,2 lists the PCBs to show, by node number (1-15)."""
    nodes = []
    for text in os.environ.get("CAN_NODES", "").replace(",", " ").split():
        if text.isdigit() and 1 <= int(text) <= 15:
            if int(text) not in nodes:
                nodes.append(int(text))
        else:
            print(f"CAN_NODES: ignoring {text!r}, node numbers are 1-15.")
    return nodes or list(DEFAULT_NODES)


def open_socketcan():
    # The kernel drops everything but the PCBs' reports, so other traffic costs no Python time
    filters = [{"can_id": base, "can_mask": 0x7F0, "extended": False} for base in fish_control.REPORTS]
    return can.Bus(interface="socketcan", channel=CHANNEL, can_filters=filters)


def decode(msg):
    """python-can message -> fish_control.decode()'s dictionary, or None if it isn't a PCB report."""
    # Linux marks these kinds in the ID's top bits, and fish_control.decode() rejects them by that
    flags = (msg.is_extended_id << 31) | (msg.is_remote_frame << 30) | (msg.is_error_frame << 29)
    return fish_control.decode(
        fish_control.FRAME.pack(msg.arbitration_id | flags, msg.dlc, bytes(msg.data)))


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


class Pcb:
    """Latest readings from one node."""
    def __init__(self, node):
        self.node = node
        self.imu = dict.fromkeys(
            ("accX", "accY", "accZ", "gyrX", "gyrY", "gyrZ", "roll", "pitch", "yaw"), 0.0)
        self.latest = {}                # report type -> (time received, decoded message)

    def store(self, msg):
        kind = msg["type"]
        if kind == "accel":
            self.imu.update(accX=msg["x"], accY=msg["y"], accZ=msg["z"])
        elif kind == "gyro":            # rad/s on the bus, deg/s in the GUI
            self.imu.update(zip(("gyrX", "gyrY", "gyrZ"), (math.degrees(msg[k]) for k in "xyz")))
        elif kind == "quat":
            self.imu.update(zip(("roll", "pitch", "yaw"), quat_to_euler(*(msg[k] for k in "xyzw")) or ()))
        self.latest[kind] = (time.monotonic(), msg)

    def fresh(self, kind):
        stamp, msg = self.latest.get(kind, (0.0, None))
        return msg if msg and time.monotonic() - stamp < MAX_AGE_S.get(kind, STALE_S) else None

    def online(self):
        return any(self.fresh(kind) for kind in ("accel", "gyro", "quat", "bend", "servo", "heartbeat"))

    def problem(self):
        """Why the servo can't be commanded, or None."""
        heartbeat = self.fresh("heartbeat")
        if heartbeat is None:
            return "no heartbeat"
        if heartbeat["version"] != fish_control.VERSION:
            return f"firmware V0.{heartbeat['version']}, servo control needs V0.{fish_control.VERSION}"
        return None

    def telemetry(self):
        imu_ok = any(self.fresh(kind) for kind in ("accel", "gyro", "quat"))
        bend, env, servo = self.fresh("bend"), self.fresh("environment"), self.fresh("servo")
        detail = "online" if imu_ok else "online, but no IMU readings"
        heartbeat = self.fresh("heartbeat")
        if heartbeat and self.problem():
            detail += f" ({self.problem()})"
        if servo:
            flags = servo["flags"]      # same meaning as in fish_control.show()
            servo = {"state": "released" if not flags & 8 else "moving" if flags & 4 else "holding",
                     "target_us": servo["target_us"], "output_us": servo["output_us"] if flags & 8 else None,
                     "fault": bool(flags & 64)}
        return {
            "detail": detail, "imu": imu_ok, **self.imu,
            "bend": {"raw": bend["raw"], "neutral": bend["neutral"], "zeroed": bend["zeroed"] == 1} if bend else None,
            "temperature": env["temperature_c"] if env else None,
            "humidity": env["humidity_rh"] if env else None,
            "servo": servo,
        }


class CanImu:
    def __init__(self, open_bus=open_socketcan, net_dir=NET_DIR, state_file=BUS_STATE_FILE):
        self.open_bus = open_bus
        self.if_dir = os.path.join(net_dir, CHANNEL)
        self.state_file = state_file
        self.nodes = nodes_from_env()
        self.pcbs = {node: Pcb(node) for node in self.nodes}
        self.unlisted = set()           # nodes heard that aren't in CAN_NODES
        self.lock = threading.Lock()
        self.bus = None
        self.on_report = None           # can_servo.py's callback(node, msg)
        self.last_error = None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        if can is None:
            print("python-can not installed: the Fish Lite PCBs won't be read (re-run setup.sh).")
            return
        while True:
            if os.path.isdir(self.if_dir):
                try:
                    with self.open_bus() as bus:
                        print(f"Listening for Fish Lite PCBs {self.nodes} on {CHANNEL}.")
                        self.bus = bus
                        while True:
                            msg = bus.recv(timeout=1.0)
                            if msg is not None:
                                self._handle(msg)
                except Exception as e:      # e.g. can0 went down while can-up.sh tries bitrates
                    if str(e) != self.last_error:
                        self.last_error = str(e)
                        print(f"CAN read stopped, retrying every {RETRY_S:.0f}s: {e}")
                finally:
                    self.bus = None
            time.sleep(RETRY_S)

    def _handle(self, frame):
        msg = decode(frame)
        if msg is None:
            return
        node = msg["node"]
        pcb = self.pcbs.get(node)
        if pcb is None:
            if node not in self.unlisted:
                self.unlisted = self.unlisted | {node}      # new set: the hardware loop may be reading the old one
                print(f"Also hearing node {node}. To show it, add it to CAN_NODES in /etc/default/bass-can.")
            return
        with self.lock:
            first = not pcb.latest
            pcb.store(msg)
        if first:
            print(f"Fish Lite PCB online: node {node}.")
        if self.on_report:
            self.on_report(node, msg)

    def send(self, can_id, payload):
        bus = self.bus
        if bus is None:
            raise RuntimeError("CAN is not running")
        bus.send(can.Message(arbitration_id=can_id, data=payload, is_extended_id=False), timeout=0.05)

    def problem(self, node):
        with self.lock:
            return self.pcbs[node].problem()

    def online(self, node):
        with self.lock:
            return self.pcbs[node].online()

    def heard(self, node):
        """True if the PCB has been there at any time since the app started."""
        return bool(self.pcbs[node].latest)

    def _why_no_data(self):
        """(status, what to check) for a PCB that isn't sending anything."""
        if can is None:
            return "offline", "python-can not installed, re-run setup.sh"
        try:
            with open(self.state_file) as f:
                state = f.read().strip()
        except OSError:
            state = "can0 is not started"
        if not os.path.isdir(self.if_dir):
            return "offline", f"CAN converter not found ({state})"
        # A PCB programmed with another number shows up here
        others = "".join(f", but hearing node {n}" for n in sorted(self.unlisted))
        return "no data", f"nothing received ({state}){others}"

    def update(self, telemetry):
        with self.lock:
            rows = [{"node": pcb.node, "status": "ok" if pcb.online() else None, **pcb.telemetry()}
                    for pcb in self.pcbs.values()]
        if any(row["status"] is None for row in rows):
            status, detail = self._why_no_data()
            for row in rows:
                if row["status"] is None:
                    row.update(status=status, detail=detail)
        # Replaced in one go so the web thread never sees half an update
        telemetry["pcbs"] = rows
