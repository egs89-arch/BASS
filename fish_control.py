#!/usr/bin/env python3
"""Fish Lite V0.5 + SHT40 interactive controller. Linux SocketCAN, no pip packages."""
import argparse
import json
import math
import secrets
import socket
import struct
import time
from contextlib import nullcontext

FRAME = struct.Struct("=IB3x8s")  # Linux classic CAN frame
VERSION = 5
MIN_US, MAX_US = 1300, 1700
COMMANDS = {"zero-bend": 1, "zero-imu": 2, "zero": 3, "center": 4,
            "enable": 5, "disable": 6, "reset": 7, "status": 8, "hold": 9}
RESULTS = ["OK", "unknown command", "busy", "not ready", "unstable bend",
           "canceled", "IMU moving", "timeout"]
# Message base: name, big-endian payload format, field names, scale.
REPORTS = {
    0x200: ("accel", ">hhh", "x y z", 100),
    0x300: ("gyro", ">hhh", "x y z", 1000),
    0x400: ("quat", ">hhhh", "x y z w", 16384),
    0x420: ("reference", ">hhhh", "x y z w", 16384),
    0x500: ("servo", ">HHB", "target_us output_us flags", 1),
    0x600: ("bend", ">HHB", "raw neutral zeroed", 1),
    0x620: ("temperature", ">h", "cpu_c", 100),  # Legacy optional CPU temperature
    0x630: ("environment", ">HH", "temp_raw humidity_raw", 1),
    0x700: ("heartbeat", ">BBH", "version flags tx_failures", 1),
    0x710: ("ack", ">BBBB", "command token result flags", 1),
}
HELP = """Commands (node IDs 1-15):
  show                       Read and display all nodes for 1.25 seconds
  watch                      Live sensor display; Ctrl+C returns here
  center 1 [2 ...]           Attach PWM and move to 1500 us (explicit motion)
  zero 1 [2 ...]             Zero both sensors while straight and still
  zero-bend 1 [2 ...]        Capture bend neutral only
  zero-imu 1 [2 ...]         Capture orientation reference only
  move 3 1:1550 [2:1450 ...] Move for 3 seconds, then HOLD last applied PWM
  hold 1 [2 ...]             Hold current applied PWM; reject new setpoints
  disable 1 [2 ...]          Explicitly remove PWM (may remove holding torque)
  status 1 [2 ...]           Request flags and show sensor/servo status
  reset 1 [2 ...]            Clear zero references
  help / quit                Show help / exit
"""


def decode(frame):
    """Keep the exact payload integers, then add decoded physical units."""
    if len(frame) != FRAME.size:
        return None
    can_id, length, payload = FRAME.unpack(frame)
    if not 0 <= can_id <= 0x7FF:  # Reject extended, RTR and error frames.
        return None
    node = can_id & 15
    spec = REPORTS.get(can_id - node)
    if not node or spec is None:
        return None
    name, fmt, fields, scale = spec
    if length != struct.calcsize(fmt):
        return None
    counts = struct.unpack(fmt, payload[:length])
    values = counts if scale == 1 else [n / scale for n in counts]
    msg = {"node": node, "type": name, "can_id": can_id,
           "wire_counts": list(counts), **dict(zip(fields.split(), values))}
    if name == "environment":
        # Sensirion SHT4x transfer functions. Retain both native words.
        msg["temperature_c"] = -45.0 + 175.0 * msg["temp_raw"] / 65535.0
        humidity = -6.0 + 125.0 * msg["humidity_raw"] / 65535.0
        msg["humidity_rh_unclamped"] = humidity
        msg["humidity_rh"] = max(0.0, min(100.0, humidity))
    return msg


def receive(bus, timeout, latest, log):
    """Read one CAN frame and retain its latest measurement and receive time."""
    bus.settimeout(max(0, timeout))
    try:
        frame = bus.recv(FRAME.size)
    except (socket.timeout, BlockingIOError):
        return None
    msg = decode(frame)
    if msg is not None:
        latest[msg["node"], msg["type"]] = (time.monotonic(), msg)
        if log is not None:
            log.write(json.dumps({"time": time.time(), **msg}) + "\n")
    return msg


def drain(bus, latest):
    """Discard queued, possibly old frames after waiting at the input prompt."""
    bus.setblocking(False)
    deadline = time.monotonic() + 0.25
    while time.monotonic() < deadline:
        try:
            bus.recv(FRAME.size)
        except BlockingIOError:
            latest.clear()
            return
    raise RuntimeError("CAN receive queue could not be cleared")


def collect(bus, latest, log, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        receive(bus, min(0.05, end - time.monotonic()), latest, log)


def fresh(latest, node, kind, max_age=0.5):
    stamp, msg = latest.get((node, kind), (0, None))
    return msg if time.monotonic() - stamp <= max_age else None


def show(latest, nodes=None):
    def vector(msg, keys, digits):
        return " / ".join(f"{msg[k]:+.{digits}f}" for k in keys) if msg else "--"

    nodes = sorted({node for node, kind in latest}) if nodes is None else nodes
    if not nodes:
        print("No segment CAN frames received.")
    for node in nodes:
        hb = fresh(latest, node, "heartbeat", 1.5)
        if not hb:
            print(f"Node {node}: no recent heartbeat (telemetry may be incomplete)")
        elif hb["version"] != VERSION:
            print(f"Node {node}: incompatible firmware version {hb['version']}")
            continue
        else:
            print(f"Node {node} | firmware V0.{hb['version']} | TX failures {hb['tx_failures']}")
        accel = fresh(latest, node, "accel")
        gyro = fresh(latest, node, "gyro")
        quat = fresh(latest, node, "quat")
        bend = fresh(latest, node, "bend")
        servo = fresh(latest, node, "servo")
        env = fresh(latest, node, "environment", 2.5)
        cpu = fresh(latest, node, "temperature", 2.5)
        print(f"  Accel XYZ (m/s^2): {vector(accel, 'xyz', 2)}")
        print(f"  Gyro  XYZ (rad/s): {vector(gyro, 'xyz', 3)}")
        print(f"  Quat XYZW:         {vector(quat, 'xyzw', 4)}")
        reference = fresh(latest, node, "reference")
        if reference and servo and servo["flags"] & 2:
            print(f"  Reference XYZW:    {vector(reference, 'xyzw', 4)}")
        if bend:
            zero = (f" | neutral {bend['neutral']} | delta {bend['raw']-bend['neutral']:+d}"
                    if bend['zeroed'] == 1 else " | not zeroed")
            print(f"  Bend ADC:          {bend['raw']} / 4095{zero}")
        else:
            print("  Bend ADC:          --")
        if servo:
            flags = servo['flags']
            mode = "DETACHED" if not flags & 8 else "ENABLED" if flags & 4 else "HOLD"
            output = f"{servo['output_us']} us" if flags & 8 else "no PWM"
            fault = " | FAULT" if flags & 64 else ""
            print(f"  Servo:             {mode} | target {servo['target_us']} us | {output}{fault}")
        else:
            print("  Servo:             --")
        if env:
            print(f"  Temperature (C):   {env['temperature_c']:.2f}")
            print(f"  Humidity (%RH):    {env['humidity_rh']:.2f}")
            print(f"  SHT40 raw T/RH:    {env['temp_raw']} / {env['humidity_raw']}")
        else:
            print("  SHT40 temp / RH:   -- (no recent environmental frame)")
        if cpu:  # Older optional firmware; never confuse die and ambient readings.
            print(f"  CPU temperature:   {cpu['cpu_c']:.2f} C")
    print(flush=True)


def send(bus, can_id, payload):
    bus.settimeout(0.05)
    if bus.send(FRAME.pack(can_id, len(payload), payload)) != FRAME.size:
        raise OSError("Short CAN write")


def system_command(bus, nodes, action, latest, log):
    """Send an addressed command and wait for each matching acknowledgement."""
    opcode = COMMANDS[action]
    token = secrets.randbelow(255) + 1
    for node in nodes:
        send(bus, 0x080 + node, bytes([opcode, token]))
    replies = {}
    # Enable is time critical: do not wait longer than the local watchdog.
    timeout = 0.5 if action == "enable" else 2.0
    end = time.monotonic() + timeout
    while len(replies) < len(nodes) and time.monotonic() < end:
        msg = receive(bus, min(0.05, end - time.monotonic()), latest, log)
        if (msg and msg["type"] == "ack" and msg["node"] in nodes
                and msg["command"] == opcode and msg["token"] == token):
            replies[msg["node"]] = msg
            if msg["result"]:
                code = msg["result"]
                reason = RESULTS[code] if code < len(RESULTS) else str(code)
                raise RuntimeError(f"{action}: node {msg['node']}: {reason}")
    missing = set(nodes) - replies.keys()
    if missing:
        raise RuntimeError(f"{action}: no ACK from {sorted(missing)}")
    return replies


def hold(bus, nodes, latest, log):
    """Try confirmed HOLD; if CAN fails, request again and rely on watchdog."""
    try:
        system_command(bus, nodes, "hold", latest, log)
    except (OSError, RuntimeError, KeyboardInterrupt):
        for node in nodes:
            try:
                send(bus, 0x080 + node, bytes([COMMANDS['hold']]))
            except OSError:
                pass
        raise RuntimeError("HOLD not confirmed. Check hardware; local watchdog should hold PWM.")


def check_nodes(bus, nodes, latest, log):
    drain(bus, latest)
    collect(bus, latest, log, 1.0)
    for node in nodes:
        hb = fresh(latest, node, "heartbeat", 1.5)
        if not hb or hb["version"] != VERSION:
            raise RuntimeError(f"Node {node}: missing or incompatible V0.5 heartbeat")


def move(bus, targets, seconds, latest, log):
    """Send individual setpoints at 20 Hz. No recentering; HOLD even on Ctrl+C."""
    if not math.isfinite(seconds) or not 0.5 <= seconds <= 60:
        raise ValueError("Duration must be 0.5-60 seconds")
    nodes = sorted(targets)
    if not nodes or any(not 1 <= n <= 15 for n in nodes):
        raise ValueError("Node IDs must be 1-15")
    if any(not MIN_US <= pulse <= MAX_US for pulse in targets.values()):
        raise ValueError(f"Pulse must be {MIN_US}-{MAX_US} us")
    check_nodes(bus, nodes, latest, log)
    try:
        hold(bus, nodes, latest, log)
        status = system_command(bus, nodes, "status", latest, log)
        for node, reply in status.items():
            if reply["flags"] & 27 != 27:  # Both zeros, attached PWM, fresh IMU
                raise RuntimeError(f"Node {node}: center and zero both sensors first")
        enabled = system_command(bus, nodes, "enable", latest, log)
        if any(reply["flags"] & 92 != 28 for reply in enabled.values()):
            raise RuntimeError("Servo did not enter enabled, fault-free state")
        start = time.monotonic()
        end = start + seconds
        next_send = next_show = start
        last_status = dict.fromkeys(nodes, start)
        confirmed = set()
        while time.monotonic() < end:
            now = time.monotonic()
            if any(now - stamp > 0.5 for stamp in last_status.values()):
                raise RuntimeError("Servo status lost; stopping setpoints")
            if now >= next_send:
                for node, pulse in targets.items():
                    send(bus, 0x100 + node, struct.pack(">H", pulse))
                next_send = now + 0.05
            msg = receive(bus, min(next_send, end) - time.monotonic(), latest, log)
            if msg and msg["node"] in nodes:
                node = msg["node"]
                if msg["type"] == "heartbeat" and msg["version"] != VERSION:
                    raise RuntimeError(f"Node {node}: incompatible firmware")
                if msg["type"] == "servo":
                    if msg["flags"] & 92 == 28:
                        last_status[node] = time.monotonic()
                        confirmed.add(node)
                    elif node in confirmed or time.monotonic() - start > 0.2:
                        raise RuntimeError(f"Node {node}: servo stopped or faulted")
            if time.monotonic() >= next_show:
                show(latest, nodes)
                next_show = time.monotonic() + 1.0
        if confirmed != set(nodes):
            raise RuntimeError("Missing enabled servo feedback")
    finally:
        hold(bus, nodes, latest, log)
    collect(bus, latest, log, 0.1)
    show(latest, nodes)
    print("Movement finished; HOLD acknowledged.")


def parse_nodes(words):
    nodes = sorted(set(map(int, words)))
    if not nodes or any(not 1 <= n <= 15 for n in nodes):
        raise ValueError("Specify one or more node IDs (1-15)")
    return nodes


def watch(bus, latest, log):
    drain(bus, latest)
    while True:
        collect(bus, latest, log, 1.0)
        show(latest)


def shell(bus, latest, log):
    print(HELP)
    while True:
        try:
            words = input("fish> ").lower().split()
            if not words:
                continue
            action, args = words[0], words[1:]
            if action in ("quit", "exit"):
                break
            if action == "help":
                print(HELP)
            elif action == "show":
                drain(bus, latest)
                collect(bus, latest, log, 1.25)
                show(latest)
            elif action == "watch":
                watch(bus, latest, log)
            elif action == "move":
                if len(args) < 2:
                    raise ValueError("Usage: move <seconds> <node:pulse> [node:pulse ...]")
                pairs = [tuple(map(int, item.split(":"))) for item in args[1:]]
                targets = dict(pairs)
                if len(targets) != len(pairs):
                    raise ValueError("Duplicate node in movement command")
                move(bus, targets, float(args[0]), latest, log)
            elif action in COMMANDS and action != "enable":
                nodes = parse_nodes(args)
                if action == "hold":
                    hold(bus, nodes, latest, log)
                elif action == "disable":
                    system_command(bus, nodes, action, latest, log)
                else:
                    check_nodes(bus, nodes, latest, log)
                    if action == "center":
                        hold(bus, nodes, latest, log)
                        try:
                            system_command(bus, nodes, action, latest, log)
                        except (OSError, RuntimeError, KeyboardInterrupt):
                            hold(bus, nodes, latest, log)
                            raise
                    else:
                        system_command(bus, nodes, action, latest, log)
                print(f"{action}: ACK from {nodes}")
                if action == "status":
                    show(latest, nodes)
            else:
                print("Unknown command. Type help.")
        except KeyboardInterrupt:
            print("\nStopped. Type quit to exit.")
        except EOFError:
            break
        except (OSError, RuntimeError, ValueError) as error:
            print(f"Error: {error}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--monitor", action="store_true", help="Read-only continuous display")
    parser.add_argument("--log", metavar="FILE", help="Append decoded and raw CAN data as JSONL")
    args = parser.parse_args()
    log_context = open(args.log, "a", buffering=1) if args.log else nullcontext(None)
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus, log_context as log:
        bus.bind((args.interface,))
        latest = {}
        print(f"Listening on {args.interface}. No servo commands sent at startup.")
        if args.monitor:
            watch(bus, latest, log)
        else:
            shell(bus, latest, log)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as error:
        raise SystemExit(f"Error: {error}")
