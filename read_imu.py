#!/usr/bin/env python3
"""Read and print Fish Lite V0.5 IMU telemetry over CAN. No commands sent.

Works on Linux (SocketCAN) and Windows/macOS (USB-CAN adapters) via python-can:
    pip install python-can

Examples:
    python3 read_imu.py                                   # Linux, SocketCAN can0
    python read_imu.py -i pcan -c PCAN_USBBUS1 -b 1000000 # PEAK PCAN-USB
    python read_imu.py -i kvaser -c 0 -b 1000000          # Kvaser
    python read_imu.py -i gs_usb -c 0 -b 1000000          # CANable/candleLight (gs_usb fw)
    python read_imu.py -i slcan -c COM5 -b 1000000        # slcan serial adapter
"""
import argparse
import struct

import can

ACCEL, GYRO, QUAT = 0x200, 0x300, 0x400

# CAN base ID: (label, payload format, scale, decimal places)
REPORTS = {
    ACCEL: ("ACCEL [m/s^2] XYZ", ">hhh", 100, 2),
    GYRO: ("GYRO  [rad/s] XYZ", ">hhh", 1000, 3),
    QUAT: ("QUAT         XYZW", ">hhhh", 16384, 5),
}


def parse(msg):
    """Returns (node, report base ID, values in real units), or None if it isn't an IMU report."""
    # Ignore other telemetry, extended IDs, RTR and error frames.
    if msg.is_extended_id or msg.is_remote_frame or msg.is_error_frame:
        return None

    node = msg.arbitration_id & 0x0F
    base = msg.arbitration_id - node
    if node == 0 or base not in REPORTS:
        return None

    _, fmt, scale, _ = REPORTS[base]
    if msg.dlc != struct.calcsize(fmt):
        return None
    return node, base, [count / scale for count in struct.unpack(fmt, msg.data)]


def decode(msg):
    """Returns one printable line, or None if it isn't an IMU report."""
    report = parse(msg)
    if report is None:
        return None
    node, base, values = report
    label, _, _, decimals = REPORTS[base]
    text = "  ".join(f"{v:+.{decimals}f}" for v in values)
    return f"Node {node:2d} | {label} | {text}"


def parse_args():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("-i", "--interface", default="socketcan",
                   help="python-can interface: socketcan, pcan, kvaser, gs_usb, slcan, ... "
                        "(default: socketcan)")
    p.add_argument("-c", "--channel", default="can0",
                   help="channel, e.g. can0, PCAN_USBBUS1, 0, COM5 (default: can0)")
    p.add_argument("-b", "--bitrate", type=int, default=None,
                   help="bus bitrate in bit/s. Required for most USB adapters; "
                        "ignored by socketcan (set it with `ip link` instead)")
    return p.parse_args()


def main():
    args = parse_args()
    bus_kwargs = {"interface": args.interface, "channel": args.channel}
    if args.bitrate is not None and args.interface != "socketcan":
        bus_kwargs["bitrate"] = args.bitrate

    with can.Bus(**bus_kwargs) as bus:
        print(f"Listening for IMU data on {args.interface}:{args.channel}. Ctrl+C to stop.",
              flush=True)
        try:
            while True:
                msg = bus.recv(timeout=1.0)
                if msg is None:
                    continue
                line = decode(msg)
                if line is not None:
                    print(line, flush=True)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
