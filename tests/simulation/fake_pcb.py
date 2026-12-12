"""A simulated Fish Lite V0.5 PCB for python-can's virtual bus, behaving the way fish_control.py
expects. Its timing (reports at 20 Hz, 0.5 s watchdog) is an assumption, not taken from the firmware."""
import math, struct, threading, time

import can

NAMES = {1: "zero-bend", 2: "zero-imu", 3: "zero", 4: "center", 5: "enable", 6: "disable", 7: "reset", 8: "status", 9: "hold"}


class FakePcb:
    def __init__(self, node, channel, env=True):
        self.node, self.env = node, env
        self.version = 5
        self.unplugged = False      # no sending, no receiving
        self.refuse = {}            # command name -> result code
        self.ack_delay = 0.0
        self.fault = False
        self.zeroed = self.attached = self.enabled = False
        self.target = self.output = 1500
        self.raw, self.neutral = 2100, 0
        self.commands, self.setpoints = [], []      # (time, name) and (time, us)
        self.rejected = 0                           # setpoints received while not enabled
        self.last_setpoint = 0.0
        self.bus = can.Bus(interface="virtual", channel=channel)
        threading.Thread(target=self._run, daemon=True).start()

    def flags(self):
        return (3 if self.zeroed else 0) | 4 * self.enabled | 8 * self.attached | 16 | 64 * self.fault

    def names(self): return [name for _, name in self.commands]
    def clear(self): self.commands.clear(); self.setpoints.clear(); self.rejected = 0

    def _send(self, base, fmt, *values):
        self.bus.send(can.Message(arbitration_id=base + self.node, data=struct.pack(fmt, *values), is_extended_id=False))

    def _receive(self, msg):
        if msg.arbitration_id == 0x100 + self.node:
            us = struct.unpack(">H", msg.data)[0]
            self.setpoints.append((time.monotonic(), us))
            if self.enabled:
                self.target = self.output = us
                self.last_setpoint = time.monotonic()
            else:
                self.rejected += 1
        elif msg.arbitration_id == 0x080 + self.node:
            name = NAMES[msg.data[0]]
            self.commands.append((time.monotonic(), name))
            result = self.refuse.get(name, 0)
            if not result:
                if name == "center": self.attached, self.enabled, self.target, self.output = True, False, 1500, 1500
                elif name == "zero": self.zeroed, self.neutral = True, self.raw
                elif name == "enable": self.enabled, self.last_setpoint = True, time.monotonic()
                elif name == "hold": self.enabled = False
                elif name == "disable": self.enabled = self.attached = False
            if len(msg.data) == 2:
                time.sleep(self.ack_delay)
                self._send(0x710, ">BBBB", msg.data[0], msg.data[1], result, self.flags())

    def _run(self):
        count = 0
        next_report = time.monotonic()
        while True:
            msg = self.bus.recv(timeout=max(0.0, next_report - time.monotonic()))
            if msg is not None and not self.unplugged:
                self._receive(msg)
            if self.enabled and (self.fault or time.monotonic() - self.last_setpoint > 0.5):
                self.enabled = False
            if time.monotonic() < next_report:
                continue
            next_report = time.monotonic() + 0.05
            count += 1
            if self.unplugged:
                continue
            self._send(0x200, ">hhh", 0, 0, 981)
            self._send(0x300, ">hhh", 0, 0, 0)
            self._send(0x400, ">hhhh", 0, 0, 0, 16384)
            self._send(0x500, ">HHB", self.target, self.output, self.flags())
            self._send(0x600, ">HHB", self.raw, self.neutral, int(self.zeroed))
            if count % 5 == 0: self._send(0x700, ">BBH", self.version, self.flags(), 0)
            if count % 20 == 0 and self.env: self._send(0x630, ">HH", 26214, 29360)     # 25.0 C, 50.0 %
