# --- FISH LITE PCB SERVOS OVER CAN ---
# Each PCB drives one servo. The message formats, limits and safety steps are the ones in
# fish_control.py, the PCBs' own command-line tool:
#   - a servo only starts after Center and Zero, and only if the PCB confirms every step
#   - while it moves, setpoints go out at 20 Hz and stay inside 1300-1700 us
#   - if setpoints stop arriving, the PCB holds its position by itself
#   - stopping means HOLD (stay where it is). Centering is a movement, so it's a separate command
# If any PCB faults or stops reporting, all PCB servos hold.
#
# Don't send commands with fish_control.py while the web app is moving the servos.

import math
import secrets
import struct
import threading
import time

from fish_control import COMMANDS, MAX_US, MIN_US, RESULTS

CENTER_US = (MIN_US + MAX_US) // 2
SWING_US = (MAX_US - MIN_US) // 2
US_PER_DEG = 1500 / 180         # same scale as the PCA9685 servos: 750-2250 us over 180 degrees
PERIOD_S = 0.05                 # setpoint rate, 20 Hz like fish_control.move()
BLEND_S = 2.0                   # ease from the held position into the gait
STATUS_LOST_S = 0.5
DEFAULT_X_L = {1: 0.3, 2: 0.7}  # position along the body, 0 = head, 1 = tail

# Servo flag bits, as fish_control.py uses them
CENTERED_AND_ZEROED = 1 | 2 | 8     # bend zeroed, IMU zeroed, PWM on
IMU_FRESH = 16
RUN_MASK, RUN_OK = 92, 28           # PWM on, enabled, IMU fresh, no fault


class ServoError(RuntimeError):
    pass


class Run:
    """One servo that is being moved."""
    def __init__(self, start_us):
        self.start_us = start_us
        self.started = self.last_good = time.monotonic()
        self.confirmed = False
        self.fault = None


class FishServos:
    def __init__(self, reader, wave):
        """reader: can_imu.CanImu. wave(x_L, gain) -> (amplitude in degrees, -1..1 point in the stroke)."""
        self.reader = reader
        self.wave = wave
        self.settings = {n: {"x_L": DEFAULT_X_L.get(n, 1.0), "gain": 1.0} for n in reader.nodes}
        self.running = {}                   # node -> Run
        self.error = ""                     # why the servos last stopped by themselves
        self.stops = 0                      # goes up on every stop, so a start in progress gives up
        # Held while sending, so nothing can be sent to a servo after a stop has taken it out of running
        self.lock = threading.RLock()
        self.busy = threading.Lock()        # one center/zero/start at a time; stopping never waits for it
        self.acks = threading.Condition()
        self.pending = {}                   # (opcode, token) -> {node: ack}
        reader.on_report = self._on_report
        threading.Thread(target=self._stream, daemon=True).start()

    # ---------- commands (called from the web threads) ----------
    def center(self, nodes):
        with self._one_at_a_time() as ticket:
            self._check(nodes)
            self._forget(nodes)
            self._hold(nodes)
            try:
                self._command(nodes, "center", ticket)
            except ServoError:
                self._try_hold(nodes)
                raise
            self.error = ""

    def zero(self, nodes):
        with self._one_at_a_time() as ticket:
            self._check(nodes)
            if any(n in self.running for n in nodes):
                raise ServoError("stop the servos before zeroing")
            self._command(nodes, "zero", ticket)

    def start(self, nodes):
        with self._one_at_a_time() as ticket:
            nodes = [n for n in nodes if n not in self.running]
            if not nodes:
                return
            self._check(nodes)
            self._hold(nodes)
            for node, reply in self._command(nodes, "status", ticket).items():
                if reply["flags"] & CENTERED_AND_ZEROED != CENTERED_AND_ZEROED:
                    raise ServoError(f"node {node}: center and zero it first (pre-flight steps 2 and 3)")
                if not reply["flags"] & IMU_FRESH:
                    raise ServoError(f"node {node}: its IMU isn't giving readings")
            try:
                # Short timeout: the PCB stops by itself if setpoints don't follow soon
                for node, reply in self._command(nodes, "enable", ticket, timeout=0.5).items():
                    if reply["flags"] & RUN_MASK != RUN_OK:
                        raise ServoError(f"node {node}: the servo didn't switch on")
                with self.lock:
                    if ticket != self.stops:
                        raise ServoError("stopped")
                    for node in nodes:
                        self.running[node] = Run(self._held_us(node))
                    self.error = ""
            except ServoError:
                self._try_hold(nodes)
                raise

    def stop(self, nodes=None):
        """Hold where they are. Takes effect at once, even in the middle of another command."""
        nodes = self._cancel(nodes)
        targets = [n for n in nodes if self.reader.heard(n)]
        if targets:
            # A PCB that was already unplugged can't confirm, so don't wait for it
            self._hold(targets, [n for n in targets if self.reader.online(n)])

    def release(self, nodes):
        """Switch the servo signal off: no holding force, the body can move freely."""
        self._cancel(nodes)
        self._command(nodes, "disable")

    def set(self, node, x_L=None, gain=None):
        for key, value, low, high in (("x_L", x_L, 0.0, 1.0), ("gain", gain, 0.1, 5.0)):
            if value is not None:
                value = float(value)
                if not low <= value <= high:        # also refuses nan
                    raise ServoError(f"{key} must be {low}-{high}")
                self.settings[node][key] = value

    def update(self, telemetry):
        swing = {}
        for node, s in self.settings.items():
            amplitude = self.wave(s["x_L"], s["gain"])[0] * US_PER_DEG
            swing[node] = {"us": round(min(SWING_US, abs(amplitude))), "limited": abs(amplitude) > SWING_US}
        telemetry["pcb_servos"] = {"running": sorted(self.running.copy()), "error": self.error, "swing": swing}

    # ---------- helpers ----------
    class _Ticket:
        def __init__(self, owner): self.owner = owner
        def __enter__(self):
            if not self.owner.busy.acquire(blocking=False):
                raise ServoError("still busy with the last command, try again")
            return self.owner.stops
        def __exit__(self, *exc): self.owner.busy.release()

    def _one_at_a_time(self):
        return self._Ticket(self)

    def _check(self, nodes):
        for node in nodes:
            problem = self.reader.problem(node)
            if problem:
                raise ServoError(f"node {node}: {problem}")

    def _forget(self, nodes):
        with self.lock:
            for node in nodes:
                self.running.pop(node, None)

    def _cancel(self, nodes):
        with self.lock:
            self.stops += 1
            nodes = list(self.settings if nodes is None else nodes)
            self._forget(nodes)
            return nodes

    def _held_us(self, node):
        servo = self.reader.pcbs[node].latest.get("servo")
        us = servo[1]["output_us"] if servo else CENTER_US
        return us if MIN_US <= us <= MAX_US else CENTER_US

    def _send(self, can_id, payload):
        try:
            self.reader.send(can_id, payload)
        except Exception as e:
            raise ServoError(f"CAN send failed: {e}") from e

    def _command(self, nodes, action, ticket=None, timeout=2.0, wait_for=None):
        """Send a command and wait for every PCB to confirm it. Returns {node: ack}."""
        opcode, token = COMMANDS[action], secrets.randbelow(255) + 1
        wait_for = nodes if wait_for is None else wait_for
        replies = {}
        with self.acks:
            self.pending[opcode, token] = replies
        try:
            with self.lock:
                if ticket is not None and ticket != self.stops:
                    raise ServoError("stopped")
                for node in nodes:
                    self._send(0x080 + node, bytes([opcode, token]))
            with self.acks:
                self.acks.wait_for(lambda: all(n in replies for n in wait_for)
                                   or any(r["result"] for r in replies.values()), timeout)
                replies = dict(replies)
        finally:
            with self.acks:
                self.pending.pop((opcode, token), None)
        for node, reply in replies.items():
            code = reply["result"]
            if code:
                raise ServoError(f"node {node}: {action}: {RESULTS[code] if code < len(RESULTS) else code}")
        missing = [n for n in wait_for if n not in replies]
        if missing:
            raise ServoError(f"{action}: no answer from node {', '.join(map(str, missing))}")
        return replies

    def _hold(self, nodes, wait_for=None):
        try:
            self._command(nodes, "hold", wait_for=wait_for)
        except ServoError as e:
            for node in nodes:
                try:
                    self._send(0x080 + node, bytes([COMMANDS["hold"]]))
                except ServoError:
                    pass
            raise ServoError(f"HOLD not confirmed ({e}). The PCB should hold by itself; "
                             "if a servo is still moving, switch off its power") from e

    def _try_hold(self, nodes):
        try:
            self._hold(nodes)
        except ServoError as e:
            print(e)

    # ---------- called from can_imu's thread for every report ----------
    def _on_report(self, node, msg):
        if msg["type"] == "ack":
            with self.acks:
                replies = self.pending.get((msg["command"], msg["token"]))
                if replies is not None:
                    replies[node] = msg
                    self.acks.notify_all()
        elif msg["type"] == "servo":
            with self.lock:
                run = self.running.get(node)
                if run is None:
                    return
                now = time.monotonic()
                if msg["flags"] & RUN_MASK == RUN_OK:
                    run.last_good, run.confirmed = now, True
                elif run.confirmed or now - run.started > 0.2:     # 0.2 s for reports from before the start
                    run.fault = "servo fault" if msg["flags"] & 64 else "servo stopped by the PCB"

    # ---------- setpoints ----------
    def pulse(self, node, run, now):
        s = self.settings[node]
        amplitude, point = self.wave(s["x_L"], s["gain"])
        if not math.isfinite(amplitude * point):
            raise ServoError("the gait settings aren't valid")
        # Limit the size of the stroke instead of cutting its peaks off, so it stays a smooth wave
        gait = CENTER_US + max(-SWING_US, min(SWING_US, amplitude * US_PER_DEG)) * point
        blend = min(1.0, (now - run.started) / BLEND_S)
        us = run.start_us * (1 - blend) + gait * blend
        return max(MIN_US, min(MAX_US, round(us)))

    def _tick(self):
        with self.lock:
            now = time.monotonic()
            for node, run in self.running.items():
                if run.fault:
                    raise ServoError(f"node {node}: {run.fault}")
                if now - run.last_good > STATUS_LOST_S:
                    raise ServoError(f"node {node}: stopped reporting")
            for node, run in self.running.items():
                self._send(0x100 + node, struct.pack(">H", self.pulse(node, run, now)))

    def _stream(self):
        while True:
            time.sleep(PERIOD_S)
            try:
                self._tick()
            except Exception as e:
                with self.lock:
                    nodes = list(self.running)
                    self._cancel(nodes)
                    self.error = f"PCB servos stopped: {e}"
                print(self.error)
                self._try_hold(nodes)
