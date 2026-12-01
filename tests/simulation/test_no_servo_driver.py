"""Checks that the app keeps reading sensors while the servo driver (PCA9685) is missing,
and picks the driver up once it appears.

Before the fix, a missing PCA9685 made the hardware loop retry forever without ever reaching the
sensor code, so the ultrasonic panel stayed "offline" even though the sensor worked.

Run:  python tests/simulation/test_no_servo_driver.py
"""
import os, sys, time, types, threading

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get("BASS_DIR", os.path.abspath(os.path.join(HERE, "..", ".."))))

from bmi270_config import BMI270_CONFIG

failures = []
def check(name, cond, detail=""):
    sys.__stdout__.write(("PASS " if cond else "FAIL ") + name + (f"  ({detail})" if detail else "") + "\n")
    if not cond:
        failures.append(name)
def section(t): sys.__stdout__.write("\n--- " + t + "\n")


# ---------------- simulated I2C chips ----------------
class FakeBMI270:
    def __init__(self):
        self.reset(); self.reads = 0
    def reset(self):
        self.regs = bytearray(256); self.regs[0] = 0x24; self.regs[0x7C] = 0x03
        self.cfg = bytearray(len(BMI270_CONFIG)); self.status = 0; self.ptr = 0
    def write(self, data):
        reg, payload = data[0], bytes(data[1:]); self.ptr = reg
        if not payload: return
        if reg == 0x7E and payload == b"\xB6": self.reset()
        elif reg == 0x5E:
            w = (self.regs[0x5B] & 0x0F) | (self.regs[0x5C] << 4)
            self.cfg[w * 2: w * 2 + len(payload)] = payload
        elif reg == 0x59 and payload[0] == 1:
            self.status = 1 if bytes(self.cfg) == BMI270_CONFIG else 2
        else:
            for i, b in enumerate(payload): self.regs[reg + i] = b
    def read(self, n):
        if self.ptr == 0x21: return bytes([self.status])
        if self.ptr == 0x0C:
            self.reads += 1
            return b"".join(int(v).to_bytes(2, "little", signed=True) for v in (0, 0, 4096, 0, 0, 0))[:n]
        if self.ptr == 0x22: return (0).to_bytes(2, "little")[:n]
        return bytes(self.regs[self.ptr:self.ptr + n])

class FakeADS1115:
    def __init__(self, volts): self.volts = volts; self.config = 0x8583; self.conv = 0; self.ptr = 0
    def write(self, data):
        self.ptr = data[0]
        if len(data) == 3 and data[0] == 1:
            self.config = (data[1] << 8) | data[2]
            if self.config & 0x8000:
                fsr = {0: 6.144, 1: 4.096, 2: 2.048}.get((self.config >> 9) & 7, 0.256)
                self.conv = int(self.volts[((self.config >> 12) & 7) - 4] / fsr * 32768)
    def read(self, n):
        val = (self.config | 0x8000) if self.ptr == 1 else (self.conv & 0xFFFF)
        return val.to_bytes(2, "big")[:n]

class FakeBus:
    def __init__(self): self.devices = {}; self.lock = threading.Lock()
    def try_lock(self): return self.lock.acquire(False)
    def unlock(self): self.lock.release()
    def scan(self): return sorted(self.devices)
    def _dev(self, a):
        if a not in self.devices: raise OSError(121, "Remote I/O error")
        return self.devices[a]
    def writeto(self, a, buf, *, start=0, end=None):
        d = self._dev(a); data = bytes(buf[start:end])
        if data: d.write(data)
    def readfrom_into(self, a, buf, *, start=0, end=None):
        end = len(buf) if end is None else end; buf[start:end] = self._dev(a).read(end - start)
    def writeto_then_readfrom(self, a, o, i, *, out_start=0, out_end=None, in_start=0, in_end=None):
        self.writeto(a, o, start=out_start, end=out_end); self.readfrom_into(a, i, start=in_start, end=in_end)

BUS = FakeBus()
BUS.devices[0x48] = FakeADS1115([1.0, 0.5, 0, 0])   # 1.0 V -> 309, far from the app's default 512
BMI = FakeBMI270()
BUS.devices[0x68] = BMI


# ---------------- simulated SEN0598 on the serial port ----------------
class FakeSEN0598Port:
    def __init__(self): self.pending = []; self.lock = threading.Lock(); self.distance_mm = 1234
    def write(self, data):
        h, l = (self.distance_mm >> 8) & 0xFF, self.distance_mm & 0xFF
        with self.lock: self.pending.append(bytes([0xFF, h, l, (0xFF + h + l) & 0xFF]))
    @property
    def in_waiting(self):
        with self.lock: return sum(len(p) for p in self.pending)
    def read(self, n):
        with self.lock: out = b"".join(self.pending); self.pending = []; return out[:n]
    def close(self): pass

PORT = FakeSEN0598Port()
serial_mod = types.ModuleType("serial")
serial_mod.Serial = lambda port, baud, timeout=None: PORT
serial_mod.SerialException = OSError


# ---------------- PCA9685 that is missing until PCA_PRESENT is set ----------------
PCA_PRESENT = [False]
pca_mod = types.ModuleType("adafruit_pca9685")
class PCA9685:
    def __init__(self, i2c):
        if not PCA_PRESENT[0]:
            raise ValueError("No I2C device at address: 0x40")
        self.channels = [types.SimpleNamespace(duty_cycle=0) for _ in range(16)]
        self.frequency = 0
pca_mod.PCA9685 = PCA9685

motor_pkg = types.ModuleType("adafruit_motor"); servo_mod = types.ModuleType("adafruit_motor.servo")
SERVOS = []
class Servo:
    def __init__(self, ch, min_pulse=750, max_pulse=2250): self.angle = None; SERVOS.append(self)
servo_mod.Servo = Servo; motor_pkg.servo = servo_mod
ina_mod = types.ModuleType("adafruit_ina219")
class INA219:
    def __init__(self, i2c, addr=0x40): raise ValueError("No I2C device at address")
ina_mod.INA219 = INA219
board = types.ModuleType("board"); board.SCL, board.SDA = "SCL", "SDA"
busio = types.ModuleType("busio"); busio.I2C = lambda scl, sda: BUS
sys.modules.update({"board": board, "busio": busio, "adafruit_pca9685": pca_mod, "serial": serial_mod,
                    "adafruit_motor": motor_pkg, "adafruit_motor.servo": servo_mod, "adafruit_ina219": ina_mod})


class Capture:
    def __init__(self): self.lines = []; self.lock = threading.Lock()
    def write(self, s):
        with self.lock:
            self.lines.append(s); sys.__stdout__.write(("    | " + s) if s.strip() else s)
        return len(s)
    def flush(self): sys.__stdout__.flush()
    def getvalue(self):
        with self.lock: return "".join(self.lines)
log = Capture(); sys.stdout = log

import my_app
client = my_app.app.test_client()
def telem(): return client.get("/api/telemetry").get_json()


section("1) servo driver missing at startup")
time.sleep(1.0)
t = telem()
check("servo driver reported missing", "Servo driver not ready" in log.getvalue())
check("ultrasonic still read (status ok, 1234 mm)", t["sonar"] == {"distance_mm": 1234, "status": "ok"}, t["sonar"])
check("IMU still read (accZ 9.81)", abs(t["imu1"]["accZ"] - 9.80665) < 1e-3, round(t["imu1"]["accZ"], 3))
check("flex sensor still read (~309)", abs(t["bend"]["sensor1"] - 309) <= 1, t["bend"]["sensor1"])

section("2) loop keeps its normal speed, driver retried every 5 s (not every pass)")
r0, n0 = BMI.reads, log.getvalue().count("Servo driver not ready")
time.sleep(6.0)
rate = (BMI.reads - r0) / 6.0
retries = log.getvalue().count("Servo driver not ready") - n0
check("sensor loop >= 30 Hz without the servo driver", rate >= 30, f"{rate:.0f} Hz")
check("driver retried 1-2 times in 6 s", 1 <= retries <= 2, f"{retries} retries")
PORT.distance_mm = 800
time.sleep(0.5)
check("ultrasonic keeps updating (800 mm)", telem()["sonar"]["distance_mm"] == 800, telem()["sonar"])

section("3) web commands while the driver is missing")
r = client.post("/api/command", json={"command": "TOGGLE_POWER", "target": "S1", "state": "ON"})
check("TOGGLE_POWER answers without error", r.status_code == 200, r.status_code)
r = client.post("/api/command", json={"command": "CENTER_ALL"})
check("CENTER_ALL answers without error", r.status_code == 200, r.status_code)
check("telemetry still served", telem() is not None)

section("4) servo driver plugged in later")
PCA_PRESENT[0] = True
time.sleep(5.6)
check("servo driver comes online by itself", "Servo driver online." in log.getvalue())
client.post("/api/command", json={"command": "TOGGLE_POWER", "target": "S1", "state": "ON"})
a1 = telem()["servos"]["servo1_pos"]; time.sleep(0.3); a2 = telem()["servos"]["servo1_pos"]
check("S1 moves once the driver is online", a1 != a2, f"{a1:.1f} -> {a2:.1f}")
check("servo angle is sent to the driver", SERVOS and SERVOS[0].angle is not None, SERVOS[0].angle if SERVOS else None)
check("ultrasonic still updating", telem()["sonar"]["status"] == "ok")

sys.__stdout__.write("\nRESULT: " + ("ALL PASSED" if not failures else f"{len(failures)} FAILED: {failures}") + "\n")
sys.__stdout__.flush()
os._exit(1 if failures else 0)
