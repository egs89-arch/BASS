"""End-to-end check of my_app.py + sensors.py (IMU, flex sensors, battery, servo loop) with simulated I2C chips.

Run:  python tests/simulation/test_app_sensors.py

Real code under test: my_app.py, sensors.py, bmi270_config.py, and the real
adafruit_ads1x15 + adafruit_bus_device libraries. Faked: the I2C bus (busio/board),
plus PCA9685 / servo / INA219 objects (my_app.py's existing hardware, not changed here).
"""
import os, sys, time, types, threading, math, io, contextlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get("BASS_DIR", os.path.abspath(os.path.join(HERE, "..", ".."))))

from bmi270_config import BMI270_CONFIG

failures = []
def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  ({detail})" if detail else ""))
    if not cond:
        failures.append(name)


# ---------------- simulated chips ----------------
class FakeBMI270:
    def __init__(self):
        self.reset()
        self.acc = (0, 0, 4096)          # raw: 1 g on Z
        self.gyr = (164, -328, 0)        # raw: 10, -20, 0 dps
        self.temp_raw = 512              # 24.0 C
        self.fail = False
        self.burst_with_aps = False
        self.reads = 0

    def reset(self):
        self.regs = bytearray(256)
        self.regs[0x00] = 0x24
        self.regs[0x7C] = 0x03           # advanced power save on after reset
        self.cfg = bytearray(len(BMI270_CONFIG))
        self.status = 0x00
        self.ptr = 0

    def write(self, data):
        if self.fail:
            raise OSError(121, "Remote I/O error")
        reg, payload = data[0], bytes(data[1:])
        self.ptr = reg
        if not payload:
            return
        if reg == 0x7E and payload == b"\xB6":
            self.reset()
        elif reg == 0x5E:
            if self.regs[0x7C] & 0x01:
                self.burst_with_aps = True
            word = (self.regs[0x5B] & 0x0F) | (self.regs[0x5C] << 4)
            self.cfg[word * 2: word * 2 + len(payload)] = payload
        elif reg == 0x59:
            self.regs[0x59] = payload[0]
            if payload[0] == 0x01:
                self.status = 0x01 if bytes(self.cfg) == BMI270_CONFIG else 0x02
        else:
            for i, b in enumerate(payload):
                self.regs[reg + i] = b

    def read(self, n):
        if self.fail:
            raise OSError(121, "Remote I/O error")
        if self.ptr == 0x21:
            return bytes([self.status])
        if self.ptr == 0x0C:
            self.reads += 1
            return b"".join(int(v).to_bytes(2, "little", signed=True) for v in self.acc + self.gyr)[:n]
        if self.ptr == 0x22:
            return self.temp_raw.to_bytes(2, "little", signed=True)[:n]
        return bytes(self.regs[self.ptr:self.ptr + n])


class FakeADS1115:
    FSR = {0: 6.144, 1: 4.096, 2: 2.048, 3: 1.024, 4: 0.512, 5: 0.256, 6: 0.256, 7: 0.256}

    def __init__(self, volts):
        self.volts = volts               # A0..A3 input voltages
        self.config = 0x8583
        self.conv = 0
        self.ptr = 0
        self.rate_bits = None

    def write(self, data):
        self.ptr = data[0]
        if len(data) == 3 and data[0] == 0x01:
            self.config = (data[1] << 8) | data[2]
            self.rate_bits = self.config & 0x00E0
            if self.config & 0x8000:     # start single-shot conversion
                mux = (self.config >> 12) & 0x7
                fsr = self.FSR[(self.config >> 9) & 0x7]
                v = self.volts[mux - 4]
                self.conv = max(-32768, min(32767, int(v / fsr * 32768)))

    def read(self, n):
        if self.ptr == 0x01:
            val = self.config | 0x8000   # OS=1: conversion done
        else:
            val = self.conv & 0xFFFF
        return val.to_bytes(2, "big")[:n]


class FakeBus:
    def __init__(self):
        self.devices = {}
        self.lock = threading.Lock()

    def try_lock(self):
        return self.lock.acquire(False)

    def unlock(self):
        self.lock.release()

    def scan(self):
        return sorted(self.devices)

    def _dev(self, addr):
        if addr not in self.devices:
            raise OSError(121, "Remote I/O error")
        return self.devices[addr]

    def writeto(self, addr, buf, *, start=0, end=None):
        dev = self._dev(addr)
        data = bytes(buf[start:end])
        if data:
            dev.write(data)

    def readfrom_into(self, addr, buf, *, start=0, end=None):
        end = len(buf) if end is None else end
        buf[start:end] = self._dev(addr).read(end - start)

    def writeto_then_readfrom(self, addr, out_buf, in_buf, *, out_start=0, out_end=None, in_start=0, in_end=None):
        self.writeto(addr, out_buf, start=out_start, end=out_end)
        self.readfrom_into(addr, in_buf, start=in_start, end=in_end)


BUS = FakeBus()
ADS = FakeADS1115([1.65, 0.50, 0.0, 0.0])
BUS.devices[0x48] = ADS
BMI = FakeBMI270()                       # not on the bus yet: tests the retry path


# ---------------- fake modules for my_app.py's existing hardware ----------------
board = types.ModuleType("board"); board.SCL, board.SDA = "SCL", "SDA"
busio = types.ModuleType("busio"); busio.I2C = lambda scl, sda: BUS

pca_mod = types.ModuleType("adafruit_pca9685")
class PCA9685:
    def __init__(self, i2c):
        self.channels = [types.SimpleNamespace(duty_cycle=0) for _ in range(16)]
        self.frequency = 0
pca_mod.PCA9685 = PCA9685

motor_pkg = types.ModuleType("adafruit_motor")
servo_mod = types.ModuleType("adafruit_motor.servo")
class Servo:
    def __init__(self, channel, min_pulse=750, max_pulse=2250):
        self.angle = None
servo_mod.Servo = Servo
motor_pkg.servo = servo_mod

ina_mod = types.ModuleType("adafruit_ina219")
class INA219:
    def __init__(self, i2c, addr=0x40):
        if addr != 0x43:
            raise ValueError("No I2C device at address")
        self.bus_voltage = 3.7
ina_mod.INA219 = INA219

sys.modules.update({
    "board": board, "busio": busio, "adafruit_pca9685": pca_mod,
    "adafruit_motor": motor_pkg, "adafruit_motor.servo": servo_mod, "adafruit_ina219": ina_mod,
})


# ---------------- run ----------------
# Capture everything my_app/sensors print (from any thread) for the log checks below
class Capture:
    def __init__(self):
        self.lines = []
        self.lock = threading.Lock()
    def write(self, s):
        with self.lock:
            self.lines.append(s)
            sys.__stdout__.write(("    | " + s) if s.strip() else s)
        return len(s)
    def flush(self):
        sys.__stdout__.flush()
    def getvalue(self):
        with self.lock:
            return "".join(self.lines)
log = Capture()
sys.stdout = log

def check(name, cond, detail=""):
    sys.__stdout__.write(("PASS " if cond else "FAIL ") + name + (f"  ({detail})" if detail else "") + "\n")
    if not cond:
        failures.append(name)

import my_app
client = my_app.app.test_client()
def telem():
    return client.get("/api/telemetry").get_json()

sys.__stdout__.write("\n--- 1) ADS1115 present, BMI270 missing at boot\n")
time.sleep(1.0)
t = telem()
check("flex 1 at 1.65 V reads ~511", abs(t["bend"]["sensor1"] - 511) <= 1, t["bend"]["sensor1"])
check("flex 2 at 0.50 V reads ~155", abs(t["bend"]["sensor2"] - 155) <= 1, t["bend"]["sensor2"])
check("ADS1115 configured for 860 samples/s", ADS.rate_bits == 0x00E0, hex(ADS.rate_bits or 0))
check("IMU values untouched while BMI270 missing", t["imu1"]["accZ"] == 0.0)
check("battery still read (0x43, 3.7 V -> 50%)", t["battery"]["percent"] == "50", t["battery"])
check("'BMI270 not ready' logged", "BMI270 not ready" in log.getvalue())

sys.__stdout__.write("\n--- 2) BMI270 plugged in; should come online within the 5 s retry\n")
BUS.devices[0x68] = BMI
time.sleep(5.5)
t = telem()
check("BMI270 came online", "BMI270 IMU online." in log.getvalue())
check("config blob uploaded intact (chip status = init OK)", BMI.status == 0x01)
check("no burst writes while advanced power save was on", not BMI.burst_with_aps)
check("chip ends with PWR_CTRL=0x0E, ACC_RANGE=0x02, GYR_RANGE=0x00",
      (BMI.regs[0x7D], BMI.regs[0x41], BMI.regs[0x43]) == (0x0E, 0x02, 0x00))
check("accZ = 9.81 m/s^2 for 1 g", abs(t["imu1"]["accZ"] - 9.80665) < 1e-3, round(t["imu1"]["accZ"], 3))
check("gyro = (10, -20, 0) dps", [round(t["imu1"][k], 1) for k in ("gyrX", "gyrY", "gyrZ")] == [10.0, -20.0, 0.0])
check("temp = 24.0 C", abs(t["imu1"]["temp"] - 24.0) < 1e-6, t["imu1"]["temp"])
check("level -> roll 0, pitch 0", abs(t["imu1"]["roll"]) < 1e-6 and abs(t["imu1"]["pitch"]) < 1e-6)
check("all keys the page reads are still present", set(t["imu1"]) == set(my_app.telemetry_data["imu1"]) and "magX" in t["imu1"])

BMI.acc = (0, 2896, 2896)                # tilted 45 deg about X
time.sleep(0.3)
t = telem()
check("tilt 45 deg -> roll 45", abs(t["imu1"]["roll"] - 45.0) < 0.1, round(t["imu1"]["roll"], 2))

sys.__stdout__.write("\n--- 3) servo loop still runs with sensors in it\n")
r0 = BMI.reads; time.sleep(2.0); rate = (BMI.reads - r0) / 2.0
check("loop rate >= 30 Hz (was 50 Hz sleep-limited)", rate >= 30, f"{rate:.0f} Hz")
client.post("/api/command", json={"command": "TOGGLE_POWER", "target": "S1", "state": "ON"})
a1 = telem()["servos"]["servo1_pos"]; time.sleep(0.25); a2 = telem()["servos"]["servo1_pos"]
check("S1 angle moves once enabled", a1 != a2, f"{a1:.1f} -> {a2:.1f}")

sys.__stdout__.write("\n--- 4) BMI270 wire comes loose, then reconnects\n")
BMI.fail = True
time.sleep(0.5)
check("read failure logged and handled", "BMI270 read failed, will reconnect" in log.getvalue())
check("flex still updating during IMU fault", telem()["bend"]["sensor1"] in (510, 511, 512))
BMI.fail = False
time.sleep(5.5)
check("BMI270 reconnected", log.getvalue().count("BMI270 IMU online.") == 2)

sys.__stdout__.write("\n--- 5) wrong chip at 0x68 is rejected, not trusted\n")
from sensors import BMI270
other = FakeBMI270(); other.regs[0x00] = 0x26     # e.g. a BMI260
other.reset = lambda: None
bus2 = FakeBus(); bus2.devices[0x68] = other
try:
    BMI270(bus2); check("non-BMI270 rejected", False)
except RuntimeError as e:
    check("non-BMI270 rejected", "not a BMI270" in str(e), e)

sys.__stdout__.write("\n--- 6) pre-flight panel: system check, system buttons, logs\n")
import json, socket, subprocess
AUTH = {"X-API-Token": my_app.TOKEN}

# Fake subprocess for my_app only: record every command, and pick return codes per command
calls, popens, rcs = [], [], {}
def fake_run(args, **kw):
    calls.append(list(args))
    return types.SimpleNamespace(returncode=rcs.get(tuple(args), 0), stdout="fake output", stderr="")
my_app.subprocess = types.SimpleNamespace(run=fake_run, Popen=lambda args, **kw: popens.append(list(args)),
                                          TimeoutExpired=subprocess.TimeoutExpired)
class FakeResp(io.BytesIO):
    def __enter__(self): return self
    def __exit__(self, *a): self.close()
real_urlopen = my_app.urlopen
my_app.urlopen = lambda url, timeout=None: FakeResp(json.dumps({"ready": True}).encode())

def preflight():
    r = client.get("/api/preflight", headers=AUTH)
    j = r.get_json()
    return j, {c["id"]: c for c in j["checks"]}

check("preflight needs the token", client.get("/api/preflight").status_code == 401)
j, c = preflight()
check("preflight lists all 10 checks",
      set(c) == {"servo", "battery", "imu", "flex", "sonar", "can1", "can2", "camera_service", "camera_stream", "disk"}, sorted(c))
check("servo, battery, IMU, flex all OK with every fake chip present",
      all(c[k]["ok"] for k in ("servo", "battery", "imu", "flex")), {k: c[k]["detail"] for k in c})
check("battery detail shows 3.70 V", "3.70 V" in c["battery"]["detail"], c["battery"]["detail"])
check("camera service + stream OK when systemctl and MediaMTX say so",
      c["camera_service"]["ok"] and c["camera_stream"]["ok"])
check("only the servo driver is required", [k for k in c if c[k]["required"]] == ["servo"])
check("no sonar on the PC -> WARN, but still ready", not c["sonar"]["ok"] and j["ready"], c["sonar"]["detail"])
check("disk check reports free space", "GB free" in c["disk"]["detail"], c["disk"]["detail"])

rcs[("systemctl", "is-active", "mediamtx")] = 3
check("mediamtx inactive -> camera service not OK", not preflight()[1]["camera_service"]["ok"])
rcs.clear()

# Real urlopen against a port that accepts the connection but never answers: must time out, not hang
silent = socket.socket(); silent.bind(("127.0.0.1", 0)); silent.listen(1)
my_app.urlopen = real_urlopen
my_app.MEDIAMTX_API = f"http://127.0.0.1:{silent.getsockname()[1]}/v3/paths/get/cam"
t0 = time.time(); c = preflight()[1]; dt = time.time() - t0
check("MediaMTX hung -> stream not OK, check still returns in < 2.5 s",
      not c["camera_stream"]["ok"] and dt < 2.5, f"{dt:.2f} s, {c['camera_stream']['detail']}")
silent.close()

BMI.fail = True
time.sleep(0.5)
check("BMI270 wire loose -> IMU check not OK", not preflight()[1]["imu"]["ok"])
BMI.fail = False

check("reboot needs the token", client.post("/api/system/reboot").status_code == 401)
my_app.servo_params["S1"]["enabled"] = True
calls.clear(); popens.clear()
r = client.post("/api/system/reboot", headers=AUTH)
check("reboot accepted", r.status_code == 200 and r.get_json()["ok"], r.get_json())
check("reboot: sudo permission checked first", calls[0] == ["sudo", "-n", "-l", "systemctl", "reboot"], calls)
check("reboot: recording stopped first", ["sudo", "-n", "systemctl", "stop", "cam-record"] in calls, calls)
check("reboot: servos disabled and centered",
      not any(p["enabled"] for p in my_app.servo_params.values()) and my_app.servo_0.angle == 90,
      my_app.servo_0.angle)
check("reboot command not run before the reply", popens == [])
time.sleep(1.0)
check("reboot command runs after the reply", popens == [["sudo", "-n", "systemctl", "reboot"]], popens)

calls.clear(); popens.clear()
rcs[("sudo", "-n", "-l", "systemctl", "poweroff")] = 1
r = client.post("/api/system/shutdown", headers=AUTH)
time.sleep(1.0)
check("shutdown refused by sudo -> 500 with a hint, nothing run",
      r.status_code == 500 and "setup.sh" in r.get_json()["output"] and popens == [], r.get_json())
rcs.clear()

calls.clear()
r = client.post("/api/system/restart-camera", headers=AUTH)
check("restart camera runs right away", r.status_code == 200 and calls == [["sudo", "-n", "systemctl", "restart", "mediamtx"]], calls)
check("unknown system action -> 404", client.post("/api/system/rm-rf", headers=AUTH).status_code == 404)

calls.clear()
r = client.get("/api/logs/bass", headers=AUTH)
check("bass log read with journalctl",
      r.get_json()["log"] == "fake output" and calls == [["sudo", "-n", "journalctl", "-u", "bass", "-n", "80", "--no-pager"]], calls)
check("logs of other units -> 404", client.get("/api/logs/sshd", headers=AUTH).status_code == 404)

rcs[("sudo", "-n", "systemctl", "start", "cam-record")] = 1
r = client.post("/api/record/start", headers=AUTH)
check("failed record start now reports 500 (was always ok)", r.status_code == 500 and not r.get_json()["ok"])
rcs.clear()

page = client.get("/").get_data(as_text=True)
check("page has the pre-flight panel, 5 steps and STOP",
      'id="preflight"' in page and all(f'id="pf{i}"' in page for i in range(1, 6)) and "STOP (Safe)" in page)

# Servo driver missing -> not ready (last: the servo loop stays down after this)
pca_mod.PCA9685 = lambda i2c: (_ for _ in ()).throw(ValueError("No I2C device at address 0x40"))
my_app.servo_0 = None
time.sleep(0.3)
j, c = preflight()
check("no servo driver -> FAIL and not ready", not c["servo"]["ok"] and not j["ready"], c["servo"]["detail"])

sys.__stdout__.write("\nRESULT: " + ("ALL PASSED" if not failures else f"{len(failures)} FAILED: {failures}") + "\n")
sys.__stdout__.flush()
os._exit(1 if failures else 0)
