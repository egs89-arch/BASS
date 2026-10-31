"""End-to-end check of my_app.py + sensors.py with a simulated SEN0598 ultrasonic sensor (plus simulated I2C chips).

Run modes:  python tests/simulation/test_ultrasonic.py            -> full test with fake pyserial
            python tests/simulation/test_ultrasonic.py nopyserial -> pyserial missing: app must still run
"""
import os, sys, time, types, threading

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get("BASS_DIR", os.path.abspath(os.path.join(HERE, "..", ".."))))
MODE = sys.argv[1] if len(sys.argv) > 1 else "full"

from bmi270_config import BMI270_CONFIG

failures = []
def check(name, cond, detail=""):
    sys.__stdout__.write(("PASS " if cond else "FAIL ") + name + (f"  ({detail})" if detail else "") + "\n")
    if not cond:
        failures.append(name)


# ---------------- simulated I2C chips (same behaviour as test_harness.py) ----------------
class FakeBMI270:
    def __init__(self):
        self.reset(); self.acc = (0, 0, 4096); self.gyr = (0, 0, 0); self.temp_raw = 0; self.reads = 0
    def reset(self):
        self.regs = bytearray(256); self.regs[0] = 0x24; self.regs[0x7C] = 0x03
        self.cfg = bytearray(len(BMI270_CONFIG)); self.status = 0; self.ptr = 0
    def write(self, data):
        reg, payload = data[0], bytes(data[1:]); self.ptr = reg
        if not payload: return
        if reg == 0x7E and payload == b"\xB6": self.reset()
        elif reg == 0x5E:
            word = (self.regs[0x5B] & 0x0F) | (self.regs[0x5C] << 4)
            self.cfg[word * 2: word * 2 + len(payload)] = payload
        elif reg == 0x59 and payload[0] == 1:
            self.status = 1 if bytes(self.cfg) == BMI270_CONFIG else 2
        else:
            for i, b in enumerate(payload): self.regs[reg + i] = b
    def read(self, n):
        if self.ptr == 0x21: return bytes([self.status])
        if self.ptr == 0x0C:
            self.reads += 1
            return b"".join(int(v).to_bytes(2, "little", signed=True) for v in self.acc + self.gyr)[:n]
        if self.ptr == 0x22: return self.temp_raw.to_bytes(2, "little", signed=True)[:n]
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
BUS.devices[0x48] = FakeADS1115([1.65, 0.5, 0, 0])
BUS.devices[0x68] = FakeBMI270()


# ---------------- simulated SEN0598 on the serial port ----------------
class FakeSEN0598Port:
    """Replies ~13 ms after each 0x55 trigger, like the real sensor (T2 ~ 13 ms)."""
    def __init__(self):
        self.distance_mm = 1234
        self.mode = "ok"          # ok | silent | noisy | badsum | error
        self.pending = []         # (ready_at, bytes)
        self.triggers = 0
        self.closed = False
        self.lock = threading.Lock()
    def frame(self, mm, good=True):
        h, l = (mm >> 8) & 0xFF, mm & 0xFF
        s = (0xFF + h + l) & 0xFF
        return bytes([0xFF, h, l, s if good else (s ^ 0x5A)])
    def write(self, data):
        if self.mode == "error": raise FakeSerialException("device reports readiness to read but returned no data")
        assert data == b"\x55", data
        with self.lock:
            self.triggers += 1
            if self.mode == "silent": return
            if self.mode == "ok": out = self.frame(self.distance_mm)
            elif self.mode == "noisy": out = b"\x00\x13" + self.frame(self.distance_mm)   # junk before the frame
            elif self.mode == "badsum": out = self.frame(4321, good=False)
            # deliver in two pieces to exercise frames split across polls
            now = time.monotonic()
            self.pending.append((now + 0.013, out[:2])); self.pending.append((now + 0.020, out[2:]))
    def _ready(self):
        now = time.monotonic()
        return b"".join(b for t, b in self.pending if t <= now)
    @property
    def in_waiting(self):
        if self.mode == "error": raise FakeSerialException("I/O error")
        with self.lock: return len(self._ready())
    def read(self, n):
        with self.lock:
            now = time.monotonic(); out = b""
            keep = []
            for t, b in self.pending:
                if t <= now and len(out) < n: out += b
                else: keep.append((t, b))
            self.pending = keep
            return out
    def close(self): self.closed = True

class FakeSerialException(OSError): pass
PORT = FakeSEN0598Port()
PORT_PRESENT = [True]
opened_with = []

if MODE == "nopyserial":
    sys.modules["serial"] = None          # makes "import serial" raise ImportError
else:
    serial_mod = types.ModuleType("serial")
    def Serial(port, baud, timeout=None):
        opened_with.append((port, baud, timeout))
        if not PORT_PRESENT[0]: raise FakeSerialException(f"could not open port {port}: No such file or directory")
        PORT.closed = False
        return PORT
    serial_mod.Serial = Serial
    serial_mod.SerialException = FakeSerialException
    sys.modules["serial"] = serial_mod


# ---------------- fakes for my_app.py's existing hardware ----------------
board = types.ModuleType("board"); board.SCL, board.SDA = "SCL", "SDA"
busio = types.ModuleType("busio"); busio.I2C = lambda scl, sda: BUS
pca_mod = types.ModuleType("adafruit_pca9685")
class PCA9685:
    def __init__(self, i2c): self.channels = [types.SimpleNamespace(duty_cycle=0) for _ in range(16)]; self.frequency = 0
pca_mod.PCA9685 = PCA9685
motor_pkg = types.ModuleType("adafruit_motor"); servo_mod = types.ModuleType("adafruit_motor.servo")
class Servo:
    def __init__(self, ch, min_pulse=750, max_pulse=2250): self.angle = None
servo_mod.Servo = Servo; motor_pkg.servo = servo_mod
ina_mod = types.ModuleType("adafruit_ina219")
class INA219:
    def __init__(self, i2c, addr=0x40): raise ValueError("No I2C device at address")
ina_mod.INA219 = INA219
sys.modules.update({"board": board, "busio": busio, "adafruit_pca9685": pca_mod,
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
def section(t): sys.__stdout__.write("\n--- " + t + "\n")

if MODE == "nopyserial":
    section("pyserial missing: everything else must keep working")
    time.sleep(1.0)
    t = telem()
    check("app serves telemetry", t is not None)
    check("sonar reported offline", t["sonar"] == {"distance_mm": 0, "status": "offline"}, t["sonar"])
    check("IMU still read", abs(t["imu1"]["accZ"] - 9.80665) < 1e-3)
    check("flex still read", abs(t["bend"]["sensor1"] - 511) <= 1, t["bend"]["sensor1"])
    check("reason logged", "Ultrasonic not ready" in log.getvalue() and "pyserial not installed" in log.getvalue())
    page = client.get("/").get_data(as_text=True)
    check("page has the ultrasonic panel", 'id="sonarCanvas"' in page and 'id="sonar_val"' in page)
else:
    section("1) sensor replying 1234 mm")
    time.sleep(1.0)
    t = telem()
    check("opened /dev/serial0 at 115200, non-blocking", opened_with[0] == ("/dev/serial0", 115200, 0), opened_with[0])
    check("status ok", t["sonar"]["status"] == "ok", t["sonar"])
    check("distance 1234 mm", t["sonar"]["distance_mm"] == 1234, t["sonar"]["distance_mm"])
    check("existing sensors unaffected", abs(t["imu1"]["accZ"] - 9.80665) < 1e-3 and abs(t["bend"]["sensor1"] - 511) <= 1)

    section("2) trigger rate and servo loop speed")
    n0, r0 = PORT.triggers, BUS.devices[0x68].reads; time.sleep(2.0)
    trig_hz, loop_hz = (PORT.triggers - n0) / 2.0, (BUS.devices[0x68].reads - r0) / 2.0
    check("triggers about 10 per second", 8 <= trig_hz <= 11, f"{trig_hz:.1f} Hz")
    check("servo/sensor loop still >= 30 Hz", loop_hz >= 30, f"{loop_hz:.0f} Hz")

    section("3) distance changes are followed")
    PORT.distance_mm = 250; time.sleep(0.5)
    check("distance 250 mm", telem()["sonar"]["distance_mm"] == 250, telem()["sonar"])
    PORT.distance_mm = 2999; time.sleep(0.5)
    check("distance 2999 mm (low byte 0xB7, high 0x0B)", telem()["sonar"]["distance_mm"] == 2999)
    PORT.distance_mm = 0x01FF; time.sleep(0.5)     # low byte 0xFF looks like a header byte
    check("distance 511 mm (low byte 0xFF) parsed correctly", telem()["sonar"]["distance_mm"] == 511, telem()["sonar"])

    section("4) junk bytes before frames")
    PORT.distance_mm = 800; PORT.mode = "noisy"; time.sleep(0.6)
    check("resyncs and reads 800 mm", telem()["sonar"] == {"distance_mm": 800, "status": "ok"}, telem()["sonar"])

    section("5) bad checksums are ignored")
    PORT.mode = "badsum"; time.sleep(0.5)
    check("never reports the corrupted 4321 mm", telem()["sonar"]["distance_mm"] != 4321, telem()["sonar"])
    time.sleep(1.0)
    check("only bad frames for >1 s -> 'no reply'", telem()["sonar"]["status"] == "no reply", telem()["sonar"])

    section("6) in air: sensor replies 0 mm")
    PORT.mode = "ok"; PORT.distance_mm = 0; time.sleep(0.5)
    check("status ok with 0 mm", telem()["sonar"] == {"distance_mm": 0, "status": "ok"}, telem()["sonar"])

    section("7) sensor not wired / silent")
    PORT.mode = "silent"; time.sleep(1.3)
    check("status 'no reply', distance 0", telem()["sonar"] == {"distance_mm": 0, "status": "no reply"}, telem()["sonar"])
    check("keeps triggering while silent", PORT.triggers > 0)

    section("8) serial port error, then recovery")
    PORT.mode = "error"; time.sleep(0.5)
    check("error logged, status offline", "Ultrasonic serial error, will reconnect" in log.getvalue()
          and telem()["sonar"]["status"] == "offline", telem()["sonar"])
    check("port closed after error", PORT.closed)
    PORT.mode = "ok"; PORT.distance_mm = 1500; time.sleep(5.6)
    check("reconnected and reading 1500 mm", telem()["sonar"] == {"distance_mm": 1500, "status": "ok"}, telem()["sonar"])

    section("9) web page")
    page = client.get("/").get_data(as_text=True)
    check("page has the ultrasonic panel", 'id="sonarCanvas"' in page and 'id="sonar_status"' in page)

sys.__stdout__.write("\nRESULT: " + ("ALL PASSED" if not failures else f"{len(failures)} FAILED: {failures}") + "\n")
sys.__stdout__.flush()
os._exit(1 if failures else 0)
