"""Checks the Fish Lite PCB path: CAN frames on python-can's virtual bus -> can_imu.py -> my_app.py.

Run:  python tests/simulation/test_can_imu.py
"""
import math, os, struct, sys, tempfile, threading, time, types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.environ.get("BASS_DIR", os.path.abspath(os.path.join(HERE, "..", ".."))))

import can

failures = []
def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  ({detail})" if detail != "" else ""), flush=True)
    if not cond:
        failures.append(name)
def section(t): print("\n--- " + t)


# ---------------- no I2C devices: only CAN is tested here ----------------
class EmptyBus:
    def __init__(self): self.lock = threading.Lock()
    def try_lock(self): return self.lock.acquire(False)
    def unlock(self): self.lock.release()
    def _none(self, *a, **k): raise OSError(121, "Remote I/O error")
    writeto = readfrom_into = writeto_then_readfrom = _none

def missing(*a, **k): raise ValueError("No I2C device at address")
def module(name, **attrs):
    m = types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m; return m
module("board", SCL="SCL", SDA="SDA")
module("busio", I2C=lambda scl, sda: EmptyBus())
module("adafruit_pca9685", PCA9685=missing)
module("adafruit_motor", servo=module("adafruit_motor.servo", Servo=missing))
module("adafruit_ina219", INA219=missing)
module("serial", Serial=missing)

os.environ.pop("CAN_NODE", None)
import can_imu
import my_app

TMP = tempfile.mkdtemp()
STATE = os.path.join(TMP, "status")
IFACE = os.path.join(TMP, can_imu.CHANNEL)
FAIL_OPEN = [False]
def open_virtual():
    if FAIL_OPEN[0]: raise can.CanOperationError("Network is down")
    return can.Bus(interface="virtual", channel="bass")
def new_reader():
    return can_imu.CanImu(open_bus=open_virtual, net_dir=TMP, state_file=STATE)

pcb = can.Bus(interface="virtual", channel="bass")
def send(base, node, fmt, *counts):
    pcb.send(can.Message(arbitration_id=base + node, data=struct.pack(fmt, *counts), is_extended_id=False))
def send_all(node, ax=0):
    send(0x200, node, ">hhh", ax, -123, 981)
    send(0x300, node, ">hhh", 1000, 0, -500)
    half = round(math.sqrt(0.5) * 16384)
    send(0x400, node, ">hhhh", half, 0, 0, half)        # 90 degrees about X

client = my_app.app.test_client()
def telem(): return client.get("/api/telemetry").get_json()
def can_row():
    j = client.get("/api/preflight", headers={"X-API-Token": my_app.TOKEN}).get_json()
    return next(c for c in j["checks"] if c["id"] == "can")
def near(a, b, tol=0.02): return abs(a - b) < tol


section("1) quaternion to angles")
h = math.sqrt(0.5)
for name, q, want in (("identity", (0, 0, 0, 1), (0, 0, 0)), ("90 deg roll", (h, 0, 0, h), (90, 0, 0)),
                      ("30 deg pitch", (0, math.sin(math.pi / 12), 0, math.cos(math.pi / 12)), (0, 30, 0)),
                      ("90 deg yaw", (0, 0, h, h), (0, 0, 90)), ("not normalized", (0, 0, 2, 2), (0, 0, 90))):
    got = can_imu.quat_to_euler(*q)
    check(name, all(near(g, w) for g, w in zip(got, want)), [round(g, 2) for g in got])
check("all zeros gives None instead of a crash", can_imu.quat_to_euler(0, 0, 0, 0) is None)

section("2) no converter")
with open(STATE, "w") as f: f.write("converter not answering, check its wiring (retrying)\n")
my_app.can_imu = new_reader()
time.sleep(0.3)
row = can_row()
check("System Check warns, names the converter, not required",
      not row["ok"] and not row["required"] and "converter not found" in row["detail"]
      and "check its wiring" in row["detail"], row["detail"])

section("3) converter there, PCB silent")
os.mkdir(IFACE)
with open(STATE, "w") as f: f.write("can0 up at 500000 bit/s\n")
time.sleep(can_imu.RETRY_S + 0.5)
t = telem()
check("status is no data", t["can"]["status"] == "no data", t["can"])
check("detail shows the bitrate", "500000" in t["can"]["detail"])

section("4) PCB sending")
send_all(3, ax=250)
time.sleep(0.3)
t = telem(); imu = t["imu2"]
check("status ok, node 3 picked", t["can"]["status"] == "ok" and t["can"]["node"] == 3, t["can"])
check("accel in m/s^2", near(imu["accX"], 2.5) and near(imu["accY"], -1.23) and near(imu["accZ"], 9.81))
check("gyro converted to deg/s", near(imu["gyrX"], 57.296) and near(imu["gyrZ"], -28.648), imu["gyrX"])
check("orientation", near(imu["roll"], 90) and near(imu["pitch"], 0) and near(imu["yaw"], 0), imu["roll"])
check("IMU 1 untouched", t["imu1"]["accX"] == 0.0)
send_all(3, ax=250)
row = can_row()
check("System Check row OK", row["ok"], row["detail"])

section("5) other traffic")
send_all(5, ax=9999)
send(0x500, 3, ">hhh", 1, 2, 3)
send(0x200, 3, ">hh", 1, 2)
pcb.send(can.Message(arbitration_id=0x203, data=bytes(6), is_extended_id=True))
send(0x400, 3, ">hhhh", 0, 0, 0, 0)
time.sleep(0.3)
imu = telem()["imu2"]
check("other nodes, IDs, lengths and an empty quaternion change nothing",
      near(imu["accX"], 2.5) and near(imu["roll"], 90), (imu["accX"], round(imu["roll"], 2)))

section("6) PCB unplugged, then back")
time.sleep(can_imu.STALE_S + 0.3)
check("goes to no data", telem()["can"]["status"] == "no data", telem()["can"]["detail"])
send_all(3, ax=100)
time.sleep(0.3)
check("comes back by itself", telem()["can"]["status"] == "ok" and near(telem()["imu2"]["accX"], 1.0))

section("7) can0 goes down and comes back")
FAIL_OPEN[0] = True
my_app.can_imu = new_reader()
time.sleep(0.5)
check("app keeps answering", telem()["can"]["status"] == "no data")
FAIL_OPEN[0] = False
time.sleep(can_imu.RETRY_S + 0.5)
send_all(4)
time.sleep(0.3)
check("reconnects", telem()["can"]["status"] == "ok" and telem()["can"]["node"] == 4, telem()["can"])

section("8) CAN_NODE setting")
for text, want in (("5", 5), (" 12 ", 12), ("", None), ("0", None), ("16", None), ("abc", None)):
    os.environ["CAN_NODE"] = text
    check(f"CAN_NODE={text!r} -> {want}", can_imu.node_from_env() == want)
os.environ["CAN_NODE"] = "5"
my_app.can_imu = new_reader()
time.sleep(0.3)
send_all(3, ax=300); send_all(5, ax=500)
time.sleep(0.3)
check("only node 5 is shown", telem()["can"]["node"] == 5 and near(telem()["imu2"]["accX"], 5.0), telem()["imu2"]["accX"])

section("9) python-can not installed")
saved, can_imu.can = can_imu.can, None
my_app.can_imu = new_reader()
time.sleep(0.3)
check("app runs and says so", "re-run setup.sh" in telem()["can"]["detail"], telem()["can"]["detail"])
can_imu.can = saved

print("\nRESULT: " + ("ALL PASSED" if not failures else f"{len(failures)} FAILED: {failures}"), flush=True)
os._exit(1 if failures else 0)
