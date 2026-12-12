"""Checks the Fish Lite PCBs' path: CAN frames on python-can's virtual bus -> can_imu.py -> my_app.py.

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

os.environ.pop("CAN_NODES", None)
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
def pcb_row(node): return next(p for p in telem()["pcbs"] if p["node"] == node)
def checks():
    j = client.get("/api/preflight", headers={"X-API-Token": my_app.TOKEN}).get_json()
    return {c["id"]: c for c in j["checks"]}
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
c = checks()
check("one System Check row per PCB, nodes 1 and 2 by default", [k for k in c if k.startswith("can")] == ["can1", "can2"], list(c))
for row in (c["can1"], c["can2"]):
    check(f"{row['label']}: warns, names the converter, not required",
          not row["ok"] and not row["required"] and "converter not found" in row["detail"]
          and "check its wiring" in row["detail"], row["detail"])

section("3) converter there, both PCBs silent")
os.mkdir(IFACE)
with open(STATE, "w") as f: f.write("can0 up at 500000 bit/s\n")
time.sleep(can_imu.RETRY_S + 0.5)
check("both show no data and the bitrate",
      all(p["status"] == "no data" and "500000" in p["detail"] for p in telem()["pcbs"]), pcb_row(1)["detail"])

section("4) both sending")
send_all(1, ax=100); send_all(2, ax=250)
time.sleep(0.3)
one, two = pcb_row(1), pcb_row(2)
check("both online", one["status"] == two["status"] == "ok", (one["detail"], two["detail"]))
check("readings kept apart", near(one["accX"], 1.0) and near(two["accX"], 2.5), (one["accX"], two["accX"]))
check("accel in m/s^2", near(two["accY"], -1.23) and near(two["accZ"], 9.81))
check("gyro converted to deg/s", near(two["gyrX"], 57.296) and near(two["gyrZ"], -28.648), two["gyrX"])
check("orientation", near(two["roll"], 90) and near(two["pitch"], 0) and near(two["yaw"], 0), two["roll"])
check("BMI270 readings untouched", telem()["imu1"]["accX"] == 0.0)
send_all(1, ax=100); send_all(2, ax=250)
c = checks()
check("System Check rows OK", c["can1"]["ok"] and c["can2"]["ok"])

section("5) traffic that must not change anything")
send(0x500, 2, ">hhh", 1, 2, 3)
send(0x200, 2, ">hh", 1, 2)
pcb.send(can.Message(arbitration_id=0x202, data=bytes(6), is_extended_id=True))
send(0x400, 2, ">hhhh", 0, 0, 0, 0)
time.sleep(0.3)
two = pcb_row(2)
check("other IDs, lengths and an empty quaternion", near(two["accX"], 2.5) and near(two["roll"], 90), (two["accX"], round(two["roll"], 2)))

section("6) one PCB unplugged while the other keeps going")
for _ in range(15):
    send_all(2, ax=300); time.sleep(0.1)
time.sleep(0.05)
one, two = pcb_row(1), pcb_row(2)
check("node 1 goes to no data", one["status"] == "no data", one["detail"])
check("node 2 is unaffected", two["status"] == "ok" and near(two["accX"], 3.0), two["detail"])
send_all(1, ax=150)
time.sleep(0.3)
check("node 1 comes back by itself", pcb_row(1)["status"] == "ok" and near(pcb_row(1)["accX"], 1.5))

section("7) can0 goes down and comes back")
FAIL_OPEN[0] = True
my_app.can_imu = new_reader()
time.sleep(0.5)
check("app keeps answering", pcb_row(1)["status"] == "no data")
FAIL_OPEN[0] = False
time.sleep(can_imu.RETRY_S + 0.5)
send_all(1); send_all(2)
time.sleep(0.3)
check("both reconnect", pcb_row(1)["status"] == pcb_row(2)["status"] == "ok")

section("8) a PCB with a number that isn't listed")
my_app.can_imu = new_reader()
time.sleep(0.3)
send_all(2); send_all(7, ax=999)
time.sleep(0.3)
check("missing node 1 points at it", "hearing node 7" in pcb_row(1)["detail"], pcb_row(1)["detail"])
check("node 2 is fine and 7 isn't shown", pcb_row(2)["status"] == "ok" and len(telem()["pcbs"]) == 2)

section("9) CAN_NODES setting")
for text, want in (("1,2", [1, 2]), ("2", [2]), (" 3, 1 ,3 ", [3, 1]), ("1,16,abc,0", [1]), ("", [1, 2]), ("x", [1, 2])):
    os.environ["CAN_NODES"] = text
    check(f"CAN_NODES={text!r} -> {want}", can_imu.nodes_from_env() == want)
os.environ["CAN_NODES"] = "1,2,3"
my_app.can_imu = new_reader()
my_app.pcb_servos = my_app.FishServos(my_app.can_imu, my_app.gait_wave)
time.sleep(0.3)
html = client.get("/").get_data(as_text=True)
ids = ["cube", "label", "status", "ax", "ay", "az", "gx", "gy", "gz", "roll", "pitch", "yaw"]
check("the page has a full panel for each of 3 nodes", all(html.count(f'id="pcb{n}_{i}"') == 1 for n in (1, 2, 3) for i in ids))

section("10) python-can not installed")
saved, can_imu.can = can_imu.can, None
my_app.can_imu = new_reader()
time.sleep(0.3)
check("app runs and says so", "re-run setup.sh" in pcb_row(1)["detail"], pcb_row(1)["detail"])
can_imu.can = saved

print("\nRESULT: " + ("ALL PASSED" if not failures else f"{len(failures)} FAILED: {failures}"), flush=True)
os._exit(1 if failures else 0)
