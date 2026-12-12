"""Checks the Fish Lite PCBs' bend/environment sensors and servo control against simulated PCBs.

Run:  python tests/simulation/test_can_servo.py
"""
import contextlib, io, math, os, socket, sys, tempfile, threading, time, types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.environ.get("BASS_DIR", os.path.abspath(os.path.join(HERE, "..", ".."))))

import can
import fish_control
from fake_pcb import FakePcb

failures = []
def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  ({detail})" if detail != "" else ""), flush=True)
    if not cond:
        failures.append(name)
def section(t): print("\n--- " + t)
def near(a, b, tol): return a is not None and abs(a - b) <= tol
def wait(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond(): return True
        time.sleep(0.01)
    return False


section("0) the simulated PCB works with fish_control.py's own commands")
class SocketLike:       # the few socket calls fish_control.py uses, on the virtual bus
    def __init__(self): self.bus = can.Bus(interface="virtual", channel="reference"); self.timeout = None
    def settimeout(self, t): self.timeout = t
    def setblocking(self, b): self.timeout = None if b else 0
    def recv(self, n):
        m = self.bus.recv(timeout=self.timeout)
        if m is None: raise (BlockingIOError if self.timeout == 0 else socket.timeout)()
        return fish_control.FRAME.pack(m.arbitration_id, m.dlc, bytes(m.data))
    def send(self, frame):
        i, n, data = fish_control.FRAME.unpack(frame)
        self.bus.send(can.Message(arbitration_id=i, data=data[:n], is_extended_id=False)); return len(frame)
ref, sock, latest = FakePcb(1, "reference"), SocketLike(), {}
def reference(f, *args):
    with contextlib.redirect_stdout(io.StringIO()):
        try: f(sock, *args, latest, None); return None
        except RuntimeError as e: return str(e)
check("move is refused before center and zero", "center and zero" in (reference(fish_control.move, {1: 1600}, 1) or ""))
reference(fish_control.system_command, [1], "center"); reference(fish_control.system_command, [1], "zero")
err = reference(fish_control.move, {1: 1600}, 1.0)
check("move works after them and ends in HOLD", err is None and ref.output == 1600 and not ref.enabled and ref.names()[-1] == "hold", err or "")
ref.unplugged = True


# ---------------- the web app, without any I2C devices ----------------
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
TMP = tempfile.mkdtemp(); os.mkdir(os.path.join(TMP, "can0"))
can_imu.CanImu.__init__.__defaults__ = (lambda: can.Bus(interface="virtual", channel="fish"), TMP, os.path.join(TMP, "status"))
import my_app

one, two = FakePcb(1, "fish"), FakePcb(2, "fish", env=False)
client = my_app.app.test_client()
AUTH = {"X-API-Token": my_app.TOKEN}
def telem(): return client.get("/api/telemetry").get_json()
def row(node): return next(p for p in telem()["pcbs"] if p["node"] == node)
def post(action, nodes=(1, 2), **extra):
    r = client.post(f"/api/pcb/{action}", json={"nodes": list(nodes), **extra}, headers=AUTH)
    return r.status_code, r.get_json().get("message", "")
def command(name, **extra):
    r = client.post("/api/command", json={"command": name, **extra}); return r.status_code, r.get_json().get("message", "")
def gait(amplitude=45, frequency=1, wavelength=1, gain=2):
    command("UPDATE_GAIT", amplitude=amplitude, frequency=frequency, wavelength=wavelength, gain=gain)
def running(): return telem()["pcb_servos"]["running"]
def error(): return telem()["pcb_servos"]["error"]
def clear(): one.clear(); two.clear()
def preflight():
    j = client.get("/api/preflight", headers=AUTH).get_json(); return j["ready"], {c["id"]: c for c in j["checks"]}

section("1) sensors")
wait(lambda: row(1)["temperature"] is not None)
p = row(1)
check("bend", p["bend"] == {"raw": 2100, "neutral": 0, "zeroed": False}, p["bend"])
check("temperature and humidity", near(p["temperature"], 25.0, 0.05) and near(p["humidity"], 50.0, 0.05), (p["temperature"], p["humidity"]))
check("a PCB without the SHT40 shows none", row(2)["temperature"] is None and row(2)["status"] == "ok")
check("servo state before centering", p["servo"] == {"state": "released", "target_us": 1500, "output_us": None, "fault": False}, p["servo"])
ready, c = preflight()
check("a PCB is enough to pass System Check without the PCA9685", ready and not c["servo"]["ok"] and not c["servo"]["required"])
check("nothing was sent to the PCBs so far", not one.commands and not two.commands and not one.setpoints)

section("2) safety steps")
code, msg = post("start")
check("start refused before center and zero", code == 500 and "center and zero" in msg, msg)
check("  and never enabled", "enable" not in one.names() + two.names() and not one.setpoints)
two.refuse["zero"] = 6
check("CENTER_ALL centers the PCBs", command("CENTER_ALL")[0] == 200 and one.attached and two.attached)
check("the PCB's reason is passed on", post("zero")[1] == "node 2: zero: IMU moving")
two.refuse.clear()
check("zero", post("zero")[0] == 200 and wait(lambda: row(1)["bend"]["zeroed"] and row(2)["bend"]["neutral"] == 2100))
two.version = 6; wait(lambda: "V0.6" in row(2)["detail"])
clear(); code, msg = post("start")
check("other firmware version refused, nothing sent", code == 500 and "firmware" in msg and not one.commands, msg)
two.version = 5; wait(lambda: "V0.6" not in row(2)["detail"])

section("3) swimming")
gait(); clear()
check("start", post("start")[0] == 200 and wait(lambda: running() == [1, 2]))
time.sleep(4)
for pcb in (one, two):
    us = [u for _, u in pcb.setpoints]
    rate = (len(us) - 1) / (pcb.setpoints[-1][0] - pcb.setpoints[0][0])
    check(f"node {pcb.node}: about 20 setpoints/s inside 1300-1700", 14 <= rate <= 21 and 1300 <= min(us) and max(us) <= 1700, f"{rate:.0f}/s, {min(us)}-{max(us)}")
    check(f"node {pcb.node}: eases in from the held position", near(us[0], 1500, 15), us[:4])
    check(f"node {pcb.node}: accepted by the PCB, none rejected", pcb.rejected == 0 and pcb.enabled)
late = [u for t, u in two.setpoints if t > two.setpoints[0][0] + 2.2]
check("tail uses the full allowed stroke without flat tops", max(late) > 1680 and late.count(1700) + late.count(1300) < len(late) / 3, f"{min(late)}-{max(late)}")
check("small stroke near the head (about 61 us)", near(telem()["pcb_servos"]["swing"]["1"]["us"], 61, 2) and telem()["pcb_servos"]["swing"]["2"]["limited"], telem()["pcb_servos"]["swing"])
check("zeroing while moving refused", "stop the servos" in post("zero")[1] and running() == [1, 2])
gait(amplitude=90, frequency=5, gain=5); post("set", x_L=1.0, gain=5.0); clear(); time.sleep(1)
us = [u for _, u in one.setpoints + two.setpoints]
check("most extreme sliders still stay inside 1300-1700", 1300 <= min(us) and max(us) <= 1700, f"{min(us)}-{max(us)}")
gait(); post("set", gain=1.0); post("set", [1], x_L=0.3); post("set", [2], x_L=0.7)

section("4) STOP")
clear(); t0 = time.monotonic(); code, msg = command("STOP"); took = time.monotonic() - t0
check("confirmed quickly", code == 200 and took < 0.5, f"{took:.2f} s {msg}")
stopped = time.monotonic(); held = one.output, two.output
time.sleep(0.6)
check("no setpoints afterwards", not [1 for t, _ in one.setpoints + two.setpoints if t > stopped] and running() == [])
check("holds in place, doesn't center", (one.output, two.output) == held and "center" not in one.names() + two.names() and row(1)["servo"]["state"] == "holding", held)
check("can start again", post("start")[0] == 200); time.sleep(0.5)
clear(); check("holding one PCB leaves the other moving", post("hold", [1])[0] == 200 and wait(lambda: running() == [2]) and two.enabled and not one.enabled)
command("STOP")

section("5) STOP in the middle of starting")
for pcb in (one, two): pcb.ack_delay = 0.15
clear(); result = []
t = threading.Thread(target=lambda: result.append(post("start"))); t.start()
check("caught between its steps", wait(lambda: "status" in one.names()))
command("STOP"); t.join(); time.sleep(0.6)
check("start gives up, servos not running", result[0][0] == 500 and running() == [] and not one.enabled and not two.enabled, result[0][1])
check("  and no setpoints were sent", not one.setpoints and not two.setpoints)
for pcb in (one, two): pcb.ack_delay = 0.0

section("6) things going wrong while moving: every PCB servo holds")
def moving():
    code, msg = post("start"); time.sleep(0.6); clear(); return code == 200 and running() == [1, 2]
check("moving", moving()); two.fault = True
check("node 2 faults", wait(lambda: running() == []) and wait(lambda: not one.enabled, 1) and "node 2: servo fault" in error(), error())
two.fault = False; time.sleep(0.2)
check("moving", moving()); two.enabled = False
check("node 2 stops by itself", wait(lambda: running() == []) and wait(lambda: not one.enabled, 1) and "stopped by the PCB" in error(), error())
check("moving again clears the message", moving() and error() == "")
t0 = time.monotonic(); one.unplugged = True
check("node 1 unplugged", wait(lambda: not two.enabled, 1.5) and wait(lambda: "node 1: stopped reporting" in error()), f"{time.monotonic() - t0:.2f} s, {error()}")
one.unplugged = False; one.enabled = False
wait(lambda: row(1)["status"] == "ok" and my_app.pcb_servos.busy.locked() is False); time.sleep(2.2)
check("moving", moving())
send, my_app.can_imu.send = my_app.can_imu.send, lambda *a: (_ for _ in ()).throw(OSError("No buffer space available"))
check("CAN can't send: app stops, PCBs hold by themselves", wait(lambda: running() == []) and wait(lambda: not one.enabled and not two.enabled, 1.5), error())
code, msg = command("STOP")
check("STOP says that it isn't confirmed", code == 500 and "not confirmed" in msg, msg)
my_app.can_imu.send = send
check("moving", moving())
my_app.gait_params["amplitude"] = float("nan")
check("an invalid gait stops it", wait(lambda: running() == []) and wait(lambda: not one.enabled, 1) and "gait" in error(), error())
gait()
for bad in ({"wavelength": 0}, {"frequency": "inf"}, {"amplitude": "nan"}):
    check(f"{bad} refused", command("UPDATE_GAIT", **{"amplitude": 45, "frequency": 1, "wavelength": 1, "gain": 2, **bad})[0] == 400)
raw = one.raw = 2345
check("hardware loop still running", wait(lambda: row(1)["bend"]["raw"] == 2345))

section("7) other commands")
check("release switches the signal off", post("release")[0] == 200 and not one.attached and row(1)["servo"] is not None)
check("start refused after release", "center and zero" in post("start")[1])
one.unplugged = True; time.sleep(1.7)
code, msg = post("center"); check("missing PCB refused", code == 500 and "node 1: no heartbeat" in msg, msg)
check("the other one can still be used alone", post("center", [2])[0] == 200)
t0 = time.monotonic(); code, _ = command("STOP")
check("STOP doesn't wait for an unplugged PCB", code == 200 and time.monotonic() - t0 < 0.5)
one.unplugged = False
for bad in ([], [3], "1", None, [1, "x"]):
    r = client.post("/api/pcb/start", json={"nodes": bad}, headers=AUTH)
    check(f"nodes={bad!r} refused", r.status_code == 400)
for bad in (2, -1, "nan", "abc", [1]):
    check(f"x_L={bad!r} refused", post("set", [1], x_L=bad)[0] == 400)
check("needs the token", client.post("/api/pcb/start", json={"nodes": [1]}).status_code == 401)
check("unknown action", client.post("/api/pcb/explode", json={"nodes": [1]}, headers=AUTH).status_code == 404)

print("\nRESULT: " + ("ALL PASSED" if not failures else f"{len(failures)} FAILED: {failures}"), flush=True)
os._exit(1 if failures else 0)
