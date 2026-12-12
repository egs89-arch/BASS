from flask import Flask, render_template_string, request, jsonify, send_from_directory, abort
import threading
import time
import math
import os
import subprocess
import pathlib
import shutil
import json
from urllib.request import urlopen

# --- HARDWARE IMPORTS ---
import board
import busio
import adafruit_pca9685
from adafruit_motor import servo
from adafruit_ina219 import INA219
from sensors import Sensors
from can_imu import CanImu
from can_servo import FishServos, ServoError

app = Flask(__name__)

REC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings")
TOKEN = "super-secret-token"

def check_auth():
    if request.headers.get("X-API-Token") != TOKEN:
        abort(401)

# --- SYSTEM BUTTONS (pre-flight panel) ---
# Fixed commands only: nothing typed in the browser reaches a command line.
# setup.sh writes /etc/sudoers.d/bass so exactly these sudo commands need no password.
# -n: fail at once instead of waiting for a password if sudo isn't allowed.
MEDIAMTX_API = "http://127.0.0.1:9997/v3/paths/get/cam"
SYSTEM_ACTIONS = {
    "restart-camera": ["sudo", "-n", "systemctl", "restart", "mediamtx"],
    "restart-app":    ["sudo", "-n", "systemctl", "restart", "bass"],
    "reboot":         ["sudo", "-n", "systemctl", "reboot"],
    "shutdown":       ["sudo", "-n", "systemctl", "poweroff"],
}
# These end this process (or the whole Pi), so they run after the reply has been sent
DEFERRED_ACTIONS = ("restart-app", "reboot", "shutdown")
LOG_UNITS = ("bass", "mediamtx", "cam-record", "bass-can")

def run_cmd(args, timeout=10):
    """Run a command; return (ok, combined output). Never raises."""
    try:
        p = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        return p.returncode == 0, ((p.stdout or "") + (p.stderr or "")).strip()
    except (OSError, subprocess.TimeoutExpired) as e:
        return False, str(e)

def camera_stream_ready():
    """Ask MediaMTX whether the camera is publishing to the 'cam' path."""
    try:
        with urlopen(MEDIAMTX_API, timeout=1) as r:
            ready = bool(json.load(r).get("ready"))
        return ready, "stream live" if ready else "camera not publishing yet"
    except Exception as e:
        if getattr(e, "code", None) == 404:
            return False, "camera not publishing"
        return False, "MediaMTX not answering"

# --- GLOBAL DATA STRUCTURES ---
# imu1, bend and sonar are filled by sensors.py; pcbs by can_imu.py (one entry per Fish Lite PCB)
# and pcb_servos by can_servo.py.
# The magnetometer fields stay static (the BMI270 has none) so the frontend JS doesn't crash
telemetry_data = {
    "imu1": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "accX": 0.0, "accY": 0.0, "accZ": 0.0, "gyrX": 0.0, "gyrY": 0.0, "gyrZ": 0.0, "magX": 0.0, "magY": 0.0, "magZ": 0.0, "temp": 0.0},
    "bend": {"sensor1": 512, "sensor2": 512, "online": False},
    "sonar": {"distance_mm": 0, "status": "offline"},
    "pcbs": [],
    "pcb_servos": {"running": [], "error": "", "swing": {}},
    "battery": {"voltage": "N/A", "percent": "N/A"},
    "servos": {"servo1_pos": 90, "servo2_pos": 90, "servo3_pos": 90, "driver": False}
}

# --- ANGUILLIFORM KINEMATICS ---
gait_params = {
    'frequency': 1.0,
    'wavelength': 1.0,
    'amplitude': 45.0,
    'gain': 2.0
}

servo_params = {
    'S1': {'enabled': False, 'channel': 0, 'center': 90, 'x_L': 0.3, 'gain': 1.0},
    'S2': {'enabled': False, 'channel': 1, 'center': 90, 'x_L': 0.7, 'gain': 1.0},
    'S3': {'enabled': False, 'channel': 2, 'center': 90, 'x_L': 1.0, 'gain': 1.0}
}

GAIT_START = time.time()

def gait_wave(x_L, servo_gain):
    """Eq. 2 at body position x_L: (amplitude in degrees, current point in the stroke -1..1).
    Shared by the PCA9685 servos and the Fish Lite PCBs' servos, so the body stays in step."""
    env_val = 0.351 * math.sin(x_L - 1.796) + 0.359
    amplitude = gait_params['amplitude'] * (env_val / 0.10972) * gait_params['gain'] * servo_gain
    elapsed = time.time() - GAIT_START
    phase = 2 * math.pi * ((x_L / gait_params['wavelength']) - (elapsed * gait_params['frequency']))
    return amplitude, math.sin(phase)

# --- DIRECT HARDWARE INITIALIZATION ---
print("Initializing Hardware (Servos, Battery & Sensors)...")
i2c = busio.I2C(board.SCL, board.SDA)

pca = None
servo_0 = servo_1 = servo_2 = None

ina219 = None

sensors = Sensors(i2c)
can_imu = CanImu()
can_imu.update(telemetry_data)
pcb_servos = FishServos(can_imu, gait_wave)
pcb_servos.update(telemetry_data)

# CHANGED: battery voltage range now depends on which UPS board is found.
# Target board is the Pi Zero 2 W with the UPS HAT (C): one LiPo cell, 3.2-4.2 V, at 0x43.
# The full-size UPS HAT (A/B) has two cells in series (6.0-8.4 V); with the old one-cell
# formula the GUI would always show 100%, so it is still detected in case the Pi is swapped.
#   0x42: Waveshare UPS HAT (A/B) for full-size Pi, 2S 18650 pack
#   0x43: Waveshare UPS HAT (C) for Pi Zero / Zero 2 W, 1S LiPo
BATT_RANGES = {0x42: (6.0, 8.4), 0x43: (3.2, 4.2)}
batt_min, batt_max = BATT_RANGES[0x43]

print("Hardware Ready. Starting server...")


# --- REAL-TIME CONTROL & SENSOR LOOP ---
def hardware_loop():
    # CHANGED: batt_min/batt_max added so the loop can set the range for the detected UPS board
    global pca, servo_0, servo_1, servo_2, ina219, batt_min, batt_max
    next_servo_retry = 0.0

    while True:
        # Retry the servo driver every 5 s without blocking the loop, so the battery and
        # sensors keep updating while the PCA9685 is unplugged or not answering
        if servo_0 is None and time.time() >= next_servo_retry:
            try:
                while not i2c.try_lock():
                    pass
                i2c.unlock()
                pca = adafruit_pca9685.PCA9685(i2c)
                pca.frequency = 50
                servo_0 = servo.Servo(pca.channels[0], min_pulse=750, max_pulse=2250)
                servo_1 = servo.Servo(pca.channels[1], min_pulse=750, max_pulse=2250)
                servo_2 = servo.Servo(pca.channels[2], min_pulse=750, max_pulse=2250)
                print("Servo driver online.")
            except Exception as e:
                print(f"Servo driver not ready, retrying in 5s: {e}")
                next_servo_retry = time.time() + 5

        # CHANGED: nested try/except replaced with a loop over both addresses,
        # and the matching voltage range is stored when a board answers
        if ina219 is None:
            for addr in (0x42, 0x43):
                try:
                    ina219 = INA219(i2c, addr=addr)
                    batt_min, batt_max = BATT_RANGES[addr]
                    print(f"Battery monitor online at {hex(addr)} ({batt_min}-{batt_max} V).")
                    break
                except Exception:
                    pass

        if ina219 is not None:
            try:
                voltage = ina219.bus_voltage
                # CHANGED: was ((voltage - 3.2) / (4.2 - 3.2)) * 100, hard-coded for one cell
                percent = ((voltage - batt_min) / (batt_max - batt_min)) * 100
                percent = max(0, min(100, percent))
                telemetry_data["battery"]["voltage"] = f"{voltage:.2f}"
                telemetry_data["battery"]["percent"] = f"{int(percent)}"
            except Exception:
                telemetry_data["battery"]["voltage"] = "N/A"
                telemetry_data["battery"]["percent"] = "N/A"

        sensors.update(telemetry_data)
        telemetry_data["bend"]["online"] = sensors.flex is not None
        telemetry_data["servos"]["driver"] = servo_0 is not None
        can_imu.update(telemetry_data)
        pcb_servos.update(telemetry_data)

        for target, srv in [('S1', servo_0), ('S2', servo_1), ('S3', servo_2)]:
            if srv is not None:
                params = servo_params[target]
                if params['enabled']:
                    amp, point = gait_wave(params['x_L'], params.get('gain', 1.0))
                    angle = params['center'] + (amp * point)
                    angle = max(0, min(180, angle))
                    idx = int(servo_params[target]['channel']) + 1
                    telemetry_data["servos"][f"servo{idx}_pos"] = angle
                    try:
                        srv.angle = angle
                    except Exception:
                        pass

        time.sleep(0.02)

# Start hardware thread
thread = threading.Thread(target=hardware_loop, daemon=True)
thread.start()

# --- FLASK ROUTES ---
@app.route('/')
def index():
    return render_template_string(HTML_TEMPLATE, rec_dir=REC_DIR, nodes=can_imu.nodes,
                                  pcb_settings=pcb_servos.settings)

@app.route('/api/telemetry', methods=['GET'])
def get_telemetry():
    return jsonify(telemetry_data)

@app.route('/api/command', methods=['POST'])
def send_command():
    data = request.json
    command = data.get('command')

    if command == 'UPDATE_GAIT':
        new = {key: float(data[key]) for key in ('amplitude', 'frequency', 'wavelength', 'gain') if key in data}
        # These would stop the hardware loop (division by zero, sine of infinity)
        if not all(math.isfinite(v) for v in new.values()) or new.get('wavelength', 1) <= 0:
            return jsonify({"status": "error", "message": "invalid gait value"}), 400
        gait_params.update(new)
        return jsonify({"status": "success"})

    elif command == 'UPDATE_SERVO_POS':
        target = data.get('target')
        if target in servo_params:
            servo_params[target]['x_L'] = float(data['x_L'])
            return jsonify({"status": "success"})

    elif command == 'UPDATE_SERVO_GAIN':
        target = data.get('target')
        if target in servo_params:
            servo_params[target]['gain'] = float(data['gain'])
            return jsonify({"status": "success"})

    elif command == 'CENTER_ALL':
        center_all()
        return servo_reply(lambda: pcb_servos.center(online_pcbs()) if online_pcbs() else None)

    elif command == 'STOP':
        center_all()
        return servo_reply(pcb_servos.stop)

    elif command == 'TOGGLE_POWER':
        target = data.get('target')
        if target in servo_params:
            is_on = (data['state'] == 'ON')
            servo_params[target]['enabled'] = is_on
            if not is_on:
                try:
                    if target == 'S1' and servo_0 is not None:
                        servo_0.angle = servo_params[target]['center']
                    if target == 'S2' and servo_1 is not None:
                        servo_1.angle = servo_params[target]['center']
                    if target == 'S3' and servo_2 is not None:
                        servo_2.angle = servo_params[target]['center']
                except Exception:
                    pass
            return jsonify({"status": "success"})

    return jsonify({"status": "error", "message": "Unknown command"}), 400

def center_all():
    """Disable the gait and park the PCA9685 servos at their centers."""
    for target in servo_params:
        servo_params[target]['enabled'] = False
    for target, srv in (('S1', servo_0), ('S2', servo_1), ('S3', servo_2)):
        if srv is not None:
            try:
                srv.angle = servo_params[target]['center']
            except Exception:
                pass

def online_pcbs():
    return [p["node"] for p in telemetry_data["pcbs"] if p["status"] == "ok"]

def servo_reply(action):
    """Run a PCB servo command and report why it failed, if it did."""
    try:
        action()
    except ServoError as e:
        print(f"PCB servo command failed: {e}")
        return jsonify({"status": "error", "message": str(e)}), 500
    return jsonify({"status": "success"})

@app.route('/api/pcb/<action>', methods=['POST'])
def pcb_action(action):
    """Commands for the Fish Lite PCBs' servos: {"nodes": [1, 2]}, plus x_L / gain for "set"."""
    check_auth()
    data = request.get_json(silent=True) or {}
    nodes = data.get("nodes")
    if not isinstance(nodes, list) or not nodes or any(n not in can_imu.nodes for n in nodes):
        return jsonify({"status": "error", "message": "unknown PCB"}), 400
    nodes = sorted(set(nodes))
    if action == "set":
        try:
            for n in nodes:
                pcb_servos.set(n, data.get("x_L"), data.get("gain"))
        except (TypeError, ValueError, ServoError) as e:
            return jsonify({"status": "error", "message": str(e)}), 400
        return jsonify({"status": "success"})
    commands = {"center": pcb_servos.center, "zero": pcb_servos.zero, "start": pcb_servos.start,
                "hold": pcb_servos.stop, "release": pcb_servos.release}
    if action not in commands:
        abort(404)
    return servo_reply(lambda: commands[action](nodes))

def cmd_reply(ok, output):
    return jsonify({"ok": ok, "output": output}), (200 if ok else 500)

@app.route('/api/record/status')
def record_status():
    check_auth()
    ok, _ = run_cmd(["systemctl", "is-active", "--quiet", "cam-record"])
    return jsonify({"active": ok})

@app.route('/api/record/start', methods=['POST'])
def record_start():
    check_auth()
    return cmd_reply(*run_cmd(["sudo", "-n", "systemctl", "start", "cam-record"]))

@app.route('/api/record/stop', methods=['POST'])
def record_stop():
    check_auth()
    return cmd_reply(*run_cmd(["sudo", "-n", "systemctl", "stop", "cam-record"]))

@app.route('/api/preflight')
def preflight():
    """Everything the pre-flight panel's System Check shows.
    Only something to swim with is required: the servo driver or a Fish Lite PCB."""
    check_auth()
    checks = []
    def add(cid, label, ok, detail, required=False):
        checks.append({"id": cid, "label": label, "ok": bool(ok), "detail": detail, "required": required})

    add("servo", "Servo driver (PCA9685)", servo_0 is not None,
        "online" if servo_0 is not None else "not answering on I2C 0x40",
        required=all(can_imu.problem(n) for n in can_imu.nodes))
    batt = telemetry_data["battery"]
    batt_ok = ina219 is not None and batt["voltage"] != "N/A"
    add("battery", "Battery monitor (INA219)", batt_ok,
        f"{batt['voltage']} V, {batt['percent']}%" if batt_ok else "not answering on I2C 0x42/0x43")
    add("imu", "IMU (BMI270)", sensors.imu is not None,
        "online" if sensors.imu is not None else "not answering on I2C 0x68")
    bend = telemetry_data["bend"]
    add("flex", "Flex sensors (ADS1115)", sensors.flex is not None,
        f"S1 {bend['sensor1']}, S2 {bend['sensor2']}" if sensors.flex is not None else "not answering on I2C 0x48")
    sonar = telemetry_data["sonar"]
    add("sonar", "Ultrasonic (SEN0598)", sonar["status"] == "ok",
        f"{sonar['distance_mm']} mm" if sonar["status"] == "ok" else sonar["status"])
    for pcb in telemetry_data["pcbs"]:
        add(f"can{pcb['node']}", f"Fish Lite PCB {pcb['node']} (CAN)", pcb["status"] == "ok", pcb["detail"])
    svc_ok, svc_out = run_cmd(["systemctl", "is-active", "mediamtx"], timeout=3)
    add("camera_service", "Camera service (mediamtx)", svc_ok, svc_out or ("active" if svc_ok else "not running"))
    add("camera_stream", "Camera stream", *camera_stream_ready())
    try:
        pathlib.Path(REC_DIR).mkdir(parents=True, exist_ok=True)
        free_gb = shutil.disk_usage(REC_DIR).free / 1e9
        add("disk", "Free space for recordings", free_gb >= 1.0, f"{free_gb:.1f} GB free")
    except OSError as e:
        add("disk", "Free space for recordings", False, str(e))

    return jsonify({"checks": checks, "ready": all(c["ok"] for c in checks if c["required"])})

@app.route('/api/system/<action>', methods=['POST'])
def system_action(action):
    check_auth()
    cmd = SYSTEM_ACTIONS.get(action)
    if cmd is None:
        abort(404)
    if action not in DEFERRED_ACTIONS:
        return cmd_reply(*run_cmd(cmd, timeout=20))

    # Check sudo will allow it now, while the error can still be shown in the browser
    allowed, out = run_cmd(["sudo", "-n", "-l"] + cmd[2:])
    if not allowed:
        return cmd_reply(False, "sudo refused (re-run setup.sh to install /etc/sudoers.d/bass): " + out)
    center_all()
    try:
        pcb_servos.stop()
    except ServoError as e:
        print(e)        # still go ahead: without setpoints the PCBs hold by themselves
    if action in ("reboot", "shutdown"):
        run_cmd(["sudo", "-n", "systemctl", "stop", "cam-record"])    # close the recording file cleanly
    threading.Timer(0.5, lambda: subprocess.Popen(cmd)).start()
    return cmd_reply(True, {"restart-app": "Restarting app...", "reboot": "Rebooting...",
                            "shutdown": "Shutting down..."}[action])

@app.route('/api/logs/<unit>')
def show_logs(unit):
    check_auth()
    if unit not in LOG_UNITS:
        abort(404)
    ok, out = run_cmd(["sudo", "-n", "journalctl", "-u", unit, "-n", "80", "--no-pager"])
    return jsonify({"ok": ok, "unit": unit, "log": out})

@app.route('/api/files')
def list_files():
    check_auth()
    pathlib.Path(REC_DIR).mkdir(parents=True, exist_ok=True)
    items = []
    for name in sorted(os.listdir(REC_DIR), reverse=True):
        p = os.path.join(REC_DIR, name)
        if os.path.isfile(p) and not name.startswith('.'):
            st = os.stat(p)
            items.append({
                "name": name,
                "size_mb": round(st.st_size / 1024 / 1024, 2),
                "mtime": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(st.st_mtime))
            })
    return jsonify({"files": items})

@app.route('/api/files/download/<path:name>')
def download_file(name):
    check_auth()
    return send_from_directory(REC_DIR, name, as_attachment=True)

@app.route('/api/files/delete', methods=['POST'])
def delete_file():
    check_auth()
    name = request.json.get("name", "")
    p = os.path.join(REC_DIR, name)
    if not os.path.abspath(p).startswith(os.path.abspath(REC_DIR)):
        abort(400)
    if os.path.exists(p):
        os.remove(p)
    return jsonify({"ok": True})

HTML_TEMPLATE = """
<!DOCTYPE html>
<html>
<head>
    <title>Telemetry</title>
    <style>
        body { font-family: Arial, sans-serif; background-color: #FFFFFF; color: #000000; margin: 0; padding: 20px; }
        h1 { font-size: 24px; font-weight: bold; border-bottom: 2px solid #D0D0D0; padding-bottom: 10px; margin-bottom: 20px; }
        h2 { font-size: 16px; font-weight: bold; background-color: #F0F0F0; padding: 5px 10px; border: 1px solid #D0D0D0; margin-top: 0; }
        .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 20px; }
        .card { border: 1px solid #D0D0D0; padding: 15px; background-color: #FAFAFA; }
        table { width: 100%; border-collapse: collapse; margin-bottom: 15px; font-family: 'Courier New', Courier, monospace; font-size: 14px; }
        th, td { border: 1px solid #D0D0D0; padding: 4px 8px; text-align: right; }
        th { background-color: #E8E8E8; text-align: center; }
        .row-label { font-family: Arial, sans-serif; font-weight: bold; text-align: left; background-color: #F8F8F8;}
        .scene-container { display: flex; justify-content: space-around; margin-bottom: 20px; }
        .scene { width: 100px; height: 100px; perspective: 400px; }
        .cube { width: 100%; height: 100%; position: relative; transform-style: preserve-3d; transform: translateZ(-50px); }
        .cube__face { position: absolute; width: 100px; height: 100px; border: 1px solid #0000FF; background: rgba(0, 0, 255, 0.1); font-size: 12px; display: flex; align-items: center; justify-content: center; }
        .cube__face--front  { transform: rotateY(  0deg) translateZ(50px); }
        .cube__face--right  { transform: rotateY( 90deg) translateZ(50px); }
        .cube__face--back   { transform: rotateY(180deg) translateZ(50px); }
        .cube__face--left   { transform: rotateY(-90deg) translateZ(50px); }
        .cube__face--top    { transform: rotateX( 90deg) translateZ(50px); }
        .cube__face--bottom { transform: rotateX(-90deg) translateZ(50px); }
        .imu-label { text-align: center; font-weight: bold; margin-top: 5px; font-size: 12px; }
        .compass-wrapper { display: flex; align-items: center; justify-content: center; margin-bottom: 20px; }
        .compass-circle { width: 80px; height: 80px; border: 2px solid #000; border-radius: 50%; position: relative; background: #FFF; }
        .compass-circle::before { content: 'N'; position: absolute; top: 2px; left: 50%; transform: translateX(-50%); font-size: 10px; font-weight: bold;}
        .compass-needle { width: 2px; height: 90%; background: linear-gradient(to bottom, #FF0000 50%, #000000 50%); position: absolute; top: 5%; left: calc(50% - 1px); transform-origin: center; transition: transform 0.1s linear;}
        .camera-placeholder { background-color: #1a1a1a; width: 100%; height: 240px; display: flex; align-items: center; justify-content: center; border: 1px solid #A0A0A0; margin-bottom: 25px; box-shadow: inset 0 0 10px #000; }
        .camera-text { color: #ff4444; font-family: 'Courier New', Courier, monospace; font-size: 16px; font-weight: bold; letter-spacing: 2px; }
        .control-group { margin-bottom: 20px; border: 1px solid #E0E0E0; padding: 10px; background: #FFF; }
        button { border: 1px solid #A0A0A0; padding: 5px 15px; cursor: pointer; background-color: #E8E8E8; font-size: 14px; font-family: Arial; }
        button:hover { background-color: #D8D8D8; }
        .btn-on { background-color: #D0FFD0; border-color: #00A000; }
        .btn-off { background-color: #FFD0D0; border-color: #A00000; }
        .slider-row { display: flex; align-items: center; margin: 10px 0; font-size: 14px; }
        .slider-row label { width: 130px; }
        input[type=range] { flex-grow: 1; margin: 0 10px; }
        .val-display { width: 35px; text-align: right; font-family: monospace; }
        canvas { background-color: #FFF; border: 1px solid #D0D0D0; display: block; margin: 10px 0; width: 100%; height: 100px; }
        /* pre-flight panel */
        .pf-steps { list-style: none; padding: 0; margin: 0 0 10px 0; display: grid; grid-template-columns: repeat(5, 1fr); gap: 10px; }
        .pf-step { border: 1px solid #D0D0D0; padding: 8px; background: #FFF; font-size: 13px; }
        .pf-step.locked { opacity: 0.45; pointer-events: none; }
        .pf-step.active { border: 2px solid #0000FF; }
        .pf-step.done { border-color: #00A000; background: #F0FFF0; }
        .pf-step p { margin: 6px 0; color: #444; }
        .pf-step button { margin: 3px 0; }
        .pf-mark { display: inline-block; width: 20px; height: 20px; border-radius: 50%; background: #E8E8E8; text-align: center; line-height: 20px; font-weight: bold; margin-right: 6px; }
        .pf-step.done .pf-mark { background: #00A000; color: #FFF; }
        .pf-ok { color: #00A000; font-weight: bold; }
        .pf-bad { color: #A00000; font-weight: bold; }
        .pf-warn { color: #B06000; font-weight: bold; }
        .btn-stop { background-color: #FFD0D0; border-color: #A00000; color: #A00000; font-weight: bold; padding: 6px 20px; }
        .pf-system { font-size: 13px; display: flex; flex-wrap: wrap; gap: 6px; align-items: center; border-top: 1px solid #E0E0E0; padding-top: 8px; }
        #log_view { display: none; max-height: 260px; overflow: auto; background: #1a1a1a; color: #DDD; font-size: 12px; padding: 8px; white-space: pre-wrap; margin: 8px 0 0 0; }
        @media (max-width: 900px) { .pf-steps { grid-template-columns: 1fr; } }
    </style>
</head>
<body>
    <div style="position: absolute; top: 20px; right: 20px; text-align: right; font-family: monospace; font-size: 16px; background: #F8F8F8; padding: 5px 10px; border: 1px solid #D0D0D0;">
        <strong>UPS BATTERY:</strong> <span id="batt_display" style="font-weight: bold;">Checking...</span>
    </div>

    <h1>Telemetry</h1>

    <div class="card" id="preflight" style="margin-bottom: 20px;">
        <h2 style="display:flex; justify-content:space-between; align-items:center;">
            <span>Pre-flight Setup</span>
            <span>
                <button onclick="pfReset()" style="font-size:12px; padding:3px 8px;">Restart Sequence</button>
                <button class="btn-stop" onclick="safeStop()">&#9632; STOP (Safe)</button>
            </span>
        </h2>
        <ol class="pf-steps">
            <li class="pf-step active" id="pf1">
                <div><span class="pf-mark" id="pf1_mark">1</span><strong>System Check</strong></div>
                <p>Checks every board, the camera and disk space. Re-checks every 5 s.</p>
                <button onclick="pfCheck()">Run Check</button>
                <button id="pf1_next" onclick="pfGo(2)" disabled>Continue</button>
            </li>
            <li class="pf-step locked" id="pf2">
                <div><span class="pf-mark" id="pf2_mark">2</span><strong>Center &amp; Align</strong></div>
                <p>Moves all servos to center. Check the horns line up with the body.</p>
                <button onclick="pfCenter()">Center All Servos</button><br>
                <label><input type="checkbox" id="pf_aligned" onchange="pfAlignChanged()"> Horns aligned</label><br>
                <button id="pf2_next" onclick="pfGo(3)" disabled>Continue</button>
            </li>
            <li class="pf-step locked" id="pf3">
                <div><span class="pf-mark" id="pf3_mark">3</span><strong>Zero Sensors</strong></div>
                <p>Hold the body straight and still, then zero the bend sensors and the PCBs' IMUs.</p>
                <button onclick="pfTare()">Zero Now</button>
                <p id="pf_tare_vals"></p>
            </li>
            <li class="pf-step locked" id="pf4">
                <div><span class="pf-mark" id="pf4_mark">4</span><strong>Camera &amp; Recording</strong></div>
                <p>Stream: <span id="pf_cam">not checked</span></p>
                <button onclick="pfRecord(true)">Start Recording</button>
                <button onclick="pfRecord(false)">Skip</button>
            </li>
            <li class="pf-step locked" id="pf5">
                <div><span class="pf-mark" id="pf5_mark">5</span><strong>Swim</strong></div>
                <p>Starts all servos with the gait settings below.</p>
                <button class="btn-on" onclick="pfSwim()" style="font-weight:bold;">Start Swimming</button>
                <p id="pf_running" style="display:none; color:#00A000; font-weight:bold;">Running. Press STOP to end.</p>
            </li>
        </ol>
        <table id="pf_checks">
            <thead><tr><th style="text-align:left;">Check</th><th>Status</th><th>Detail</th><th>Fix</th></tr></thead>
            <tbody id="pf_checks_body"><tr><td colspan="4" style="text-align:left;">Not run yet.</td></tr></tbody>
        </table>
        <div class="pf-system">
            <strong>System:</strong>
            <button onclick="sysAction('restart-camera')">Restart Camera</button>
            <button onclick="sysAction('restart-app')">Restart App</button>
            <button onclick="sysAction('reboot')">Reboot Pi</button>
            <button onclick="sysAction('shutdown')">Shut Down Pi</button>
            <span style="margin-left:10px;">Log:</span>
            <select id="log_unit"><option>bass</option><option>mediamtx</option><option>cam-record</option><option>bass-can</option></select>
            <button onclick="showLog()">Show Log</button>
            <span id="sys_msg" style="font-family:monospace; margin-left:10px;"></span>
        </div>
        <pre id="log_view"></pre>
    </div>

    <div class="grid">
        <div class="card">
            <h2>IMU Telemetry & Orientation</h2>
            <div class="scene-container">
                <div>
                    <div class="scene">
                        <div class="cube" id="cube1">
                            <div class="cube__face cube__face--front">BMI270</div><div class="cube__face cube__face--back"></div>
                            <div class="cube__face cube__face--right"></div><div class="cube__face cube__face--left"></div>
                            <div class="cube__face cube__face--top"></div><div class="cube__face cube__face--bottom"></div>
                        </div>
                    </div>
                    <div class="imu-label">BMI270 (on the Pi)</div>
                </div>
                {% for n in nodes %}
                <div>
                    <div class="scene">
                        <div class="cube" id="pcb{{ n }}_cube">
                            <div class="cube__face cube__face--front">PCB {{ n }}</div><div class="cube__face cube__face--back"></div>
                            <div class="cube__face cube__face--right"></div><div class="cube__face cube__face--left"></div>
                            <div class="cube__face cube__face--top"></div><div class="cube__face cube__face--bottom"></div>
                        </div>
                    </div>
                    <div class="imu-label" id="pcb{{ n }}_label">Fish Lite {{ n }}</div>
                </div>
                {% endfor %}
                <div>
                    <div class="compass-wrapper" style="margin:0; height:100px;">
                        <div class="compass-circle"><div class="compass-needle" id="mag_needle"></div></div>
                    </div>
                    <div class="imu-label">Heading: <span id="heading_val">0.0</span>&deg;</div>
                </div>
            </div>

            <h2>Real-time Acceleration Trace</h2>
            <div style="font-family:monospace; font-size:12px; margin-bottom:5px;">
                <strong>BMI270 (solid):</strong> <span style="color:#FF0000; font-weight:bold;">X</span> | <span style="color:#00A000; font-weight:bold;">Y</span> | <span style="color:#0000FF; font-weight:bold;">Z</span>
                {% for n in nodes %}<br><strong>Fish Lite {{ n }} ({{ ['dashed', 'dotted', 'dash-dot'][loop.index0 % 3] }}):</strong> <span style="color:#FF8888; font-weight:bold;">X</span> | <span style="color:#33CC33; font-weight:bold;">Y</span> | <span style="color:#8888FF; font-weight:bold;">Z</span>{% endfor %}
            </div>
            <canvas id="accelCanvas" style="height: 120px;"></canvas>

            <table>
                <tr><th colspan="4">BMI270 Data Stream | Temp: <span id="t1_temp">0.0</span>&deg;C</th></tr>
                <tr><th>Vector</th><th>X</th><th>Y</th><th>Z</th></tr>
                <tr><td class="row-label">Accel (m/s&sup2;)</td><td id="t1_ax">0</td><td id="t1_ay">0</td><td id="t1_az">0</td></tr>
                <tr><td class="row-label">Gyro (dps)</td><td id="t1_gx">0</td><td id="t1_gy">0</td><td id="t1_gz">0</td></tr>
                <tr><td class="row-label">Mag (none on BMI270)</td><td id="t1_mx">0</td><td id="t1_my">0</td><td id="t1_mz">0</td></tr>
            </table>

            {% for n in nodes %}
            <table>
                <tr><th colspan="4">Fish Lite {{ n }} Data Stream (CAN) | <span id="pcb{{ n }}_status">offline</span></th></tr>
                <tr><th>Vector</th><th>X</th><th>Y</th><th>Z</th></tr>
                <tr><td class="row-label">Accel (m/s&sup2;)</td><td id="pcb{{ n }}_ax">0</td><td id="pcb{{ n }}_ay">0</td><td id="pcb{{ n }}_az">0</td></tr>
                <tr><td class="row-label">Gyro (dps)</td><td id="pcb{{ n }}_gx">0</td><td id="pcb{{ n }}_gy">0</td><td id="pcb{{ n }}_gz">0</td></tr>
                <tr><td class="row-label">Roll / Pitch / Yaw (&deg;)</td><td id="pcb{{ n }}_roll">0</td><td id="pcb{{ n }}_pitch">0</td><td id="pcb{{ n }}_yaw">0</td></tr>
                <tr><td class="row-label">Bend (raw / neutral / change)</td><td id="pcb{{ n }}_bend_raw">--</td><td id="pcb{{ n }}_bend_neutral">--</td><td id="pcb{{ n }}_bend_change">--</td></tr>
                <tr><td class="row-label">Temperature / Humidity</td><td id="pcb{{ n }}_temp">--</td><td id="pcb{{ n }}_hum">--</td><td></td></tr>
                <tr><td class="row-label">Servo (state / target / output)</td><td id="pcb{{ n }}_srv_state">--</td><td id="pcb{{ n }}_srv_target">--</td><td id="pcb{{ n }}_srv_out">--</td></tr>
            </table>
            {% endfor %}

            <h2>Bend Sensor Deflection</h2>
            <div style="font-family:monospace; font-size:14px; margin-bottom:5px; display:flex; justify-content:space-between; align-items:center;">
                <div><span id="bend_src">Pi sensors</span>: <span id="b1_val">0</span> | <span id="b2_val">0</span></div>
                <button onclick="tareClicked()" style="padding: 2px 8px; font-size:12px;">Set Center (Tare)</button>
            </div>
            <div class="slider-row" style="font-size:12px; margin: 5px 0;">
                <label style="width: 100px;">Pos Sensitivity</label>
                <input type="range" id="sens_pos" min="1" max="1000" value="80" oninput="document.getElementById('sens_pos_val').innerText=this.value">
                <span class="val-display" id="sens_pos_val">80</span>
            </div>
            <div class="slider-row" style="font-size:12px; margin: 5px 0;">
                <label style="width: 100px;">Neg Sensitivity</label>
                <input type="range" id="sens_neg" min="1" max="1000" value="160" oninput="document.getElementById('sens_neg_val').innerText=this.value">
                <span class="val-display" id="sens_neg_val">160</span>
            </div>
            <canvas id="bendCanvas" style="height: 220px;"></canvas>

            <h2>Ultrasonic Distance (SEN0598)</h2>
            <div style="font-family:monospace; font-size:14px; margin-bottom:5px;">
                Distance: <span id="sonar_val">--</span> | Status: <span id="sonar_status">offline</span>
            </div>
            <canvas id="sonarCanvas" style="height: 120px;"></canvas>
        </div>

        <div class="card">
            <h2>Forward Camera Feed</h2>
            <iframe
                id="camStream"
                style="width:100%;height:300px;border:none;border-radius:4px;background:#000;"
                allowfullscreen>
            </iframe>
            <div style="font-size:.85rem;color:#666;margin-bottom:8px;">Stream: WebRTC via MediaMTX | <span id="streamStatus" style="color:#137a1d">Connected</span></div>

            <div style="display: flex; gap: 10px; margin-bottom: 25px;">
                <button id="record_btn" style="flex: 1; border-color: #A00000; color: #A00000; font-weight: bold;" onclick="startRecording()">&#9679; Start Recording</button>
                <button id="stop_btn" style="flex: 1; border-color: #A00000; color: #A00000; font-weight: bold;" onclick="stopRecording()">&#9632; Stop Recording</button>
                <span id="statusText" style="margin-left:auto; font-family:monospace; align-self:center; color:#c21f1f;">Status: IDLE</span>
            </div>
            <h2 style="margin-top:20px;">Recordings <button onclick="refreshFiles()" style="font-size:12px; padding:3px 8px; margin-left:10px;">Refresh List</button></h2>
            <span style="font-size:.85rem; font-family:monospace;">Folder: <code>{{ rec_dir }}</code></span>
            <table style="margin-top:8px;">
                <thead><tr><th style="text-align:left;">File</th><th>Size (MB)</th><th>Modified</th><th>Actions</th></tr></thead>
                <tbody id="filesBody"><tr><td colspan="4">Loading...</td></tr></tbody>
            </table>

            <h2>Anguilliform Kinematics (Eq. 2)</h2>
            <div class="control-group">
                <div class="slider-row">
                    <label>Tail Amp. (&deg;)</label>
                    <input type="range" id="gait_amp" min="10" max="90" value="45" oninput="updateGait()">
                    <span class="val-display" id="gait_amp_val">45</span>
                </div>
                <div class="slider-row">
                    <label>Frequency (Hz)</label>
                    <input type="range" id="gait_freq" min="0.1" max="5.0" step="0.1" value="1.0" oninput="updateGait()">
                    <span class="val-display" id="gait_freq_val">1.0</span>
                </div>
                <div class="slider-row">
                    <label>Wavelength (&lambda;/L)</label>
                    <input type="range" id="gait_lam" min="0.5" max="3.0" step="0.1" value="1.0" oninput="updateGait()">
                    <span class="val-display" id="gait_lam_val">1.0</span>
                </div>
                <div class="slider-row">
                    <label>Hardware Gain</label>
                    <input type="range" id="gait_gain" min="0.1" max="5.0" step="0.1" value="2.0" oninput="updateGait()">
                    <span class="val-display" id="gait_gain_val">2.0</span>
                </div>
                <canvas id="bodyWaveCanvas" style="height: 180px;"></canvas>
            </div>

            <h3 style="font-size:14px; margin-bottom:5px; border-bottom: 1px solid #CCC; padding-bottom:3px;">Actuator Configurations</h3>

            <button onclick="centerAllServos()" style="width: 100%; border-color: #0000FF; color: #0000FF; font-weight: bold; margin-bottom: 15px; padding: 10px; background-color: #E8E8FF;">
                Lock All Servos to Center (For Hardware Alignment)
            </button>

            <div class="control-group">
                <div style="display:flex; justify-content:space-between; align-items:center;">
                    <strong>Servo 1 (Channel 0)</strong>
                    <button id="s1_power_btn" class="btn-off" onclick="togglePower('S1')">Power: OFF</button>
                </div>
                <div class="slider-row">
                    <label>Body Position (x/L)</label>
                    <input type="range" id="s1_pos" min="0" max="1" step="0.05" value="0.3" oninput="updateServoPos('S1', this.value)">
                    <span class="val-display" id="s1_pos_val">0.30</span>
                </div>
                <div class="slider-row">
                    <label>Servo Gain</label>
                    <input type="range" id="s1_gain" min="0.1" max="5.0" step="0.1" value="1.0" oninput="updateServoGain('S1', this.value)">
                    <span class="val-display" id="s1_gain_val">1.0</span>
                </div>
            </div>

            <div class="control-group">
                <div style="display:flex; justify-content:space-between; align-items:center;">
                    <strong>Servo 2 (Channel 1)</strong>
                    <button id="s2_power_btn" class="btn-off" onclick="togglePower('S2')">Power: OFF</button>
                </div>
                <div class="slider-row">
                    <label>Body Position (x/L)</label>
                    <input type="range" id="s2_pos" min="0" max="1" step="0.05" value="0.7" oninput="updateServoPos('S2', this.value)">
                    <span class="val-display" id="s2_pos_val">0.70</span>
                </div>
                <div class="slider-row">
                    <label>Servo Gain</label>
                    <input type="range" id="s2_gain" min="0.1" max="5.0" step="0.1" value="1.0" oninput="updateServoGain('S2', this.value)">
                    <span class="val-display" id="s2_gain_val">1.0</span>
                </div>
            </div>

            <div class="control-group">
                <div style="display:flex; justify-content:space-between; align-items:center;">
                    <strong>Servo 3 (Channel 2)</strong>
                    <button id="s3_power_btn" class="btn-off" onclick="togglePower('S3')">Power: OFF</button>
                </div>
                <div class="slider-row">
                    <label>Body Position (x/L)</label>
                    <input type="range" id="s3_pos" min="0" max="1" step="0.05" value="1.0" oninput="updateServoPos('S3', this.value)">
                    <span class="val-display" id="s3_pos_val">1.00</span>
                </div>
                <div class="slider-row">
                    <label>Servo Gain</label>
                    <input type="range" id="s3_gain" min="0.1" max="5.0" step="0.1" value="1.0" oninput="updateServoGain('S3', this.value)">
                    <span class="val-display" id="s3_gain_val">1.0</span>
                </div>
            </div>

            {% for n in nodes %}
            <div class="control-group">
                <div style="display:flex; justify-content:space-between; align-items:center;">
                    <strong>Fish Lite {{ n }} servo (CAN)</strong>
                    <button id="pcb{{ n }}_run_btn" class="btn-off" onclick="pcbToggle({{ n }})">Moving: OFF</button>
                </div>
                <div style="margin: 8px 0;">
                    <button onclick="pcbCommand('center', [{{ n }}])">Center</button>
                    <button onclick="pcbCommand('zero', [{{ n }}])">Zero Sensors</button>
                    <button onclick="pcbCommand('release', [{{ n }}])" title="Servo signal off: no holding force">Release</button>
                    <span id="pcb{{ n }}_swing" style="font-family:monospace; font-size:12px; margin-left:6px;"></span>
                </div>
                <div class="slider-row">
                    <label>Body Position (x/L)</label>
                    <input type="range" min="0" max="1" step="0.05" value="{{ pcb_settings[n].x_L }}" oninput="pcbSet({{ n }}, 'x_L', this)">
                    <span class="val-display">{{ '%.2f' % pcb_settings[n].x_L }}</span>
                </div>
                <div class="slider-row">
                    <label>Servo Gain</label>
                    <input type="range" min="0.1" max="5.0" step="0.1" value="{{ pcb_settings[n].gain }}" oninput="pcbSet({{ n }}, 'gain', this)">
                    <span class="val-display">{{ '%.1f' % pcb_settings[n].gain }}</span>
                </div>
            </div>
            {% endfor %}
            <p id="pcb_servo_error" class="pf-bad" style="font-size:13px;"></p>

            <h3 style="font-size:14px; margin-bottom:5px; border-bottom: 1px solid #CCC; padding-bottom:3px;">PCA9685 PWM Signal (50Hz / 20ms Period)</h3>
            <canvas id="pwmCanvas" style="height: 120px;"></canvas>
        </div>
    </div>

    <script>
        let servosEnabled = { 'S1': false, 'S2': false, 'S3': false };
        let latestData = null;
        let accelHistory = [];
        let sonarHistory = [];
        let b1_center = 512;
        let b2_center = 512;

        setInterval(() => {
            fetch('/api/telemetry')
                .then(response => response.json())
                .then(data => {
                    latestData = data;
                    accelHistory.push({
                        bmi: data.imu1,
                        pcbs: data.pcbs.map(p => p.status === 'ok' ? p : null)    // null = gap in the trace
                    });
                    if (accelHistory.length > 100) accelHistory.shift();
                    sonarHistory.push(data.sonar.status === 'ok' ? data.sonar.distance_mm : null);
                    if (sonarHistory.length > 100) sonarHistory.shift();
                });
        }, 100);

        setInterval(() => {
            if(!latestData) return;
            document.getElementById('t1_ax').innerText = latestData.imu1.accX.toFixed(1);
            document.getElementById('t1_ay').innerText = latestData.imu1.accY.toFixed(1);
            document.getElementById('t1_az').innerText = latestData.imu1.accZ.toFixed(1);
            document.getElementById('t1_gx').innerText = latestData.imu1.gyrX.toFixed(1);
            document.getElementById('t1_gy').innerText = latestData.imu1.gyrY.toFixed(1);
            document.getElementById('t1_gz').innerText = latestData.imu1.gyrZ.toFixed(1);
            document.getElementById('t1_mx').innerText = latestData.imu1.magX.toFixed(1);
            document.getElementById('t1_my').innerText = latestData.imu1.magY.toFixed(1);
            document.getElementById('t1_mz').innerText = latestData.imu1.magZ.toFixed(1);
            document.getElementById('t1_temp').innerText = latestData.imu1.temp.toFixed(1);
            for (const pcb of latestData.pcbs) {
                const ok = pcb.status === 'ok', el = id => document.getElementById(`pcb${pcb.node}_${id}`);
                const cells = { ax: 'accX', ay: 'accY', az: 'accZ', gx: 'gyrX', gy: 'gyrY', gz: 'gyrZ',
                                roll: 'roll', pitch: 'pitch', yaw: 'yaw' };
                for (const id in cells) el(id).innerText = ok && pcb.imu ? pcb[cells[id]].toFixed(1) : '--';
                const bend = ok && pcb.bend, servo = ok && pcb.servo;
                el('bend_raw').innerText = bend ? bend.raw : '--';
                el('bend_neutral').innerText = bend && bend.zeroed ? bend.neutral : '--';
                el('bend_change').innerText = bend ? (bend.zeroed ? bend.raw - bend.neutral : 'not zeroed') : '--';
                el('temp').innerText = ok && pcb.temperature !== null ? pcb.temperature.toFixed(1) + ' \u00b0C' : '--';
                el('hum').innerText = ok && pcb.humidity !== null ? pcb.humidity.toFixed(1) + ' %' : '--';
                el('srv_state').innerText = servo ? (servo.fault ? 'FAULT' : servo.state) : '--';
                el('srv_state').style.color = servo && servo.fault ? '#A00000' : '';
                el('srv_target').innerText = servo ? servo.target_us + ' us' : '--';
                el('srv_out').innerText = servo && servo.output_us !== null ? servo.output_us + ' us' : '--';
                const moving = latestData.pcb_servos.running.includes(pcb.node), swing = latestData.pcb_servos.swing[pcb.node];
                el('run_btn').innerText = moving ? 'Moving: ON' : 'Moving: OFF';
                el('run_btn').className = moving ? 'btn-on' : 'btn-off';
                el('swing').innerText = `swing \u00b1${swing.us} us` + (swing.limited ? ' (limit)' : '');
                el('status').innerText = pcb.detail;
                el('status').style.color = ok ? '#00A000' : '#A00000';
                el('label').innerText = `Fish Lite ${pcb.node}` + (ok ? '' : ` (${pcb.status})`);
            }
            document.getElementById('pcb_servo_error').innerText = latestData.pcb_servos.error;
            const bendNow = bendReadings();
            document.getElementById('bend_src').innerText = bendNow.source;
            document.getElementById('b1_val').innerText = bendNow.text[0];
            document.getElementById('b2_val').innerText = bendNow.text[1];
            const sonar = latestData.sonar;
            const sonarStatus = document.getElementById('sonar_status');
            sonarStatus.innerText = sonar.status;
            sonarStatus.style.color = sonar.status === 'ok' ? '#00A000' : '#A00000';
            if (sonar.status !== 'ok') {
                document.getElementById('sonar_val').innerText = '--';
            } else if (sonar.distance_mm === 0) {
                document.getElementById('sonar_val').innerText = '0 mm (no echo - sensor must be underwater)';
            } else {
                document.getElementById('sonar_val').innerText = `${sonar.distance_mm} mm (${(sonar.distance_mm / 10).toFixed(1)} cm)`;
            }
            if (latestData.battery.voltage === "N/A") {
                document.getElementById('batt_display').innerText = "Data Not Available";
                document.getElementById('batt_display').style.color = "#A00000";
            } else {
                document.getElementById('batt_display').innerHTML = `<span style="color: #00A000;">${latestData.battery.voltage}V</span> | <span style="color: #0000FF;">${latestData.battery.percent}%</span>`;
                document.getElementById('batt_display').style.color = "";
            }
        }, 500);

        function animate() {
            let timeVar = performance.now() / 1000;
            if (latestData) {
                document.getElementById('cube1').style.transform = `translateZ(-50px) rotateX(${-latestData.imu1.pitch}deg) rotateY(${latestData.imu1.yaw}deg) rotateZ(${latestData.imu1.roll}deg)`;
                for (const p of latestData.pcbs) {
                    document.getElementById(`pcb${p.node}_cube`).style.transform = `translateZ(-50px) rotateX(${-p.pitch}deg) rotateY(${p.yaw}deg) rotateZ(${p.roll}deg)`;
                }
                let magHeading = Math.atan2(latestData.imu1.magY, latestData.imu1.magX) * (180 / Math.PI);
                let displayHeading = (magHeading + 360) % 360;
                document.getElementById('mag_needle').style.transform = `rotate(${magHeading + 90}deg)`;
                document.getElementById('heading_val').innerText = displayHeading.toFixed(1);
                drawBendAnimation(...bendReadings().diff);
                drawAccelTrace();
                drawSonarTrace();
            }
            drawBodyWave(timeVar);
            drawPWM();
            requestAnimationFrame(animate);
        }

        function onlinePcbs() {
            return latestData ? latestData.pcbs.filter(p => p.status === 'ok').map(p => p.node) : [];
        }

        // The Pi's own flex sensors if they're connected, otherwise the first two PCBs' bend sensors.
        // diff is the change from straight on the 0-1023 scale (the PCBs send 0-4095).
        function bendReadings() {
            const b = latestData.bend, pcbs = latestData.pcbs.filter(p => p.status === 'ok' && p.bend).slice(0, 2);
            if (b.online || !pcbs.length)
                return { source: 'S1 | S2 ADC', text: [b.sensor1, b.sensor2], diff: [b.sensor1 - b1_center, b.sensor2 - b2_center] };
            const change = p => p && p.bend.zeroed ? (p.bend.raw - p.bend.neutral) / 4 : 0;
            const text = p => p ? (p.bend.zeroed ? String(p.bend.raw) : p.bend.raw + ' (not zeroed)') : '--';
            return { source: 'Fish Lite ' + pcbs.map(p => p.node).join(' | '), text: [text(pcbs[0]), text(pcbs[1])],
                     diff: [change(pcbs[0]), change(pcbs[1])] };
        }

        function tareBend() {
            if(latestData) {
                b1_center = latestData.bend.sensor1;
                b2_center = latestData.bend.sensor2;
            }
        }

        function tareClicked() {
            tareBend();
            const nodes = onlinePcbs();
            if (nodes.length && !latestData.bend.online) pcbCommand('zero', nodes);    // the PCBs keep their own neutral
        }

        function drawBendAnimation(diff1, diff2) {
            const cvs = document.getElementById('bendCanvas');
            cvs.width = cvs.clientWidth; cvs.height = cvs.clientHeight;
            const ctx = cvs.getContext('2d');
            ctx.strokeStyle = '#E0E0E0'; ctx.lineWidth = 1;
            for(let i=0; i<cvs.width; i+=20) { ctx.beginPath(); ctx.moveTo(i,0); ctx.lineTo(i,cvs.height); ctx.stroke(); }
            for(let i=0; i<cvs.height; i+=20) { ctx.beginPath(); ctx.moveTo(0,i); ctx.lineTo(cvs.width,i); ctx.stroke(); }
            let sensPos = parseFloat(document.getElementById('sens_pos').value);
            let sensNeg = parseFloat(document.getElementById('sens_neg').value);
            let sens1 = (diff1 > 0) ? sensPos : sensNeg;
            let sens2 = (diff2 > 0) ? sensPos : sensNeg;
            let a1 = (diff1 / sens1) * (Math.PI / 3);
            let a2 = (diff2 / sens2) * (Math.PI / 3);
            a1 = Math.max(-Math.PI/3, Math.min(Math.PI/3, a1));
            a2 = Math.max(-Math.PI/3, Math.min(Math.PI/3, a2));
            let sX = cvs.width * 0.1; let sY = cvs.height / 2; let seg = cvs.width * 0.35;
            let x1 = sX + seg * Math.cos(a1); let y1 = sY + seg * Math.sin(a1);
            let x2 = x1 + seg * Math.cos(a1+a2); let y2 = y1 + seg * Math.sin(a1+a2);
            ctx.strokeStyle = '#0000FF'; ctx.lineWidth = 6; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
            ctx.beginPath(); ctx.moveTo(sX, sY);
            ctx.bezierCurveTo(sX + seg * 0.5, sY, x1 - seg * 0.5 * Math.cos(a1), y1 - seg * 0.5 * Math.sin(a1), x1, y1);
            ctx.bezierCurveTo(x1 + seg * 0.5 * Math.cos(a1), y1 + seg * 0.5 * Math.sin(a1), x2 - seg * 0.5 * Math.cos(a1+a2), y2 - seg * 0.5 * Math.sin(a1+a2), x2, y2);
            ctx.stroke();
            ctx.fillStyle = '#FF0000';
            ctx.beginPath(); ctx.arc(sX, sY, 5, 0, Math.PI*2); ctx.fill();
            ctx.beginPath(); ctx.arc(x1, y1, 5, 0, Math.PI*2); ctx.fill();
            ctx.beginPath(); ctx.arc(x2, y2, 5, 0, Math.PI*2); ctx.fill();
        }

        function drawSonarTrace() {
            const cvs = document.getElementById('sonarCanvas');
            cvs.width = cvs.clientWidth; cvs.height = cvs.clientHeight;
            const ctx = cvs.getContext('2d');
            ctx.strokeStyle = '#E0E0E0'; ctx.lineWidth = 1;
            for(let i=0; i<cvs.width; i+=20) { ctx.beginPath(); ctx.moveTo(i,0); ctx.lineTo(i,cvs.height); ctx.stroke(); }
            for(let i=0; i<cvs.height; i+=20) { ctx.beginPath(); ctx.moveTo(0,i); ctx.lineTo(cvs.width,i); ctx.stroke(); }
            const maxMm = 3000;    // sensor range is 20-3000 mm
            const stepX = cvs.width / 100;
            ctx.fillStyle = '#666'; ctx.font = '11px monospace';
            ctx.fillText('3 m', 4, 12); ctx.fillText('0', 4, cvs.height - 4);
            ctx.strokeStyle = '#008080'; ctx.lineWidth = 2; ctx.setLineDash([]);
            ctx.beginPath();
            let penDown = false;
            for(let i=0; i<sonarHistory.length; i++) {
                const mm = sonarHistory[i];
                if (mm === null) { penDown = false; continue; }    // gap while offline / no reply
                const y = cvs.height - (Math.min(mm, maxMm) / maxMm) * cvs.height;
                if (!penDown) { ctx.moveTo(i * stepX, y); penDown = true; } else ctx.lineTo(i * stepX, y);
            }
            ctx.stroke();
        }

        function drawAccelTrace() {
            const cvs = document.getElementById('accelCanvas');
            cvs.width = cvs.clientWidth; cvs.height = cvs.clientHeight;
            const ctx = cvs.getContext('2d');
            ctx.strokeStyle = '#E0E0E0'; ctx.lineWidth = 1;
            for(let i=0; i<cvs.width; i+=20) { ctx.beginPath(); ctx.moveTo(i,0); ctx.lineTo(i,cvs.height); ctx.stroke(); }
            for(let i=0; i<cvs.height; i+=20) { ctx.beginPath(); ctx.moveTo(0,i); ctx.lineTo(cvs.width,i); ctx.stroke(); }
            let midY = cvs.height / 2;
            ctx.strokeStyle = '#A0A0A0'; ctx.lineWidth = 2;
            ctx.beginPath(); ctx.moveTo(0, midY); ctx.lineTo(cvs.width, midY); ctx.stroke();
            if (accelHistory.length < 2) return;
            const maxG = 10.0;
            const stepX = cvs.width / 100;
            const drawLine = (pick, axis, color, dash) => {    // pick: history entry -> that board's readings
                ctx.strokeStyle = color; ctx.lineWidth = 2;
                ctx.setLineDash(dash);
                ctx.beginPath();
                let penDown = false;
                for(let i=0; i<accelHistory.length; i++) {
                    const board = pick(accelHistory[i]);
                    if (!board) { penDown = false; continue; }
                    let y = midY - ((board[axis] / maxG) * midY);
                    if (!penDown) { ctx.moveTo(i * stepX, y); penDown = true; } else ctx.lineTo(i * stepX, y);
                }
                ctx.stroke();
                ctx.setLineDash([]);
            };
            const drawBoard = (pick, colors, dash) => ['accX', 'accY', 'accZ'].forEach((axis, i) => drawLine(pick, axis, colors[i], dash));
            drawBoard(h => h.bmi, ['#FF0000', '#00A000', '#0000FF'], []);
            const dashes = [[7, 4], [2, 3], [8, 3, 2, 3]];    // same order as the legend
            latestData.pcbs.forEach((_, n) => drawBoard(h => h.pcbs[n], ['#FF8888', '#33CC33', '#8888FF'], dashes[n % 3]));
        }

        function drawBodyWave(timeVar) {
            const cvs = document.getElementById('bodyWaveCanvas');
            cvs.width = cvs.clientWidth; cvs.height = cvs.clientHeight;
            const ctx = cvs.getContext('2d');
            ctx.strokeStyle = '#E0E0E0'; ctx.lineWidth = 1;
            for(let i=0; i<cvs.width; i+=20) { ctx.beginPath(); ctx.moveTo(i,0); ctx.lineTo(i,cvs.height); ctx.stroke(); }
            for(let i=0; i<cvs.height; i+=20) { ctx.beginPath(); ctx.moveTo(0,i); ctx.lineTo(cvs.width,i); ctx.stroke(); }
            let midY = cvs.height / 2;
            ctx.strokeStyle = '#A0A0A0'; ctx.lineWidth = 2;
            ctx.beginPath(); ctx.moveTo(0, midY); ctx.lineTo(cvs.width, midY); ctx.stroke();
            let f = parseFloat(document.getElementById('gait_freq').value);
            let lam = parseFloat(document.getElementById('gait_lam').value);
            let maxVisScale = cvs.height / 2.5;
            const getEnvMultiplier = (x_L) => {
                let val = 0.351 * Math.sin(x_L - 1.796) + 0.359;
                return (val / 0.10972);
            };
            ctx.strokeStyle = '#FFBBBB'; ctx.lineWidth = 1; ctx.setLineDash([4, 4]);
            ctx.beginPath();
            for(let x = 0; x <= cvs.width; x+=5) {
                let envY = getEnvMultiplier(x / cvs.width) * maxVisScale;
                if(x===0) ctx.moveTo(x, midY - envY); else ctx.lineTo(x, midY - envY);
            }
            ctx.stroke();
            ctx.beginPath();
            for(let x = 0; x <= cvs.width; x+=5) {
                let envY = getEnvMultiplier(x / cvs.width) * maxVisScale;
                if(x===0) ctx.moveTo(x, midY + envY); else ctx.lineTo(x, midY + envY);
            }
            ctx.stroke();
            ctx.setLineDash([]);
            ctx.strokeStyle = '#0000FF'; ctx.lineWidth = 3;
            ctx.beginPath();
            for(let x = 0; x <= cvs.width; x+=2) {
                let x_L = x / cvs.width;
                let M = getEnvMultiplier(x_L);
                let phase = 2 * Math.PI * ((x_L / lam) - (timeVar * f));
                let y = midY - (M * Math.sin(phase) * maxVisScale);
                if(x===0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
            }
            ctx.stroke();
            let s1_xL = parseFloat(document.getElementById('s1_pos').value);
            let s2_xL = parseFloat(document.getElementById('s2_pos').value);
            let s3_xL = parseFloat(document.getElementById('s3_pos').value);
            const drawTracker = (x_L, color, isEnabled) => {
                if(!isEnabled) return;
                let x = x_L * cvs.width;
                let phase = 2 * Math.PI * ((x_L / lam) - (timeVar * f));
                let y = midY - (getEnvMultiplier(x_L) * Math.sin(phase) * maxVisScale);
                ctx.fillStyle = color;
                ctx.beginPath(); ctx.arc(x, y, 6, 0, Math.PI*2); ctx.fill();
                ctx.strokeStyle = '#000'; ctx.lineWidth = 1; ctx.stroke();
            };
            drawTracker(s1_xL, '#00FF00', servosEnabled['S1']);
            drawTracker(s2_xL, '#FF8800', servosEnabled['S2']);
            drawTracker(s3_xL, '#FF00FF', servosEnabled['S3']);
        }

        function drawPWM() {
            const cvs = document.getElementById('pwmCanvas');
            cvs.width = cvs.clientWidth; cvs.height = cvs.clientHeight;
            const ctx = cvs.getContext('2d');
            ctx.strokeStyle = '#E0E0E0'; ctx.lineWidth = 1;
            let msStep = cvs.width / 20;
            for(let i=0; i<=20; i++) {
                ctx.beginPath(); ctx.moveTo(i*msStep, 0); ctx.lineTo(i*msStep, cvs.height); ctx.stroke();
            }
            if(!latestData) return;
            let a1 = latestData.servos.servo1_pos;
            let a2 = latestData.servos.servo2_pos;
            let a3 = latestData.servos.servo3_pos;
            let pw1 = servosEnabled['S1'] ? 0.75 + (a1 / 180) * 1.5 : 0;
            let pw2 = servosEnabled['S2'] ? 0.75 + (a2 / 180) * 1.5 : 0;
            let pw3 = servosEnabled['S3'] ? 0.75 + (a3 / 180) * 1.5 : 0;
            const drawWave = (pw, color, yOffset, label) => {
                let dutyX = (pw / 20.0) * cvs.width;
                let yHigh = yOffset;
                let yLow = yOffset + 25;
                ctx.strokeStyle = color; ctx.lineWidth = 2;
                ctx.beginPath();
                ctx.moveTo(0, yLow);
                if (pw > 0) {
                    ctx.lineTo(0, yHigh);
                    ctx.lineTo(dutyX, yHigh);
                    ctx.lineTo(dutyX, yLow);
                }
                ctx.lineTo(cvs.width, yLow);
                ctx.stroke();
                ctx.fillStyle = color; ctx.font = '11px monospace';
                ctx.fillText(`${label}: ${pw > 0 ? pw.toFixed(2) + 'ms' : 'OFF'}`, 5, yHigh - 5);
            };
            drawWave(pw1, '#00A000', 10, 'S1');
            drawWave(pw2, '#FF8800', 43, 'S2');
            drawWave(pw3, '#CC00CC', 76, 'S3');
        }

        function servoButtonsOff() {
            for (const t of ['S1', 'S2', 'S3']) {
                servosEnabled[t] = false;
                const btn = document.getElementById(t.toLowerCase() + '_power_btn');
                btn.innerText = 'Power: OFF';
                btn.className = 'btn-off';
            }
        }

        async function postServo(path, body) {    // throws with the server's reason if it fails
            const r = await fetch(path, {
                method: 'POST',
                headers: { 'Content-Type': 'application/json', 'X-API-Token': TOKEN },
                body: JSON.stringify(body)
            });
            if (!r.ok) throw new Error((await r.json().catch(() => ({}))).message || 'command failed');
        }

        async function centerAllServos() {
            servoButtonsOff();
            try { await postServo('/api/command', { command: 'CENTER_ALL' }); return true; }
            catch (e) { alert('Centering failed: ' + e.message); return false; }
        }

        async function pcbCommand(action, nodes) {
            try { await postServo('/api/pcb/' + action, { nodes }); return true; }
            catch (e) { alert(`Fish Lite ${action} failed: ` + e.message); return false; }
        }

        function pcbToggle(node) {
            pcbCommand(latestData && latestData.pcb_servos.running.includes(node) ? 'hold' : 'start', [node]);
        }

        function pcbSet(node, key, slider) {
            slider.nextElementSibling.innerText = parseFloat(slider.value).toFixed(key === 'gain' ? 1 : 2);
            postServo('/api/pcb/set', { nodes: [node], [key]: parseFloat(slider.value) }).catch(e => console.error(e));
        }

        function togglePower(target) {
            servosEnabled[target] = !servosEnabled[target];
            let state = servosEnabled[target] ? 'ON' : 'OFF';
            let prefix = target.toLowerCase();
            let btn = document.getElementById(`${prefix}_power_btn`);
            btn.innerText = `Power: ${state}`;
            btn.className = servosEnabled[target] ? 'btn-on' : 'btn-off';
            fetch('/api/command', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ command: 'TOGGLE_POWER', target: target, state: state })
            });
        }

        function updateGait() {
            let amp = document.getElementById('gait_amp').value;
            let freq = document.getElementById('gait_freq').value;
            let lam = document.getElementById('gait_lam').value;
            let gain = document.getElementById('gait_gain').value;
            document.getElementById('gait_amp_val').innerText = amp;
            document.getElementById('gait_freq_val').innerText = parseFloat(freq).toFixed(1);
            document.getElementById('gait_lam_val').innerText = parseFloat(lam).toFixed(1);
            document.getElementById('gait_gain_val').innerText = parseFloat(gain).toFixed(1);
            fetch('/api/command', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ command: 'UPDATE_GAIT', amplitude: amp, frequency: freq, wavelength: lam, gain: gain })
            });
        }

        function updateServoPos(target, val) {
            let prefix = target.toLowerCase();
            document.getElementById(`${prefix}_pos_val`).innerText = parseFloat(val).toFixed(2);
            fetch('/api/command', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ command: 'UPDATE_SERVO_POS', target: target, x_L: val })
            });
        }

        function updateServoGain(target, val) {
            let prefix = target.toLowerCase();
            document.getElementById(`${prefix}_gain_val`).innerText = parseFloat(val).toFixed(1);
            fetch('/api/command', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ command: 'UPDATE_SERVO_GAIN', target: target, gain: val })
            });
        }

        let isRecording = false;
        const API_BASE = window.location.origin;
        const TOKEN = "super-secret-token";

        async function api(path, method="GET", body=null){
            let url = API_BASE + path;
            if (method==="GET") url += (path.includes("?")?"&":"?") + "_ts=" + Date.now();
            const opts = { method, headers:{"X-API-Token":TOKEN}, cache:"no-store" };
            if (body){ opts.headers["Content-Type"]="application/json"; opts.body = JSON.stringify(body); }
            const r = await fetch(url, opts);
            if (!r.ok) throw new Error(await r.text());
            return r.json();
        }

        function renderFiles(files){
            const tb = document.getElementById("filesBody");
            if (!files.length){ tb.innerHTML = `<tr><td colspan="4" style="font-size:.85rem;">No recordings found.</td></tr>`; return; }
            tb.innerHTML = "";
            for (const f of files){
                const tr = document.createElement("tr");
                tr.innerHTML = `
                    <td style="text-align:left;">${f.name}</td><td>${f.size_mb}</td><td>${f.mtime}</td>
                    <td>
                        <button onclick="downloadFile('${encodeURIComponent(f.name)}')">Download</button>
                        <button style="background:#ffeaea;" onclick="deleteFile('${encodeURIComponent(f.name)}')">Delete</button>
                    </td>`;
                tb.appendChild(tr);
            }
        }

        async function refreshFiles(){
            try{ renderFiles((await api("/api/files")).files); }
            catch{ document.getElementById("filesBody").innerHTML = `<tr><td colspan="4">Error listing files.</td></tr>`; }
        }

        async function downloadFile(nameEnc){
            const res = await fetch(`${API_BASE}/api/files/download/${nameEnc}?_ts=${Date.now()}`, {headers:{"X-API-Token":TOKEN}, cache:"no-store"});
            if (!res.ok) return alert("Download failed.");
            const blob = await res.blob(), a = document.createElement("a");
            a.href = URL.createObjectURL(blob); a.download = decodeURIComponent(nameEnc);
            document.body.appendChild(a); a.click(); a.remove();
        }

        async function deleteFile(nameEnc){
            const name = decodeURIComponent(nameEnc);
            if (!confirm(`Delete ${name}?`)) return;
            try{ await api("/api/files/delete","POST",{name}); refreshFiles(); } catch{ alert("Delete failed."); }
        }

        async function refreshStatus(){
            try{
                const j = await api("/api/record/status");
                const s = document.getElementById("statusText");
                s.textContent = "Status: " + (j.active ? "RECORDING" : "IDLE");
                s.style.color = j.active ? "#137a1d" : "#c21f1f";
            }catch{ document.getElementById("statusText").textContent = "Status: error"; }
        }

        function startRecording() {
            api("/api/record/start","POST")
                .then(() => { setTimeout(refreshStatus, 500); })
                .catch(()=>alert("Start failed"));
        }

        function stopRecording() {
            api("/api/record/stop","POST")
                .then(() => { setTimeout(refreshFiles, 1000); setTimeout(refreshStatus, 500); })
                .catch(()=>alert("Stop failed"));
        }

        // ---------- PRE-FLIGHT SEQUENCE ----------
        let pfStep = 1;              // 1-5 = current step, 6 = all done (swimming)
        let pfCentered = false;
        const PF_CAMERA_CHECKS = ['camera_service', 'camera_stream'];

        function errText(e) {
            try { return JSON.parse(e.message).output || e.message; } catch (_) { return e.message; }
        }

        function pfButton(label, onClick) {
            const b = document.createElement('button');
            b.textContent = label; b.onclick = onClick;
            b.style.fontSize = '12px'; b.style.padding = '2px 8px'; b.style.marginRight = '4px';
            return b;
        }

        function pfRender() {
            for (let i = 1; i <= 5; i++) {
                document.getElementById('pf' + i).className = 'pf-step ' + (i < pfStep ? 'done' : i === pfStep ? 'active' : 'locked');
                document.getElementById('pf' + i + '_mark').innerHTML = i < pfStep ? '&#10003;' : String(i);
            }
            document.getElementById('pf_running').style.display = pfStep > 5 ? 'block' : 'none';
        }

        function pfGo(n) {
            pfStep = n;
            pfRender();
            if (n === 4) pfCameraStatus();
        }

        function pfReset() {
            pfCentered = false;
            document.getElementById('pf_aligned').checked = false;
            document.getElementById('pf2_next').disabled = true;
            document.getElementById('pf_tare_vals').textContent = '';
            pfGo(1);
            pfCheck();
        }

        function pfShowChecks(data, err) {
            const tb = document.getElementById('pf_checks_body');
            tb.innerHTML = '';
            if (!data) {
                const tr = document.createElement('tr'), td = document.createElement('td');
                td.colSpan = 4; td.style.textAlign = 'left'; td.className = 'pf-bad'; td.textContent = err;
                tr.appendChild(td); tb.appendChild(tr);
                document.getElementById('pf1_next').disabled = true;
                return;
            }
            for (const c of data.checks) {
                const tr = document.createElement('tr');
                const status = c.ok ? 'OK' : (c.required ? 'FAIL' : 'WARN');
                [c.label, status, c.detail].forEach((txt, i) => {
                    const td = document.createElement('td');
                    td.textContent = txt;
                    if (i === 0) td.className = 'row-label';
                    if (i === 1) td.className = c.ok ? 'pf-ok' : (c.required ? 'pf-bad' : 'pf-warn');
                    tr.appendChild(td);
                });
                const fix = document.createElement('td');
                if (!c.ok) {
                    const cam = PF_CAMERA_CHECKS.includes(c.id);
                    if (cam) fix.appendChild(pfButton('Restart Camera', () => sysAction('restart-camera')));
                    fix.appendChild(pfButton('Show Log', () => showLog(cam ? 'mediamtx' : c.id.startsWith('can') ? 'bass-can' : 'bass')));
                }
                tr.appendChild(fix);
                tb.appendChild(tr);
            }
            const next = document.getElementById('pf1_next');
            const allOk = data.checks.every(c => c.ok);
            next.disabled = !data.ready;
            next.textContent = allOk ? 'Continue' : (data.ready ? 'Continue Anyway' : 'Servo Driver or PCB Required');
        }

        async function pfCheck() {
            try { pfShowChecks(await api('/api/preflight')); }
            catch (e) { pfShowChecks(null, 'Check failed: ' + errText(e)); }
        }

        async function pfCenter() {
            if (!await centerAllServos()) return;
            pfCentered = true;
            pfAlignChanged();
        }

        function pfAlignChanged() {
            document.getElementById('pf2_next').disabled = !(pfCentered && document.getElementById('pf_aligned').checked);
        }

        async function pfTare() {
            const out = document.getElementById('pf_tare_vals');
            if (!latestData) { out.textContent = 'No sensor data yet, try again.'; return; }
            const nodes = onlinePcbs();
            out.textContent = 'Zeroing, keep still...';
            if (nodes.length && !await pcbCommand('zero', nodes)) { out.textContent = 'Not zeroed. Hold it straight and still, then try again.'; return; }
            tareBend();
            out.textContent = 'Zeroed' + (nodes.length ? ': Fish Lite ' + nodes.join(', ') : `: S1 = ${b1_center}, S2 = ${b2_center}`);
            pfGo(4);
        }

        async function pfCameraStatus() {
            const el = document.getElementById('pf_cam');
            el.textContent = 'checking...'; el.className = '';
            try {
                const c = (await api('/api/preflight')).checks.find(x => x.id === 'camera_stream');
                el.textContent = c.detail; el.className = c.ok ? 'pf-ok' : 'pf-warn';
            } catch (e) { el.textContent = 'check failed'; el.className = 'pf-bad'; }
        }

        async function pfRecord(record) {
            if (record) {
                try { await api('/api/record/start', 'POST'); }
                catch (e) { alert('Start recording failed: ' + errText(e)); return; }
                setTimeout(refreshStatus, 500);
            }
            pfGo(5);
        }

        async function pfSwim() {
            const nodes = onlinePcbs();
            if (nodes.length && !await pcbCommand('start', nodes)) return;
            if (latestData && latestData.servos.driver) {
                for (const t of ['S1', 'S2', 'S3']) {
                    if (!servosEnabled[t]) togglePower(t);
                }
            }
            pfGo(6);
        }

        async function safeStop() {
            servoButtonsOff();
            try { await postServo('/api/command', { command: 'STOP' }); }
            catch (e) { alert('STOP: ' + e.message); }
            try { await api('/api/record/stop', 'POST'); } catch (e) { /* not recording or no sudo: servos are stopped anyway */ }
            setTimeout(refreshStatus, 500);
            setTimeout(refreshFiles, 1000);
            if (pfStep > 5) pfGo(5);
        }

        const SYS_CONFIRM = {
            'restart-camera': 'Restart the camera stream?',
            'restart-app': 'Restart the BASS app? Servos stop; the page reloads when the app is back (about 15 s).',
            'reboot': 'Reboot the Pi? Servos and recording stop. Back in about a minute.',
            'shutdown': 'Shut down the Pi? Servos and recording stop. Wait for the green LED to stop flashing before unplugging.'
        };

        async function sysAction(action) {
            if (!confirm(SYS_CONFIRM[action])) return;
            const msg = document.getElementById('sys_msg');
            msg.textContent = action + '...';
            try {
                const j = await api('/api/system/' + action, 'POST');
                msg.textContent = j.output || 'Done';
            } catch (e) {
                msg.textContent = action + ' failed: ' + errText(e);
                return;
            }
            if (action === 'restart-app' || action === 'reboot') waitForApp();
            if (action === 'shutdown') msg.textContent = 'Shutting down. Safe to unplug once the green LED stops flashing.';
            if (action === 'restart-camera') {
                const cam = document.getElementById('camStream');
                setTimeout(() => { cam.src = cam.src; }, 3000);
                setTimeout(pfStep === 4 ? pfCameraStatus : pfCheck, 4000);
            }
        }

        function waitForApp() {
            const t0 = Date.now();
            const poll = () => {
                fetch('/api/telemetry', { cache: 'no-store' })
                    .then(r => { if (r.ok) location.reload(); else throw new Error(); })
                    .catch(() => { if (Date.now() - t0 < 180000) setTimeout(poll, 2000); });
            };
            setTimeout(poll, 4000);    // the old process answers for ~0.5 s before it exits
        }

        async function showLog(unit) {
            const sel = document.getElementById('log_unit');
            if (unit) sel.value = unit;
            const pre = document.getElementById('log_view');
            pre.style.display = 'block';
            pre.textContent = 'Loading ' + sel.value + ' log...';
            try {
                const j = await api('/api/logs/' + sel.value);
                pre.textContent = j.ok ? (j.log || '(empty)') : 'Could not read log: ' + j.log;
                pre.scrollTop = pre.scrollHeight;
            } catch (e) { pre.textContent = 'Could not read log: ' + errText(e); }
        }

        document.getElementById('camStream').src = `http://${window.location.hostname}:8889/cam`;
        refreshFiles();
        refreshStatus();
        setInterval(refreshStatus, 5000);

        pfRender();
        pfCheck();
        setInterval(() => { if (pfStep === 1) pfCheck(); }, 5000);

        requestAnimationFrame(animate);
    </script>
</body>
</html>
"""

if __name__ == '__main__':
    app.run(host='0.0.0.0', port=5051, debug=False)
