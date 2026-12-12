# BASS tests

| Folder | What it tests | Runs on |
|---|---|---|
| `simulation/` | The web app with simulated hardware (no Pi needed) | PC |
| `sweep/` | Servo frequency/amplitude sweep, measured from a phone video | Pi + PC |
| `arduino/` | Single sensors on an Arduino Mega, independent of the Pi | Arduino Mega |

## simulation/
Runs the real `my_app.py` and `sensors.py` against simulated chips: BMI270, ADS1115, PCA9685,
INA219 and the SEN0598 on a fake serial port.

```
pip install flask adafruit-circuitpython-ads1x15 adafruit-circuitpython-busdevice adafruit-blinka pyserial python-can
python tests/simulation/test_app_sensors.py          # IMU, flex sensors, battery, servo loop, pre-flight panel (47 checks)
python tests/simulation/test_ultrasonic.py           # ultrasonic sensor (19 checks)
python tests/simulation/test_ultrasonic.py nopyserial  # app still runs without pyserial (6 checks)
python tests/simulation/test_can_imu.py              # two Fish Lite PCBs on a virtual CAN bus
python tests/simulation/test_can_servo.py            # PCB servos and sensors, STOP and fault handling (simulated PCBs)
bash tests/simulation/test_can_up.sh                 # CAN bitrate search with fake CAN tools (Git Bash on Windows)
```
Each prints `PASS`/`FAIL` per check and `RESULT: ALL PASSED` at the end.

## sweep/
Oscillates one servo over 0.1-5 Hz x 10-90 deg (99 points, 3 batches of about 5 min) and measures
how well it keeps up.

1. Put one coloured sticker on the horn tip and a different colour on the pivot. Film straight down
   the shaft at 60 fps if possible.
2. On the Pi:
   ```
   sudo systemctl stop bass
   python3 ~/BASS/tests/sweep/sweep_test.py --batch 1     # start filming first; then --batch 2, --batch 3
   sudo systemctl start bass
   ```
   Each batch saves `recordings/sweep_<date>_b<N>.csv` (download it from the web GUI).
3. On your PC:
   ```
   pip install opencv-python numpy matplotlib
   python tests/sweep/analyze_sweep.py b1.mp4 sweep_..._b1.csv b2.mp4 sweep_..._b2.csv b3.mp4 sweep_..._b3.csv --tip pink --pivot green
   ```
   This writes `sweep_results.csv`, `sweep_heatmaps.png` and `sweep_lines.png`.

`test_sweep_synthetic.py` checks the analysis against generated videos of a simulated servo with a known
speed limit (10 checks, about 5 minutes; the videos go to `sweep/synthetic/`, which git ignores).

## arduino/
- `sensor_check/`: flex sensors and BMI270 on the Mega's Serial Plotter.
- `sonar_test/`: SEN0598 ultrasonic sensor on the Mega's Serial1, printing the raw reply bytes.

See `arduino/README.md` for wiring.
