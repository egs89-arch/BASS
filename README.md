# BASS

Control and telemetry for the BASS eel robot. It runs on a Raspberry Pi Zero 2 W: servos on a PCA9685,
a BMI270 IMU, two flex sensors, a SEN0598 ultrasonic sensor, a UPS battery HAT and the Pi camera.
Everything is run from a web page. After the one-time setup below, a normal run needs only a browser.

- **Web GUI:** `http://<pi>:5051`: pre-flight setup, telemetry, gait controls, camera, recordings
- **Camera stream:** `http://<pi>:8889/cam` (also embedded in the GUI)

---

## 1. What you need

| Part | Notes |
|---|---|
| Raspberry Pi Zero 2 W + microSD card (16 GB or more) | |
| Waveshare UPS HAT (C) | Battery monitor (INA219) at I2C `0x43` |
| PCA9685 16-channel servo driver + 3 servos | I2C `0x40`, servos on channels 0, 1, 2 |
| BMI270 IMU breakout | I2C `0x68` |
| ADS1115 ADC + 2 flex sensors + 2 fixed resistors | I2C `0x48` |
| DFRobot SEN0598 ultrasonic sensor | UART |
| Raspberry Pi camera + **Zero** camera ribbon (the narrow connector) | |
| A laptop on the same Wi-Fi network | To flash the SD card and open the web page |

## 2. Wiring

All I2C boards share the same four pins (3.3 V only, never 5 V):

| Pi pin | Signal | Goes to |
|---|---|---|
| 1 | 3.3 V | VCC/VDD of PCA9685, BMI270, ADS1115 |
| 3 | SDA | SDA of PCA9685, BMI270, ADS1115 |
| 5 | SCL | SCL of PCA9685, BMI270, ADS1115 |
| 6 | GND | GND of all boards |

- **ADS1115:** ADDR pin → GND (sets address `0x48`).
- **Flex sensors:** 3.3 V → flex sensor → ADS1115 **A0** (flex 1) or **A1** (flex 2) → fixed resistor → GND.
- **Servos:** plug into PCA9685 channels **0, 1, 2**. Power the servos through the PCA9685's V+ screw
  terminal, not from the Pi's pins.
- **SEN0598 ultrasonic:** red → 5 V (pin 4), black → GND (pin 14), yellow → Pi TXD (pin 8),
  white → Pi RXD (pin 10). If the white wire idles above 3.3 V, put a 10k/20k divider on it.
- **Camera:** ribbon into the Pi's camera connector, contacts facing the board.
- **UPS HAT (C):** mounts on the Pi's header.

To test the IMU, flex sensors or ultrasonic sensor on their own (no Pi), see
[tests/arduino/README.md](tests/arduino/README.md).

## 3. Flash the SD card

1. Install **Raspberry Pi Imager** on your laptop and insert the microSD card.
2. Choose **Device:** Raspberry Pi Zero 2 W, **OS:** Raspberry Pi OS Lite (Bookworm or later),
   **Storage:** your card.
3. When it asks about **OS customisation**, choose *Edit settings* and set:
   - **Hostname:** `bass` (so the Pi can be reached at `bass.local`)
   - **Username and password:** anything (the setup script works with any username)
   - **Wireless LAN:** your Wi-Fi name and password, and your country
   - **Services tab:** enable **SSH** with password authentication
4. Write the card, put it in the Pi and power it on. The first boot takes a couple of minutes.

## 4. One-time setup (the only time you need a terminal)

1. On your laptop, open a terminal (PowerShell on Windows) and connect:
   ```
   ssh <username>@bass.local
   ```
   If `bass.local` isn't found, look up the Pi's IP address in your router's device list and use
   `ssh <username>@<ip>`.
2. Download the code. It **must** end up in `~/BASS`:
   ```
   sudo apt update && sudo apt install -y git
   git clone https://github.com/sgb1443/BASS.git ~/BASS
   ```
   > Until v2.0 is merged into `main`, use the branch that has the web setup panel instead:
   > `git clone -b zero2w-sensors https://github.com/egs89-arch/BASS.git ~/BASS`
3. Run the setup script (about 10–20 minutes on a Zero 2 W, mostly installing packages):
   ```
   cd ~/BASS
   ./setup.sh
   ```
   It does these 9 steps:

   | Step | What it does |
   |---|---|
   | 0 | Backs up `/boot/firmware/config.txt` |
   | 1 | Installs ffmpeg, camera tools, Flask and the Adafruit sensor libraries |
   | 2 | Turns on camera auto-detect |
   | 3 | Turns on I2C and the UART on pins 8/10, and turns off the serial login console |
   | 4 | Creates the `bass` service (the web app, starts at boot) |
   | 5 | Creates the `mediamtx` service (the camera stream, starts at boot) |
   | 6 | Creates the `cam-record` service (started and stopped by the Record buttons) |
   | 7 | Lets the web page's buttons run their fixed commands (`/etc/sudoers.d/bass`) |
   | 8 | Points `mediamtx.yml` at `start-camera.sh` |
   | 9 | Starts everything and prints the web address |

4. When it asks **"Reboot now? (y/N)"**, type `y`. The camera and UART changes need a reboot.

You can close the terminal now. From here on, everything is done from the web page.

## 5. Every run: the pre-flight sequence

1. Power on the robot and wait about a minute.
2. Open **`http://bass.local:5051`** (or `http://<ip>:5051`) in a browser on the same Wi-Fi.
3. Work through the **Pre-flight Setup** card at the top. Each step unlocks the next:

   | Step | What to do |
   |---|---|
   | **1. System Check** | Every board, the camera and disk space are checked (and re-checked every 5 s). **OK** = good, **WARN** = works without it, **FAIL** = must fix. Only the servo driver is required. Use the *Restart Camera* / *Show Log* buttons next to a problem, then *Continue*. |
   | **2. Center & Align** | *Center All Servos*, check the horns are straight, tick *Horns aligned*, *Continue*. |
   | **3. Tare Bend Sensors** | Hold the body straight and press *Tare Now*. |
   | **4. Camera & Recording** | Check the stream says *stream live*. *Start Recording* or *Skip*. |
   | **5. Swim** | *Start Swimming* turns on servos S1–S3. Adjust the gait with the sliders further down. |

4. **STOP (Safe)**, top right of the card, always works: it centers all servos and stops recording.
5. **When you're done:** press **Shut Down Pi** in the *System* row and wait for the green LED to stop
   flashing before you unplug or switch off the battery. Pulling power without this can corrupt the SD card.

The **System** row also has *Restart Camera*, *Restart App* (the page reloads by itself),
*Reboot Pi*, and a log viewer (`bass`, `mediamtx`, `cam-record`).

### Recordings
Recordings are saved on the Pi in `~/BASS/recordings/` as 5-minute `.mkv` files. Download or delete
them from the **Recordings** list on the page.

## 6. Updating the code

Code updates still need one SSH session:
```
ssh <username>@bass.local
cd ~/BASS && git pull
```
Then press **Restart App** on the web page. If the update changed `setup.sh`, run `./setup.sh` again
instead.

## 7. Troubleshooting

| Problem | What to check |
|---|---|
| Page doesn't load | Wait a full minute after power-on. Is your laptop on the same Wi-Fi? Try the IP instead of `bass.local`. If it still fails, SSH in and run `systemctl status bass`. |
| **Servo driver FAIL** | PCA9685 wiring and its 3.3 V supply. Over SSH, `i2cdetect -y 1` should list `40`. |
| IMU / flex / battery WARN | Same check: `i2cdetect -y 1` should show `68` (IMU), `48` (ADS1115), `43` (UPS HAT). The page picks up a board that's plugged back in within about 5 s. |
| Camera *not publishing* | Ribbon seated the right way round? Press *Restart Camera*, then *Show Log* → `mediamtx`. |
| Ultrasonic shows `0 mm` | Normal in air. The SEN0598 only gets an echo underwater. |
| Ultrasonic *offline* / *no reply* | Check the TX/RX wires aren't swapped, and that `setup.sh` was run and the Pi rebooted (it enables the UART). |
| Button says *sudo refused* | Run `./setup.sh` again (it installs `/etc/sudoers.d/bass`). |
| *Start recording failed* | Show Log → `cam-record`. The camera stream has to be live first. |
| `mediamtx` won't start at all | The included binary is 32-bit ARM. Replace it with the 64-bit one: `cd ~/BASS && tar -xzf mediamtx_v1.7.0_linux_arm64v8.tar.gz mediamtx`, then reboot. |

## 8. Security note

The page and its buttons (including Reboot and Shut Down) are protected only by a fixed token that
is written into the page itself. Anyone on the same network can use them. Run the robot on a private
or lab Wi-Fi, not a public one.

## 9. Tests

Simulated-hardware tests run on any PC without a Pi. Servo sweep tests and Arduino bench tests are
also included. See [tests/README.md](tests/README.md).

## 10. What's in the repo

| File | Purpose |
|---|---|
| [my_app.py](my_app.py) | The web app: GUI, pre-flight panel, servo gait loop, battery, recording API |
| [sensors.py](sensors.py), [bmi270_config.py](bmi270_config.py) | IMU, flex sensor and ultrasonic drivers |
| [setup.sh](setup.sh) | One-time Pi setup (section 4) |
| [start-camera.sh](start-camera.sh), [mediamtx.yml](mediamtx.yml), `mediamtx` | Camera capture and streaming |
| [tests/](tests/) | Simulation, servo sweep and Arduino tests |
| `cam_web/`, `Driver_V2.py`, `scanner.py` | Earlier versions; not used by the services |
