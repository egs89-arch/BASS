# BASS

Control and telemetry for the BASS eel robot. It runs on a Raspberry Pi Zero 2 W: servos on a PCA9685,
a BMI270 IMU, two flex sensors, a SEN0598 ultrasonic sensor, a UPS battery HAT, the Pi camera and the
Fish Lite PCBs over CAN (each with a servo, an IMU, a bend sensor and a temperature/humidity sensor).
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
| Fish Lite PCBs (nodes 1 and 2) + Adafruit CAN Bus BFF (product 5877) | CAN. The BFF is wired to the Pi's SPI pins |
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

### CAN converter (Adafruit 5877 CAN Bus BFF)

The BFF is made to stack on a QT Py, so solder wires to its pads. Wire it with the power off:

| BFF pad | Pi pin | Signal |
|---|---|---|
| 5V | 2 | 5 V (CAN transceiver) |
| 3V | 17 | 3.3 V (chip and data pins) |
| GND | 20 | Ground |
| SCK | 23 | SPI clock (GPIO11) |
| MOSI | 19 | SPI data to the BFF (GPIO10) |
| MISO | 21 | SPI data to the Pi (GPIO9) |
| A3 | 24 | Chip select (GPIO8) |
| A0 | 22 | Interrupt (GPIO25) |

- **Solder the INT jumper on the BFF closed.** It ships open, and no data arrives without it.
- **3-pin plug to the PCB:** GND, CAN H, CAN L, in that order. Connect all three.
- **Termination:** a CAN bus needs a 120 Ω resistor at each end. The BFF's is already on (cut its *Trm* jumper
  only if the BFF isn't at an end). With everything off, CAN H to CAN L should measure about 60 Ω.
- **Several PCBs:** chain them all on the same CAN H, CAN L and GND wires. Each needs its own node number,
  set in its firmware. Only the two ends of the chain get a resistor (about 40 Ω means there is one too many).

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
   It does these steps:

   | Step | What it does |
   |---|---|
   | 0 | Backs up `/boot/firmware/config.txt` |
   | 1 | Installs ffmpeg, camera tools, Flask and the Adafruit sensor libraries |
   | 2 | Turns on camera auto-detect |
   | 3 | Turns on I2C and the UART on pins 8/10, and turns off the serial login console |
   | 4 | Turns on SPI and the CAN driver, and creates the `bass-can` service (starts CAN at boot) |
   | 5 | Creates the `bass` service (the web app, starts at boot) |
   | 6 | Creates the `mediamtx` service (the camera stream, starts at boot) |
   | 7 | Creates the `cam-record` service (started and stopped by the Record buttons) |
   | 8 | Lets the web page's buttons run their fixed commands (`/etc/sudoers.d/bass`) |
   | 9 | Points `mediamtx.yml` at `start-camera.sh` |
   | 10 | Starts everything and prints the web address |

4. When it asks **"Reboot now? (y/N)"**, type `y`. The camera, UART and CAN changes need a reboot.

You can close the terminal now. From here on, everything is done from the web page.

## 5. Every run: the pre-flight sequence

1. Power on the robot and wait about a minute.
2. Open **`http://bass.local:5051`** (or `http://<ip>:5051`) in a browser on the same Wi-Fi.
3. Work through the **Pre-flight Setup** card at the top. Each step unlocks the next:

   | Step | What to do |
   |---|---|
   | **1. System Check** | Every board, the camera and disk space are checked (and re-checked every 5 s). **OK** = good, **WARN** = works without it, **FAIL** = must fix. Only something to swim with is required: the servo driver or a Fish Lite PCB. Use the *Restart Camera* / *Show Log* buttons next to a problem, then *Continue*. |
   | **2. Center & Align** | *Center All Servos*, check the horns are straight, tick *Horns aligned*, *Continue*. |
   | **3. Zero Sensors** | Hold the body straight and still and press *Zero Now*. The PCBs' servos won't start without this. |
   | **4. Camera & Recording** | Check the stream says *stream live*. *Start Recording* or *Skip*. |
   | **5. Swim** | *Start Swimming* starts the PCBs' servos, and S1–S3 if the servo driver is connected. Adjust the gait with the sliders further down. |

4. **STOP (Safe)**, top right of the card, always works: the PCBs' servos hold where they are, the servo driver's servos go to
   center, and recording stops.
5. **When you're done:** press **Shut Down Pi** in the *System* row and wait for the green LED to stop
   flashing before you unplug or switch off the battery. Pulling power without this can corrupt the SD card.

The **System** row also has *Restart Camera*, *Restart App* (the page reloads by itself),
*Reboot Pi*, and a log viewer (`bass`, `mediamtx`, `cam-record`, `bass-can`).

### Fish Lite PCBs (CAN)
Each PCB has its own panel and System Check row with its acceleration, gyro, orientation, bend, temperature,
humidity and servo state. The body-bend drawing uses the PCBs when no ADS1115 is connected. At boot the Pi
listens at 500k, 1M, 250k and 125k bit/s until it hears a PCB's IMU messages, so the PCBs can be switched on
before or after the Pi.
The Fish Lite V0.5 runs at 500k.

**Servos.** Each PCB moves one servo, with its own controls under *Actuator Configurations*. They follow the same
gait as S1–S3. Set *Body Position* to where the servo sits (0 = head, 1 = tail; node 1 starts at 0.3, node 2 at 0.7).
- Pulses always stay inside 1300–1700 µs, about ±24°. *swing … (limit)* means the sliders ask for more than that.
- A servo starts only after *Center* and *Zero*, and eases into the gait over 2 seconds.
- If any PCB faults, stops reporting or can't be reached, all PCB servos hold and the reason is shown in red.
- *Release* switches the servo signal off, so nothing holds the body in place. *Center* it before starting again.
- Setpoints go out 20 times a second, so strokes get coarse above about 2 Hz.

`fish_control.py` is the PCBs' own command-line tool (`python3 ~/BASS/fish_control.py`, or with `--monitor` to only
watch). Don't send commands with it while the web app is moving the servos.

To fix the bitrate, or to change which PCBs are shown (`CAN_NODES=1,2`), edit `/etc/default/bass-can` over SSH
(`sudo nano /etc/default/bass-can`) and reboot. To print the raw readings over SSH, run
`python3 ~/BASS/read_imu.py`.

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
| Fish Lite: *CAN converter not found* | The Pi can't talk to the BFF. Check its 3V, GND, SCK, MOSI, MISO and A3 connections, and solder any that are only pushed in. The Pi retries every few seconds, so no reboot is needed. If it stays like this with good wiring, cut the Pi's power completely and start again. If it says *driver not loaded*, run `setup.sh` and reboot. |
| Fish Lite: *searching for the bitrate* | No IMU messages at any bitrate. Is the PCB powered? Check the BFF's INT jumper is soldered, its A0 and 5V wires, CAN H/L not swapped, and the 60 Ω termination (section 2). If `candump can0` shows other messages, set `CAN_BITRATE=500000` in `/etc/default/bass-can` and reboot. |
| Fish Lite: *can0 up* but no data | If it never worked: the bitrate is right but no IMU reports arrive, so check the PCB's node number is in `CAN_NODES` (the row names any other node it hears), and that no two PCBs share a number. If it stopped: check the PCB's power and CAN wires. |
| Fish Lite: *center and zero it first* | Do pre-flight steps 2 and 3 again. The PCB forgets them when it loses power. |
| Fish Lite: *IMU moving* or *unstable bend* | Keep the body still while zeroing. |
| Fish Lite: *HOLD not confirmed* | The Pi couldn't reach the PCB. It should hold by itself. If the servo is still moving, switch off its power. |
| Fish Lite: temperature and humidity show `--` | That PCB isn't sending them. Check its SHT40 sensor is fitted. |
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
| [can_imu.py](can_imu.py), [can_servo.py](can_servo.py) | Fish Lite PCBs over CAN: the web app's sensor reader and servo control |
| [fish_control.py](fish_control.py), [read_imu.py](read_imu.py) | Command-line tools for the PCBs. `fish_control.py` also defines the message formats the web app uses |
| [can-up.sh](can-up.sh) | Finds the CAN bitrate and starts `can0` at boot |
| [setup.sh](setup.sh) | One-time Pi setup (section 4) |
| [start-camera.sh](start-camera.sh), [mediamtx.yml](mediamtx.yml), `mediamtx` | Camera capture and streaming |
| [tests/](tests/) | Simulation, servo sweep and Arduino tests |
| `cam_web/`, `Driver_V2.py`, `scanner.py` | Earlier versions; not used by the services |
