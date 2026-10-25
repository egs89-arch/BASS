# --- BASS SENSORS: BMI270 IMU, two flex sensors on an ADS1115, SEN0598 ultrasonic ---
# Called from my_app.py's hardware loop. Every device is optional: one that isn't found
# (or stops answering) is retried every few seconds, and its telemetry values are left alone.
#
# Wiring (I2C bus, pins 1/3/5/6, all 3.3V):
#   BMI270  (0x68): 3V3, GND, SDA, SCL
#   ADS1115 (0x48): VDD -> 3.3V, GND, SDA, SCL, ADDR -> GND
#   Flex 1: 3.3V -> flex sensor -> ADS1115 A0 -> fixed resistor -> GND
#   Flex 2: 3.3V -> flex sensor -> ADS1115 A1 -> fixed resistor -> GND
# Wiring (UART, /dev/serial0):
#   SEN0598: red -> 5V (pin 4), black -> GND (pin 14),
#            yellow (sensor RX) <- Pi TXD (pin 8), white (sensor TX) -> Pi RXD (pin 10)
#            (through a 10k/20k divider if the white wire idles above 3.3V)

import math
import time

from adafruit_bus_device.i2c_device import I2CDevice
from adafruit_ads1x15 import ADS1115, AnalogIn, ads1x15

from bmi270_config import BMI270_CONFIG

try:
    import serial               # pyserial, for the ultrasonic sensor
except ImportError:
    serial = None

BMI270_ADDR = 0x68          # 0x69 if the ADR jumper on the breakout is changed
ADS1115_ADDR = 0x48
FLEX_SUPPLY_V = 3.3         # flex dividers run from the Pi's 3.3V pin
RETRY_S = 5.0
SONAR_PORT = "/dev/serial0"  # Pi UART on GPIO14/15 (pins 8/10)
SONAR_TRIGGER_S = 0.1       # one reading every 100 ms, like DFRobot's example
SONAR_STALE_S = 1.0         # no valid reply for this long -> "no reply"

# BMI270 registers (from Bosch bmi2_defs.h)
REG_CHIP_ID = 0x00
REG_ACC_X_LSB = 0x0C        # acc X,Y,Z then gyr X,Y,Z: 12 bytes, little-endian
REG_INTERNAL_STATUS = 0x21
REG_TEMPERATURE_0 = 0x22
REG_ACC_CONF = 0x40
REG_ACC_RANGE = 0x41
REG_GYR_CONF = 0x42
REG_GYR_RANGE = 0x43
REG_INIT_CTRL = 0x59
REG_INIT_ADDR_0 = 0x5B
REG_INIT_DATA = 0x5E
REG_PWR_CONF = 0x7C
REG_PWR_CTRL = 0x7D
REG_CMD = 0x7E
BMI270_CHIP_ID = 0x24
CONFIG_CHUNK = 32           # bytes per burst write of the config blob

ACC_LSB_PER_G = 4096.0      # +/-8 g range
GYR_LSB_PER_DPS = 16.4      # +/-2000 dps range
GRAVITY = 9.80665


class BMI270:
    def __init__(self, i2c, address=BMI270_ADDR):
        self.dev = I2CDevice(i2c, address)  # raises ValueError if nothing answers

        if self._read(REG_CHIP_ID, 1)[0] != BMI270_CHIP_ID:
            raise RuntimeError("chip at that address is not a BMI270")

        self._write(REG_CMD, [0xB6])        # soft reset
        time.sleep(0.002)

        # After reset the chip is in advanced power save, which breaks burst writes,
        # so turn it off before uploading the config.
        self._write(REG_PWR_CONF, [0x00])
        time.sleep(0.001)
        self._write(REG_INIT_CTRL, [0x00])
        for i in range(0, len(BMI270_CONFIG), CONFIG_CHUNK):
            # INIT_ADDR is a word (2-byte) offset: bits 0-3 in INIT_ADDR_0, bits 4-11 in INIT_ADDR_1
            self._write(REG_INIT_ADDR_0, [(i // 2) & 0x0F, (i // 2) >> 4])
            self._write(REG_INIT_DATA, BMI270_CONFIG[i:i + CONFIG_CHUNK])
        self._write(REG_INIT_CTRL, [0x01])

        for _ in range(15):
            time.sleep(0.01)
            if self._read(REG_INTERNAL_STATUS, 1)[0] & 0x0F == 0x01:
                break
        else:
            raise RuntimeError("BMI270 rejected its config")

        self._write(REG_PWR_CTRL, [0x0E])   # enable accel + gyro + temperature
        self._write(REG_ACC_CONF, [0xA8])   # 100 Hz, normal filter, performance mode
        self._write(REG_ACC_RANGE, [0x02])  # +/-8 g
        self._write(REG_GYR_CONF, [0xE9])   # 200 Hz, normal filter, performance mode
        self._write(REG_GYR_RANGE, [0x00])  # +/-2000 dps
        self._write(REG_PWR_CONF, [0x02])   # keep advanced power save off

    def _write(self, reg, data):
        with self.dev as d:
            d.write(bytes([reg]) + bytes(data))

    def _read(self, reg, length):
        buf = bytearray(length)
        with self.dev as d:
            d.write_then_readinto(bytes([reg]), buf)
        return buf

    def read(self):
        """Returns (ax, ay, az) in m/s^2, (gx, gy, gz) in deg/s, temperature in deg C."""
        b = self._read(REG_ACC_X_LSB, 12)
        raw = [int.from_bytes(b[i:i + 2], "little", signed=True) for i in range(0, 12, 2)]
        acc = tuple(r / ACC_LSB_PER_G * GRAVITY for r in raw[:3])
        gyr = tuple(r / GYR_LSB_PER_DPS for r in raw[3:])
        t = int.from_bytes(self._read(REG_TEMPERATURE_0, 2), "little", signed=True)
        temp = 0.0 if t == -0x8000 else 23.0 + t / 512.0   # 0x8000 = no valid reading
        return acc, gyr, temp


class SEN0598:
    """DFRobot SEN0598 underwater ultrasonic sensor, UART 115200 8N1.

    Sending 0x55 triggers a reading; the reply is 0xFF, distance high byte, distance low
    byte, checksum (low 8 bits of the sum of the first three). Distance is in mm. The
    sensor only gets an echo underwater, so in air it reports 0.
    """
    def __init__(self, port=SONAR_PORT):
        if serial is None:
            raise RuntimeError("pyserial not installed")
        # timeout=0 so reads never block the servo loop
        self.ser = serial.Serial(port, 115200, timeout=0)
        self.buf = bytearray()
        self.last_trigger = 0.0
        self.last_reply = None
        self.distance_mm = 0

    def poll(self):
        """Collects any reply bytes, then triggers the next reading when due.
        Returns True while valid replies are arriving."""
        now = time.monotonic()
        waiting = self.ser.in_waiting
        if waiting:
            self.buf += self.ser.read(waiting)
        while len(self.buf) >= 4:
            if self.buf[0] == 0xFF and (self.buf[0] + self.buf[1] + self.buf[2]) & 0xFF == self.buf[3]:
                self.distance_mm = (self.buf[1] << 8) | self.buf[2]
                self.last_reply = now
                del self.buf[:4]
            else:
                del self.buf[0]         # not a valid frame here: resync on the next 0xFF
        if now - self.last_trigger >= SONAR_TRIGGER_S:
            self.ser.write(b"\x55")
            self.last_trigger = now
        return self.last_reply is not None and now - self.last_reply < SONAR_STALE_S

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


class Sensors:
    def __init__(self, i2c):
        self.i2c = i2c
        self.imu = None
        self.flex = None
        self.sonar = None
        self.next_retry = 0.0

    def _connect(self):
        if self.imu is None:
            try:
                self.imu = BMI270(self.i2c)
                print("BMI270 IMU online.")
            except Exception as e:
                print(f"BMI270 not ready, retrying in {RETRY_S:.0f}s: {e}")
        if self.flex is None:
            try:
                # 860 samples/s keeps each single-shot read around 1 ms (default 128 would be ~8 ms)
                ads = ADS1115(self.i2c, address=ADS1115_ADDR, data_rate=860)
                self.flex = (AnalogIn(ads, ads1x15.Pin.A0), AnalogIn(ads, ads1x15.Pin.A1))
                print("ADS1115 (flex sensors) online.")
            except Exception as e:
                print(f"ADS1115 not ready, retrying in {RETRY_S:.0f}s: {e}")
        if self.sonar is None:
            try:
                self.sonar = SEN0598()
                print(f"Ultrasonic serial port {SONAR_PORT} open, waiting for sensor replies.")
            except Exception as e:
                print(f"Ultrasonic not ready, retrying in {RETRY_S:.0f}s: {e}")

    def update(self, telemetry):
        now = time.monotonic()
        if (self.imu is None or self.flex is None or self.sonar is None) and now >= self.next_retry:
            self.next_retry = now + RETRY_S
            self._connect()

        if self.imu is not None:
            try:
                (ax, ay, az), (gx, gy, gz), temp = self.imu.read()
                imu = telemetry["imu1"]
                imu["accX"], imu["accY"], imu["accZ"] = ax, ay, az
                imu["gyrX"], imu["gyrY"], imu["gyrZ"] = gx, gy, gz
                imu["temp"] = temp
                # Same tilt math as Driver_V2.py; the BMI270 has no magnetometer, so yaw stays 0
                imu["roll"] = math.atan2(ay, az) * (180.0 / math.pi)
                imu["pitch"] = math.atan2(-ax, math.sqrt(ay * ay + az * az)) * (180.0 / math.pi)
            except Exception as e:
                print(f"BMI270 read failed, will reconnect: {e}")
                self.imu = None

        if self.flex is not None:
            try:
                # 0-1023, the scale the GUI's bend panel expects (same as Driver_V2.py)
                for key, chan in zip(("sensor1", "sensor2"), self.flex):
                    telemetry["bend"][key] = max(0, min(1023, int(chan.voltage / FLEX_SUPPLY_V * 1023)))
            except Exception as e:
                print(f"ADS1115 read failed, will reconnect: {e}")
                self.flex = None

        if self.sonar is not None:
            try:
                ok = self.sonar.poll()
                telemetry["sonar"]["status"] = "ok" if ok else "no reply"
                telemetry["sonar"]["distance_mm"] = self.sonar.distance_mm if ok else 0
            except Exception as e:
                print(f"Ultrasonic serial error, will reconnect: {e}")
                telemetry["sonar"]["status"] = "offline"
                self.sonar.close()
                self.sonar = None
