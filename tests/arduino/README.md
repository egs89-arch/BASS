# Arduino sensor bench tests

Two sketches for an Arduino Mega 2560 that test sensors with no Pi involved. If a sensor works here
but not on the robot, the fault is in the Pi wiring or software.

- `sensor_check/`: the two flex sensors and the BMI270 IMU (below).
- `sonar_test/`: the SEN0598 ultrasonic sensor (see the last section).

## Parts
- Arduino Mega 2560 + USB cable
- 2x flex sensor + 2x fixed resistor (about the sensor's flat resistance; measure it with a multimeter)
- SparkFun 6DoF IMU Breakout - BMI270 (Qwiic)
- Bi-directional logic level converter, 3.3V/5V (e.g. SparkFun BOB-12009). **Required, see below.**

## Wiring

| From | To |
|---|---|
| Mega 5V | one leg of each flex sensor |
| Flex 1, other leg | A0, and through a fixed resistor to GND |
| Flex 2, other leg | A1, and through a fixed resistor to GND |
| BMI270 3V3 | Mega **3.3V** (never 5V: the chip is rated 1.71-3.6 V) |
| BMI270 GND | Mega GND |
| BMI270 SDA | level converter LV1 ↔ HV1 → Mega pin **20 (SDA)** |
| BMI270 SCL | level converter LV2 ↔ HV2 → Mega pin **21 (SCL)** |
| Level converter LV / HV / GND | Mega 3.3V / 5V / GND |

Qwiic cable colours: black GND, red 3.3V, blue SDA, yellow SCL.

**Why the level converter is required:** the Mega board has 10k pull-up resistors to 5V
soldered onto SDA and SCL. The sketch can turn off the chip's internal pull-ups, but not these.
Wired directly, they pull the bus above the BMI270's 3.6 V limit and can damage it.
The SDA/SCL pins next to AREF are the same signals as 20/21, so they need the converter too.

## Running it
1. Open `sensor_check/sensor_check.ino` in the Arduino IDE. No libraries need installing.
2. Board: Arduino Mega or Mega 2560 (processor ATmega2560). Upload.
3. Open **Tools > Serial Monitor** at 115200 baud. The self-test prints first, then a live stream:
   `bend1:512 bend2:498 roll:3.2 pitch:-1.1`
4. Open **Tools > Serial Plotter** to see it as a live graph (close the Serial Monitor first).

Send `v` for all axes and temperature, or `t` to rerun the self-test.

## Pass criteria
- I2C scan shows `0x68 (BMI270)` and the BMI270 line says `OK`.
- Gravity magnitude reads about 1.00 g with the IMU at rest.
- Flat vs. fully bent changes each bend reading by at least 150.
- Roll and pitch read about 0 when the board is level and about +/-90 on its side.
- Stream runs 5 minutes with no "stopped answering" messages.

## Troubleshooting
- **I2C devices: none**: check the 3.3V, GND, pin 20 and pin 21 wiring, and that the level
  converter has both 3.3V (LV) and 5V (HV) connected.
- **wrong chip ID**: another device is at 0x68. Check the board is a BMI270.
- **Bend stuck at a rail** (below 20 or above 1003): open circuit or missing resistor in that divider.
- **Bend barely moves**: the fixed resistor is far from the sensor's resistance. Try one closer to it.

## Ultrasonic sensor test (`sonar_test/`)
Sends the SEN0598's `0x55` trigger every 100 ms at 5 V logic on the Mega's second hardware serial
port, and prints every byte that comes back. No level converter is needed: the Mega and the sensor
both use 5 V.

| SEN0598 wire | Mega pin |
|---|---|
| Red | 5V |
| Black | GND |
| Yellow (sensor RX) | 18 (TX1) |
| White (sensor TX) | 19 (RX1) |

Open the Serial Monitor at 115200 baud.

| Output | Meaning |
|---|---|
| `raw: FF 00 00 FF -> distance 0 mm` | Sensor works, in air |
| `raw: FF 07 A1 A7 -> distance 1953 mm` | Sensor works, measuring underwater |
| `raw: (nothing)` | No reply: swap pins 18/19; if still nothing, the sensor or cable may be faulty |
| `raw: 55 ...` only | The trigger is echoing back through the wiring |

If it works here but not on the Pi, the Pi's 3.3 V trigger is too weak for the sensor; put a 3.3 V/5 V
logic level converter on the yellow and white wires.
