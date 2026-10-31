// BASS sensor bench test for Arduino Mega 2560.
// Shows the two flex (bend) sensors and the SparkFun BMI270 IMU working on their own,
// with no Pi involved. Open the Serial Monitor or Serial Plotter at 115200 baud.
//
// Wiring (details in tests/arduino/README.md):
//   Flex 1: 5V -> flex sensor -> A0 -> fixed resistor -> GND
//   Flex 2: 5V -> flex sensor -> A1 -> fixed resistor -> GND
//   BMI270: 3V3 -> Mega 3.3V (NOT 5V), GND -> GND,
//           SDA -> pin 20, SCL -> pin 21, THROUGH A 3.3V/5V LEVEL CONVERTER
//
// Serial commands: 'v' toggles verbose output (all axes + temperature), 't' reruns the self-test.
//
// The SparkFun BMI270 library keeps its 8 KB config blob in RAM, which is all of the Mega's
// 8 KB, so this sketch talks to the chip directly and streams the blob from flash.

#include <Wire.h>
#include "bmi270_config.h"

// --- PINS & SETTINGS ---
const uint8_t BEND1_PIN = A0;
const uint8_t BEND2_PIN = A1;
const uint8_t BMI270_ADDR = 0x68;      // 0x69 if the ADR jumper on the breakout is changed
const unsigned long PRINT_MS = 50;     // 20 Hz output
const unsigned long IMU_RETRY_MS = 3000;
const uint8_t CONFIG_CHUNK = 16;       // bytes per burst write; Wire's buffer is 32 incl. register byte

// --- BMI270 REGISTERS (from Bosch bmi2_defs.h) ---
const uint8_t REG_CHIP_ID = 0x00;
const uint8_t REG_ACC_X_LSB = 0x0C;    // acc X,Y,Z then gyr X,Y,Z: 12 bytes, little-endian
const uint8_t REG_INTERNAL_STATUS = 0x21;
const uint8_t REG_TEMPERATURE_0 = 0x22;
const uint8_t REG_ACC_CONF = 0x40;
const uint8_t REG_ACC_RANGE = 0x41;
const uint8_t REG_GYR_CONF = 0x42;
const uint8_t REG_GYR_RANGE = 0x43;
const uint8_t REG_INIT_CTRL = 0x59;
const uint8_t REG_INIT_ADDR_0 = 0x5B;
const uint8_t REG_INIT_DATA = 0x5E;
const uint8_t REG_PWR_CONF = 0x7C;
const uint8_t REG_PWR_CTRL = 0x7D;
const uint8_t REG_CMD = 0x7E;
const uint8_t BMI270_CHIP_ID = 0x24;

const float ACC_LSB_PER_G = 4096.0;    // +/-8 g range
const float GYR_LSB_PER_DPS = 16.4;    // +/-2000 dps range
const float GRAVITY = 9.80665;

struct ImuReading {
  float ax, ay, az;   // m/s^2 (same units as Driver_V2.py)
  float gx, gy, gz;   // deg/s
  float temp;         // deg C
};

bool imu_ok = false;
bool verbose = false;
unsigned long last_print = 0;
unsigned long last_imu_retry = 0;


// --- I2C HELPERS ---
bool writeRegs(uint8_t reg, const uint8_t *data, uint8_t len) {
  Wire.beginTransmission(BMI270_ADDR);
  Wire.write(reg);
  Wire.write(data, len);
  return Wire.endTransmission() == 0;
}

bool writeReg(uint8_t reg, uint8_t value) {
  return writeRegs(reg, &value, 1);
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(BMI270_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(BMI270_ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}


// --- BMI270 ---
// Returns nullptr on success, or a short reason for the failure.
const char *bmi270Init() {
  uint8_t id = 0;
  if (!readRegs(REG_CHIP_ID, &id, 1)) return "no answer at I2C address";
  if (id != BMI270_CHIP_ID) return "wrong chip ID (not a BMI270?)";

  writeReg(REG_CMD, 0xB6);             // soft reset
  delay(2);

  // After reset the chip is in advanced power save, which needs 450 us between accesses
  // and breaks burst writes, so turn it off before uploading the config.
  writeReg(REG_PWR_CONF, 0x00);
  delayMicroseconds(450);
  writeReg(REG_INIT_CTRL, 0x00);

  uint8_t chunk[CONFIG_CHUNK];
  for (uint16_t i = 0; i < sizeof(bmi270_config_file); i += CONFIG_CHUNK) {
    // INIT_ADDR is a word (2-byte) offset: bits 0-3 in INIT_ADDR_0, bits 4-11 in INIT_ADDR_1
    uint8_t addr[2] = { (uint8_t)((i / 2) & 0x0F), (uint8_t)((i / 2) >> 4) };
    memcpy_P(chunk, bmi270_config_file + i, CONFIG_CHUNK);
    if (!writeRegs(REG_INIT_ADDR_0, addr, 2) || !writeRegs(REG_INIT_DATA, chunk, CONFIG_CHUNK)) {
      return "config upload failed";
    }
  }
  writeReg(REG_INIT_CTRL, 0x01);

  uint8_t status = 0;
  for (uint8_t tries = 0; tries < 15 && (status & 0x0F) != 0x01; tries++) {
    delay(10);
    readRegs(REG_INTERNAL_STATUS, &status, 1);
  }
  if ((status & 0x0F) != 0x01) return "chip rejected config";

  writeReg(REG_PWR_CTRL, 0x0E);        // enable accel + gyro + temperature
  writeReg(REG_ACC_CONF, 0xA8);        // 100 Hz, normal filter, performance mode
  writeReg(REG_ACC_RANGE, 0x02);       // +/-8 g
  writeReg(REG_GYR_CONF, 0xE9);        // 200 Hz, normal filter, performance mode
  writeReg(REG_GYR_RANGE, 0x00);       // +/-2000 dps
  writeReg(REG_PWR_CONF, 0x02);        // keep advanced power save off
  return nullptr;
}

bool readImu(ImuReading &r) {
  uint8_t b[12];
  if (!readRegs(REG_ACC_X_LSB, b, 12)) return false;
  int16_t raw[6];
  for (uint8_t i = 0; i < 6; i++) raw[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));

  r.ax = raw[0] / ACC_LSB_PER_G * GRAVITY;
  r.ay = raw[1] / ACC_LSB_PER_G * GRAVITY;
  r.az = raw[2] / ACC_LSB_PER_G * GRAVITY;
  r.gx = raw[3] / GYR_LSB_PER_DPS;
  r.gy = raw[4] / GYR_LSB_PER_DPS;
  r.gz = raw[5] / GYR_LSB_PER_DPS;

  uint8_t t[2];
  if (!readRegs(REG_TEMPERATURE_0, t, 2)) return false;
  int16_t traw = (int16_t)(t[0] | (t[1] << 8));
  r.temp = (traw == (int16_t)0x8000) ? NAN : 23.0 + traw / 512.0;   // 0x8000 = no valid reading
  return true;
}


// --- FLEX SENSORS ---
// 0-1023, the same scale the web GUI uses for telemetry_data["bend"]
int readBend(uint8_t pin) {
  long sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += analogRead(pin);
  return sum / 4;
}


// --- SELF-TEST ---
void selfTest() {
  Serial.println();
  Serial.println(F("=== BASS sensor check ==="));

  // 1. I2C scan
  Serial.print(F("I2C devices:"));
  uint8_t found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print(F(" 0x"));
      Serial.print(addr, HEX);
      if (addr == 0x68 || addr == 0x69) Serial.print(F(" (BMI270)"));
      found++;
    }
  }
  if (!found) {
    Serial.println(F(" none"));
    Serial.println(F("  -> check BMI270 3V3 -> 3.3V, GND -> GND, SDA -> 20, SCL -> 21 (via level converter)"));
  } else {
    Serial.println();
  }

  // 2. IMU
  const char *err = bmi270Init();
  imu_ok = (err == nullptr);
  Serial.print(F("BMI270: "));
  Serial.println(imu_ok ? "OK" : err);
  if (imu_ok) {
    ImuReading r;
    if (readImu(r)) {
      float g = sqrt(r.ax * r.ax + r.ay * r.ay + r.az * r.az) / GRAVITY;
      Serial.print(F("  gravity magnitude: "));
      Serial.print(g, 2);
      Serial.println(F(" g (should be about 1.00 at rest)"));
    }
  }

  // 3. Flex sensors: a reading pinned at either rail means an open or shorted divider
  const uint8_t pins[2] = { BEND1_PIN, BEND2_PIN };
  for (uint8_t i = 0; i < 2; i++) {
    int v = readBend(pins[i]);
    Serial.print(F("Bend "));
    Serial.print(i + 1);
    Serial.print(F(": "));
    Serial.print(v);
    if (v < 20 || v > 1003) Serial.print(F("  -> stuck at a rail, check the divider wiring"));
    Serial.println();
  }

  Serial.println(F("=== streaming ('v' = all axes, 't' = rerun test) ==="));
  last_imu_retry = millis();
}


void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(25000, true);   // don't hang forever if the bus is miswired

  // Wire.begin() turns on the chip's internal pull-ups to 5V; turn them off. The Mega
  // board also has fixed 10k pull-ups to 5V on SDA/SCL, which is why the BMI270
  // (rated 3.6V max) must sit behind a level converter.
  digitalWrite(SDA, LOW);
  digitalWrite(SCL, LOW);

  selfTest();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'v') verbose = !verbose;
    if (c == 't') selfTest();
  }

  // Keep trying the IMU so it can be plugged in after boot
  if (!imu_ok && millis() - last_imu_retry > IMU_RETRY_MS) {
    last_imu_retry = millis();
    if (bmi270Init() == nullptr) {
      imu_ok = true;
      Serial.println(F("BMI270: OK"));
    }
  }

  if (millis() - last_print < PRINT_MS) return;
  last_print = millis();

  // "label:value" pairs work in both the Serial Monitor and the Serial Plotter
  Serial.print(F("bend1:"));
  Serial.print(readBend(BEND1_PIN));
  Serial.print(F(" bend2:"));
  Serial.print(readBend(BEND2_PIN));

  ImuReading r;
  if (imu_ok && readImu(r)) {
    // Same tilt math as Driver_V2.py
    float roll = atan2(r.ay, r.az) * 180.0 / PI;
    float pitch = atan2(-r.ax, sqrt(r.ay * r.ay + r.az * r.az)) * 180.0 / PI;
    Serial.print(F(" roll:"));
    Serial.print(roll, 1);
    Serial.print(F(" pitch:"));
    Serial.print(pitch, 1);
    if (verbose) {
      Serial.print(F(" ax:")); Serial.print(r.ax, 2);
      Serial.print(F(" ay:")); Serial.print(r.ay, 2);
      Serial.print(F(" az:")); Serial.print(r.az, 2);
      Serial.print(F(" gx:")); Serial.print(r.gx, 1);
      Serial.print(F(" gy:")); Serial.print(r.gy, 1);
      Serial.print(F(" gz:")); Serial.print(r.gz, 1);
      Serial.print(F(" temp:")); Serial.print(r.temp, 1);
    }
  } else if (imu_ok) {
    imu_ok = false;
    last_imu_retry = millis();
    Serial.print(F(" (BMI270 stopped answering)"));
  }
  Serial.println();
}
