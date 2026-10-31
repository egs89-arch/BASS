// SEN0598 bench test for Arduino Mega 2560 (hardware Serial1: TX1 = pin 18, RX1 = pin 19).
// Wiring: red -> 5V, black -> GND, yellow (sensor RX) -> pin 18, white (sensor TX) -> pin 19.
// Open the Serial Monitor at 115200 baud.

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);
  delay(600);                       // sensor needs up to 500 ms after power-on
  Serial.println(F("SEN0598 test: sending 0x55 every 100 ms"));
}

void loop() {
  while (Serial1.available()) Serial1.read();   // drop anything left over
  Serial1.write(0x55);
  delay(100);

  uint8_t buf[16];
  uint8_t n = 0;
  while (Serial1.available() && n < sizeof(buf)) buf[n++] = Serial1.read();

  Serial.print(F("raw: "));
  if (n == 0) Serial.print(F("(nothing)"));
  for (uint8_t i = 0; i < n; i++) {
    if (buf[i] < 0x10) Serial.print('0');
    Serial.print(buf[i], HEX);
    Serial.print(' ');
  }

  for (uint8_t i = 0; i + 3 < n; i++) {         // find a valid 0xFF frame
    if (buf[i] == 0xFF && (uint8_t)(buf[i] + buf[i + 1] + buf[i + 2]) == buf[i + 3]) {
      Serial.print(F("  -> distance "));
      Serial.print((buf[i + 1] << 8) | buf[i + 2]);
      Serial.print(F(" mm"));
      break;
    }
  }
  Serial.println();
}
