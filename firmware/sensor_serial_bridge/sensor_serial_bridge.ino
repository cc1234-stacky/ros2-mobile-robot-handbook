/**
 * @file sensor_serial_bridge.ino
 * @brief Custom-written MCU firmware for the self-designed SmartCar Carrier V1.0 2-layer PCB.
 *
 * Pinout matches hardware/SmartCar_Carrier_V1/smartcar_carrier_v1.kicad_sch 1:1:
 *   - 4-Ch IR Array (J5):       D4 (L_OUT), D5 (L_IN), D6 (R_IN), D7 (R_OUT)
 *   - Passive Buzzer (BZ1/Q1):  D8 (NPN S8050 PWM drive)
 *   - HC-SR04 Ultrasonic (J4):  D12 (TRIG), D13 (ECHO)
 *   - TB6612FNG Motor L (U3):   D3 (PWMA), D9 (AIN2), D10 (AIN1)
 *   - TB6612FNG Motor R (U3):   D11 (PWMB), A1 (BIN1), A0 (BIN2)
 *   - Host UART (J6):           115200 bps (8N1)
 *
 * Telemetry TX (20 Hz, XOR-checksummed):
 *   $SENS,<dist_cm>,<ir_4bit_mask>,<hex_checksum>\n
 * Command RX (Host -> MCU, XOR-checksummed, with 500 ms communication watchdog):
 *   $VEL,<linear_x_mps>,<angular_z_radps>,<hex_checksum>\n
 */

#include <Arduino.h>

// ---- Sensor & Alert Pins ----
const int IR_PINS[4] = {4, 5, 6, 7}; // Left-outer, Left-inner, Right-inner, Right-outer
const int BEEP_PIN   = 8;
const int TRIG_PIN   = 12;
const int ECHO_PIN   = 13;

// ---- TB6612FNG Motor Driver Pins (SmartCar Carrier V1.0) ----
const int PIN_PWMA = 3;
const int PIN_AIN2 = 9;
const int PIN_AIN1 = 10;
const int PIN_PWMB = 11;
const int PIN_BIN1 = A1;
const int PIN_BIN2 = A0;

// ---- Kinematics & Timing Constants ----
const float WHEEL_BASE_M            = 0.16f;
const float MAX_WHEEL_SPEED_MPS     = 0.45f;
const float RIGHT_PWM_COMPENSATION  = 1.00f; // Adjust if open-loop straight drive drifts
const unsigned long SAMPLE_MS       = 50UL;  // 20 Hz non-blocking scheduler
const unsigned long CMD_WATCHDOG_MS = 500UL; // Auto-stop motors if host UART drops

unsigned long lastSampleMs = 0;
unsigned long lastCmdRxMs  = 0;
String rxBuffer            = "";

uint8_t computeXorChecksum(const String &payload) {
  uint8_t crc = 0;
  for (size_t i = 0; i < payload.length(); ++i) {
    crc ^= static_cast<uint8_t>(payload[i]);
  }
  return crc;
}

float readUltrasonicCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(12);
  digitalWrite(TRIG_PIN, LOW);

  // 25,000 us timeout (~4.25 m) guarantees non-blocking 20 Hz control loop
  unsigned long durationUs = pulseIn(ECHO_PIN, HIGH, 25000UL);
  if (durationUs == 0) {
    return 400.0f;
  }
  return durationUs * 0.017f;
}

void updateSafetyBuzzer(float distCm) {
  if (distCm <= 18.0f) {
    tone(BEEP_PIN, 2000);     // High-frequency emergency stop alert
  } else if (distCm <= 40.0f) {
    tone(BEEP_PIN, 600, 35);  // Low-frequency proximity chirp
  } else {
    noTone(BEEP_PIN);
  }
}

void setMotorPwm(int pinIn1, int pinIn2, int pinPwm, float normSpeed) {
  float clamped = constrain(normSpeed, -1.0f, 1.0f);
  int pwmVal = static_cast<int>(fabs(clamped) * 255.0f);
  if (pwmVal < 12) {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, LOW);
    analogWrite(pinPwm, 0);
  } else if (clamped > 0.0f) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, LOW);
    analogWrite(pinPwm, pwmVal);
  } else {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, HIGH);
    analogWrite(pinPwm, pwmVal);
  }
}

void applyDifferentialTwist(float linearX, float angularZ) {
  float vLeft  = linearX - 0.5f * angularZ * WHEEL_BASE_M;
  float vRight = linearX + 0.5f * angularZ * WHEEL_BASE_M;
  setMotorPwm(PIN_AIN1, PIN_AIN2, PIN_PWMA, vLeft / MAX_WHEEL_SPEED_MPS);
  setMotorPwm(PIN_BIN1, PIN_BIN2, PIN_PWMB, (vRight / MAX_WHEEL_SPEED_MPS) * RIGHT_PWM_COMPENSATION);
}

void processHostVelFrame(const String &line) {
  if (!line.startsWith("$VEL,")) {
    return;
  }
  int lastComma = line.lastIndexOf(',');
  if (lastComma <= 5) {
    return;
  }
  String payload = line.substring(1, lastComma);
  String recvHex = line.substring(lastComma + 1);
  recvHex.trim();
  uint8_t expected = static_cast<uint8_t>(strtol(recvHex.c_str(), nullptr, 16));
  if (computeXorChecksum(payload) != expected) {
    return; // Reject EMI-corrupted command frame
  }

  int c1 = payload.indexOf(',');
  int c2 = payload.indexOf(',', c1 + 1);
  if (c1 < 0 || c2 < 0) {
    return;
  }
  float linX = payload.substring(c1 + 1, c2).toFloat();
  float angZ = payload.substring(c2 + 1).toFloat();
  applyDifferentialTwist(linX, angZ);
  lastCmdRxMs = millis();
}

void pollHostUart() {
  while (Serial.available() > 0) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\n') {
      rxBuffer.trim();
      processHostVelFrame(rxBuffer);
      rxBuffer = "";
    } else if (ch != '\r' && rxBuffer.length() < 64) {
      rxBuffer += ch;
    }
  }
  if (millis() - lastCmdRxMs > CMD_WATCHDOG_MS) {
    applyDifferentialTwist(0.0f, 0.0f); // Fail-safe watchdog brake
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BEEP_PIN, OUTPUT);
  for (int i = 0; i < 4; ++i) {
    pinMode(IR_PINS[i], INPUT);
  }
  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  applyDifferentialTwist(0.0f, 0.0f);
}

void loop() {
  pollHostUart();

  unsigned long nowMs = millis();
  if (nowMs - lastSampleMs < SAMPLE_MS) {
    return;
  }
  lastSampleMs = nowMs;

  float distCm = readUltrasonicCm();
  updateSafetyBuzzer(distCm);

  // Local fail-safe brake if ultrasonic sees critical obstacle regardless of host state
  if (distCm <= 18.0f) {
    applyDifferentialTwist(0.0f, 0.0f);
  }

  char maskStr[5];
  for (int i = 0; i < 4; ++i) {
    maskStr[i] = (digitalRead(IR_PINS[i]) == HIGH) ? '1' : '0';
  }
  maskStr[4] = '\0';

  String body = "SENS," + String(distCm, 1) + "," + String(maskStr);
  uint8_t checksum = computeXorChecksum(body);

  Serial.print("$");
  Serial.print(body);
  Serial.print(",");
  if (checksum < 16) {
    Serial.print("0");
  }
  Serial.println(checksum, HEX);
}
