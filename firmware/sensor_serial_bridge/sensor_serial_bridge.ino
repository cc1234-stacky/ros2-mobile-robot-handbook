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
// Wheel track (left/right wheel centre distance). Must match URDF/CAD: 145 mm.
const float WHEEL_BASE_M            = 0.145f;
const float MAX_WHEEL_SPEED_MPS     = 0.45f;
const float RIGHT_PWM_COMPENSATION  = 1.00f; // Adjust if open-loop straight drive drifts
const unsigned long SAMPLE_MS       = 50UL;  // 20 Hz IR + $SENS telemetry scheduler
const unsigned long ULTRASONIC_MIN_PERIOD_MS = 60UL; // >= 60 ms HC-SR04 datasheet cycle (prevents echo crosstalk)
const unsigned long CMD_WATCHDOG_MS = 500UL; // Auto-stop motors if host UART drops

unsigned long lastSampleMs     = 0;
unsigned long lastUltrasonicMs = 0;
unsigned long lastCmdRxMs      = 0;
float cachedDistCm             = -1.0f;
bool ultrasonicInit            = false;
String rxBuffer                = "";

// Latched emergency stop: set when a valid ultrasonic reading is <= 18 cm.
// While latched, forward and in-place-turn $VEL commands are stopped
// (reverse is allowed while ultrasonic is healthy; when invalidRangeStreak >= 3
// reverse is clamped to [-INVALID_CREEP_MAX_MPS, 0] with angZ = 0, and
// invalidRangeStreak >= 20 forces a full all-direction stop overriding ESTOP).
// Clears only after ESTOP_CLEAR_SAMPLES consecutive valid readings >= 22 cm,
// so a host command cannot override the brake between 50 ms samples.
bool estopLatched = false;
uint8_t estopClearCount = 0;
const uint8_t ESTOP_CLEAR_SAMPLES = 3;

// Local sensor-fault protection for repeated invalid ultrasonic (-1.0) frames
// (aligned with STM32 safety_fsm.c):
//   - >= 3 consecutive invalid samples -> symmetric |linX| <= 0.08 m/s & angZ = 0
//     (applies to both forward and reverse, including reverse under ESTOP)
//   - >= 20 consecutive fresh invalid samples (~2 s @ ~10 Hz HC-SR04 cycle) -> full all-direction stop
//     (overrides ESTOP reverse escape)
uint8_t invalidRangeStreak = 0;
const uint8_t INVALID_CREEP_SAMPLES = 3;
const uint8_t INVALID_STOP_SAMPLES  = 20;
const float INVALID_CREEP_MAX_MPS   = 0.08f;

// Buzzer is driven from Timer1 (see setBuzzerFreq), NOT tone(): on
// ATmega328P tone() uses Timer2, which also generates PWM on D3/D11 --
// exactly the two motor PWM pins. Timer1 PWM pins (D9/D10) are only used
// as digital direction outputs here (no analogWrite/Servo on D9/D10), so
// Timer1 is free. D8 is not a Timer1 OC pin: the ISR software-toggles it.
volatile uint16_t buzzerFreqHz = 0;
unsigned long buzzerOffMs = 0;  // 0 = sound until changed

ISR(TIMER1_COMPA_vect) {
  if (buzzerFreqHz > 0) {
    digitalWrite(BEEP_PIN, !digitalRead(BEEP_PIN));
  }
}

void setBuzzerFreq(uint16_t freqHz, unsigned long durationMs = 0) {
  noInterrupts();
  uint16_t prevFreq = buzzerFreqHz;
  interrupts();
  if (freqHz == prevFreq && durationMs == 0) {
    return;
  }
  buzzerOffMs = (durationMs > 0) ? (millis() + durationMs) : 0;
  if (freqHz == 0) {
    noInterrupts();
    buzzerFreqHz = 0;
    interrupts();
    digitalWrite(BEEP_PIN, LOW);
    return;
  }
  // CTC mode, prescaler 64: OCR1A = F_CPU / (2 * 64 * freq) - 1
  uint16_t ocr = static_cast<uint16_t>(F_CPU / (128UL * freqHz) - 1UL);
  noInterrupts();
  buzzerFreqHz = freqHz;
  OCR1A = ocr;
  interrupts();
}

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

  // NOTE: pulseIn() blocks for up to 25 ms on timeout (half the 50 ms sample
  // period); the loop is therefore not strictly non-blocking.
  // Timeout means "no echo": either nothing within ~4 m or the sensor/wiring
  // failed -- the two are indistinguishable. Report -1.0 (invalid) instead of
  // pretending the path is clear at 400 cm; the host degrades speed on
  // repeated invalid samples (see pid_track_avoid_node.update_range).
  unsigned long durationUs = pulseIn(ECHO_PIN, HIGH, 25000UL);
  if (durationUs == 0) {
    return -1.0f;
  }
  return durationUs * 0.017f;
}

void updateSafetyBuzzer(float distCm) {
  if (distCm < 0.0f) {
    setBuzzerFreq(0);
  } else if (distCm <= 18.0f) {
    setBuzzerFreq(2000);        // High-frequency emergency stop alert
  } else if (distCm <= 40.0f) {
    setBuzzerFreq(600, 35);     // Low-frequency proximity chirp
  } else {
    setBuzzerFreq(0);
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
  if (recvHex.length() != 2) {
    return; // Require exactly one hex byte for the XOR checksum
  }
  for (size_t i = 0; i < 2; ++i) {
    char c = recvHex[i];
    bool isHex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
    if (!isHex) {
      return;
    }
  }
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
  if (!isfinite(linX) || !isfinite(angZ)) {
    return; // Reject NaN/Inf without refreshing the 500 ms watchdog
  }
  lastCmdRxMs = millis();
  // Priority order (aligned with STM32 safety_fsm.c):
  //   1) invalidRangeStreak >= 20 -> full all-direction fail-safe stop (overrides ESTOP)
  //   2) estopLatched -> forward / in-place turn stopped; reverse allowed while healthy,
  //      clamped to [-INVALID_CREEP_MAX_MPS, 0] with angZ = 0 when invalidRangeStreak >= 3
  //   3) invalidRangeStreak >= 3 -> symmetric |linX| <= INVALID_CREEP_MAX_MPS, angZ = 0
  if (invalidRangeStreak >= INVALID_STOP_SAMPLES) {
    applyDifferentialTwist(0.0f, 0.0f);
    return;  // Persistent ultrasonic failure (>= 20 samples): full stop in all directions
  }
  if (estopLatched) {
    if (linX < 0.0f) {
      if (invalidRangeStreak >= INVALID_CREEP_SAMPLES) {
        linX = constrain(linX, -INVALID_CREEP_MAX_MPS, 0.0f);
        angZ = 0.0f;
      }
    } else {
      // Latched e-stop: forward, zero, or in-place turn stopped (turning can
      // sweep the chassis into the obstacle). While readings stay invalid (-1)
      // the latch cannot clear; back away within limits or reset.
      applyDifferentialTwist(0.0f, 0.0f);
      return;
    }
  } else if (invalidRangeStreak >= INVALID_CREEP_SAMPLES) {
    // Short ultrasonic dropout (>= 3 samples): symmetric |linX| clamp and zero angular rate
    // (no reverse exemption).
    linX = constrain(linX, -INVALID_CREEP_MAX_MPS, INVALID_CREEP_MAX_MPS);
    angZ = 0.0f;
  }
  applyDifferentialTwist(linX, angZ);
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

  // Timer1 CTC @ prescaler 64 for the buzzer (keeps Timer2 PWM on D3/D11
  // for the motors untouched; do not call tone()/noTone() in this sketch).
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11) | (1 << CS10);
  TCNT1 = 0;
  OCR1A = 124;
  TIMSK1 = (1 << OCIE1A);
  interrupts();
}

void loop() {
  pollHostUart();
  if (buzzerOffMs != 0 && millis() >= buzzerOffMs) {
    setBuzzerFreq(0);
  }

  unsigned long nowMs = millis();
  if (nowMs - lastSampleMs < SAMPLE_MS) {
    return;
  }
  lastSampleMs = nowMs;

  // Trigger HC-SR04 at >= 60 ms post-echo spacing (every 2nd 50 ms tick => ~10 Hz)
  // per datasheet to avoid reverberation crosstalk, while keeping 20 Hz IR + $SENS TX.
  if (!ultrasonicInit || (nowMs - lastUltrasonicMs >= ULTRASONIC_MIN_PERIOD_MS)) {
    cachedDistCm = readUltrasonicCm();
    lastUltrasonicMs = millis();
    ultrasonicInit = true;
    updateSafetyBuzzer(cachedDistCm);

    // Latched local fail-safe brake, independent of host state. Invalid
    // readings (-1) do not clear estopLatched, and also escalate local
    // sensor-fault protection (creep after 3 fresh samples, stop after 20).
    if (cachedDistCm < 0.0f) {
      if (invalidRangeStreak < 255) {
        ++invalidRangeStreak;
      }
      estopClearCount = 0;
      if (invalidRangeStreak >= INVALID_STOP_SAMPLES) {
        applyDifferentialTwist(0.0f, 0.0f);
      }
    } else {
      invalidRangeStreak = 0;
      if (cachedDistCm <= 18.0f) {
        estopLatched = true;
        estopClearCount = 0;
        applyDifferentialTwist(0.0f, 0.0f);
      } else if (estopLatched && cachedDistCm >= 22.0f) {
        if (++estopClearCount >= ESTOP_CLEAR_SAMPLES) {
          estopLatched = false;
          estopClearCount = 0;
        }
      } else {
        estopClearCount = 0;
      }
    }
  }

  float distCm = cachedDistCm;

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
