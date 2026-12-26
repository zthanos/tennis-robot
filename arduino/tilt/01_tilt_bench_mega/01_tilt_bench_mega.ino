/*
 * 01_tilt_bench_mega.ino - table test of the P2-108f tilt screw (phase 1)
 * -----------------------------------------------------------------------
 * Arduino Mega 2560 -> BTS7960 #3 -> one FIT0186 -> GT2 1:1 -> Tr8x2 screw.
 * No limit switches are fitted yet, so the only motion is a short jog whose
 * length is measured by the motor encoder. The host (scripts/
 * tilt_bench_panel.py) owns the position, direction and travel limits.
 *
 * Serial, 115200 baud, newline terminated:
 *   ARM | DISARM | STOP | ZERO | PING | STATUS | ID
 *   J <signed_counts> <pwm>   sign +: RPWM, -: LPWM
 *
 * Every jog ends at the first of: encoder target, stall, time limit, STOP,
 * E-stop, or no host heartbeat for 300 ms.
 *
 * E-stop contact is NC to GND (as in drive_test_mega): LOW = healthy,
 * HIGH = pressed or cable unplugged. NOTE: 07_dual_intake_mega_bench reads
 * this pin the other way round and must not be used with this wiring.
 * D33 is a status input only: the bench supply OUTPUT key cuts motor power.
 */

#include <Arduino.h>

// BTS7960 #3 (tilt), R_EN and L_EN tied.
const uint8_t TILT_RPWM_PIN = 44;
const uint8_t TILT_LPWM_PIN = 45;
const uint8_t TILT_EN_PIN = 40;
// FIT0186 encoder, port K pin-change interrupt.
const uint8_t TILT_ENC_A_PIN = A10;  // PK2 / PCINT18
const uint8_t TILT_ENC_B_PIN = A11;  // PK3
const uint8_t ESTOP_PIN = 33;
const uint8_t ARMED_LED_PIN = 34;

const unsigned long BAUD = 115200;
// Other BTS7960 channels, held off: drive L, drive R, spare.
const uint8_t OTHER_OUTPUTS[] = {5, 6, 30, 9, 10, 31, 46, 11, 42};

const uint8_t MAX_PWM = 90;
const long MAX_JOG_COUNTS = 750;            // ~2.1 mm of nut travel
const unsigned long MAX_JOG_MS = 4000;
const unsigned long STALL_GRACE_MS = 250;
const unsigned long STALL_WINDOW_MS = 150;
const long STALL_MIN_COUNTS = 3;
const unsigned long HOST_TIMEOUT_MS = 300;
const unsigned long TELEMETRY_MS = 50;

enum BenchState : uint8_t { DISARMED = 0, ARMED = 1, ESTOPPED = 2, FAULTED = 3, MOVING = 4 };

volatile int32_t encoderCount = 0;
volatile bool previousA = false;

BenchState state = DISARMED;
int16_t commandedPwm = 0;
int32_t jogStartCount = 0;
long jogTarget = 0;
unsigned long jogStartedMs = 0;
int32_t stallCount = 0;
unsigned long stallCheckedMs = 0;
unsigned long lastHostMs = 0;
unsigned long lastTelemetryMs = 0;
char rxBuffer[40];
uint8_t rxLength = 0;
bool rxOverflow = false;

ISR(PCINT2_vect) {
  const uint8_t pins = PINK;
  const bool a = (pins & _BV(2)) != 0;
  // Rising A only: 16 x 43.8 = 700.8 counts per output revolution.
  if (a && !previousA) encoderCount += ((pins & _BV(3)) != 0) ? 1 : -1;
  previousA = a;
}

int32_t readCount() {
  noInterrupts();
  const int32_t value = encoderCount;
  interrupts();
  return value;
}

bool estopHealthy() { return digitalRead(ESTOP_PIN) == LOW; }

void applyMotor(int16_t pwm) {
  digitalWrite(TILT_EN_PIN, LOW);
  analogWrite(TILT_RPWM_PIN, pwm > 0 ? pwm : 0);
  analogWrite(TILT_LPWM_PIN, pwm < 0 ? -pwm : 0);
  if (pwm != 0) digitalWrite(TILT_EN_PIN, HIGH);
  commandedPwm = pwm;
}

void setState(BenchState next) {
  state = next;
  digitalWrite(ARMED_LED_PIN, (next == ARMED || next == MOVING) ? HIGH : LOW);
}

void reportJog(const __FlashStringHelper *reason) {
  Serial.print(F("JOG,"));
  Serial.print(reason); Serial.print(',');
  Serial.print(readCount() - jogStartCount); Serial.print(',');
  Serial.println(millis() - jogStartedMs);
}

void fault(const __FlashStringHelper *reason) {
  const bool moving = state == MOVING;
  applyMotor(0);
  setState(FAULTED);
  if (moving) reportJog(reason);
  Serial.print(F("FAULT,"));
  Serial.println(reason);
}

void finishJog(const __FlashStringHelper *reason) {
  applyMotor(0);
  setState(ARMED);
  reportJog(reason);
}

void sendTelemetry() {
  Serial.print(F("T,"));
  Serial.print(millis()); Serial.print(',');
  Serial.print((int)state); Serial.print(',');
  Serial.print(readCount()); Serial.print(',');
  Serial.print(commandedPwm); Serial.print(',');
  Serial.println(estopHealthy() ? 0 : 1);
}

void startJog(const char *args) {
  long counts = 0;
  int pwm = 0;
  if (sscanf(args, "%ld %d", &counts, &pwm) != 2 || counts == 0 ||
      counts > MAX_JOG_COUNTS || counts < -MAX_JOG_COUNTS ||
      pwm <= 0 || pwm > MAX_PWM) {
    Serial.println(F("ERR,JOG_ARGS"));
    return;
  }
  if (state != ARMED || !estopHealthy()) {
    Serial.println(F("ERR,NOT_ARMED_OR_BUSY"));
    return;
  }
  jogStartCount = stallCount = readCount();
  jogTarget = counts > 0 ? counts : -counts;
  jogStartedMs = stallCheckedMs = millis();
  setState(MOVING);
  Serial.println(F("OK,JOG"));
  applyMotor(counts > 0 ? pwm : -pwm);
}

void handleLine(const char *line) {
  lastHostMs = millis();
  if (strcmp(line, "PING") == 0) return;
  if (strcmp(line, "STOP") == 0) {
    if (state == MOVING) finishJog(F("STOP"));
    else applyMotor(0);
    Serial.println(F("OK,STOP"));
  } else if (strcmp(line, "DISARM") == 0) {
    if (state == MOVING) finishJog(F("STOP"));
    applyMotor(0);
    setState(estopHealthy() ? DISARMED : ESTOPPED);
    Serial.println(F("OK,DISARMED"));
  } else if (strcmp(line, "ARM") == 0) {
    if (!estopHealthy()) Serial.println(F("ERR,ESTOP_OPEN"));
    else if (state == MOVING) Serial.println(F("ERR,BUSY"));
    else if (state == FAULTED) Serial.println(F("ERR,FAULTED_DISARM_FIRST"));
    else { setState(ARMED); Serial.println(F("OK,ARMED")); }
  } else if (strcmp(line, "ZERO") == 0) {
    if (state == MOVING) { Serial.println(F("ERR,BUSY")); return; }
    noInterrupts();
    encoderCount = 0;
    interrupts();
    Serial.println(F("OK,ZERO"));
  } else if (strcmp(line, "ID") == 0) {
    Serial.println(F("ID,TILT_BENCH_MEGA,1"));
  } else if (strcmp(line, "STATUS") == 0) {
    sendTelemetry();
  } else if (strncmp(line, "J ", 2) == 0) {
    startJog(line + 2);
  } else {
    Serial.println(F("ERR,UNKNOWN"));
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (rxOverflow) Serial.println(F("ERR,LINE_TOO_LONG"));
      else if (rxLength > 0) { rxBuffer[rxLength] = '\0'; handleLine(rxBuffer); }
      rxLength = 0;
      rxOverflow = false;
    } else if (rxLength < sizeof(rxBuffer) - 1) {
      rxBuffer[rxLength++] = c;
    } else {
      rxOverflow = true;
    }
  }
}

void updateJog(unsigned long now) {
  if (state != MOVING) return;
  const int32_t count = readCount();
  if (labs(count - jogStartCount) >= jogTarget) { finishJog(F("DONE")); return; }
  if (now - jogStartedMs >= MAX_JOG_MS) { fault(F("JOG_TIMEOUT")); return; }
  if (now - jogStartedMs < STALL_GRACE_MS) return;
  if (now - stallCheckedMs < STALL_WINDOW_MS) return;
  if (labs(count - stallCount) < STALL_MIN_COUNTS) { fault(F("STALL")); return; }
  stallCount = count;
  stallCheckedMs = now;
}

void setup() {
  for (uint8_t i = 0; i < sizeof(OTHER_OUTPUTS); ++i) {
    pinMode(OTHER_OUTPUTS[i], OUTPUT);
    digitalWrite(OTHER_OUTPUTS[i], LOW);
  }
  pinMode(TILT_EN_PIN, OUTPUT);
  pinMode(TILT_RPWM_PIN, OUTPUT);
  pinMode(TILT_LPWM_PIN, OUTPUT);
  applyMotor(0);
  pinMode(TILT_ENC_A_PIN, INPUT_PULLUP);
  pinMode(TILT_ENC_B_PIN, INPUT_PULLUP);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(ARMED_LED_PIN, OUTPUT);
  setState(DISARMED);

  noInterrupts();
  previousA = (PINK & _BV(2)) != 0;
  PCIFR = _BV(PCIF2);
  PCMSK2 |= _BV(PCINT18);
  PCICR |= _BV(PCIE2);
  interrupts();

  Serial.begin(BAUD);
  Serial.println(F("READY,TILT_BENCH_MEGA,1,DISARMED"));
}

void loop() {
  pollSerial();
  // Read the clock after serial handling: a command may just have set
  // lastHostMs, and an older "now" would underflow the timeout.
  const unsigned long now = millis();
  if (!estopHealthy() && state != ESTOPPED) {
    if (state == MOVING) finishJog(F("ESTOP"));
    applyMotor(0);
    setState(ESTOPPED);
    Serial.println(F("ESTOP,OPEN"));
  } else if (estopHealthy() && state == ESTOPPED) {
    setState(DISARMED);
    Serial.println(F("ESTOP,CLOSED"));
  }
  if ((state == ARMED || state == MOVING) && now - lastHostMs > HOST_TIMEOUT_MS) {
    fault(F("HOST_TIMEOUT"));
  }
  updateJog(now);
  if (now - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = now;
    sendTelemetry();
  }
}
