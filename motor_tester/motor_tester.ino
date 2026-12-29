// Motor tester for an Arduino Duemilanove + Adafruit Motor Shield (V1 or V2).
//
// Single-key commands over serial at 115200 baud; send '?' for the list.
// Only one test runs at a time, and nothing moves until you ask it to.
//
// The shield is driven directly rather than through Adafruit's libraries,
// because the V1 and V2 libraries clash and can't share one sketch.

#include <Servo.h>
#include <Wire.h>

// Must stay above the first function: the Arduino build inserts prototypes there.
enum Mode { IDLE, SERVO_SWEEP, SERVO_CENTRE, DC_MOTOR, STEPPER };

// ---------------------------------------------------------------- settings

const byte SERVO_PINS[2] = {10, 9};  // SER1, SER2 (same on V1 and V2)

// 1000-2000 us is safe for practically any hobby servo. The wide range covers
// more travel, but can push some servos against their end stops.
const int NORMAL_MIN_US = 1000, NORMAL_MAX_US = 2000;
const int WIDE_MIN_US = 600, WIDE_MAX_US = 2400;
const int CENTRE_US = 1500;
// Hard limits for the 'p' command. Many servos stall against their end stops
// well inside this, so find the real range gradually (servo_range_test.py).
const int LIMIT_MIN_US = 450, LIMIT_MAX_US = 2550;
const int SERVO_STEP_US = 10;        // moved every SERVO_TICK_MS
const unsigned long SERVO_TICK_MS = 15;

const int STEPPER_STEPS = 200;       // one turn of a common 1.8 degree motor
const unsigned long STEP_MS = 10;    // 100 steps/s = 30 rpm at 200 steps/turn

// ------------------------------------------------------------ shield driver

byte v2Address = 0;  // I2C address of a V2 shield, or 0 for V1

// V1: a 74HC595 shift register sets direction, Arduino pins do the PWM.
const byte V1_LATCH = 12, V1_CLOCK = 4, V1_ENABLE = 7, V1_DATA = 8;
const byte V1_PWM[4] = {11, 3, 6, 5};
const byte V1_BIT_A[4] = {2, 1, 5, 0};
const byte V1_BIT_B[4] = {3, 4, 7, 6};
byte v1Latch = 0;

// V2: a PCA9685 chip over I2C does everything.
const byte V2_PWM[4] = {8, 13, 2, 7};
const byte V2_IN1[4] = {10, 11, 4, 5};
const byte V2_IN2[4] = {9, 12, 3, 6};

void v1WriteLatch() {
  digitalWrite(V1_LATCH, LOW);
  shiftOut(V1_DATA, V1_CLOCK, MSBFIRST, v1Latch);
  digitalWrite(V1_LATCH, HIGH);
}

void v2WriteReg(byte reg, byte value) {
  Wire.beginTransmission(v2Address);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

void v2SetChannel(byte channel, int duty) {  // duty 0-4096
  // 4096 in the ON or OFF register means fully on or fully off.
  int on = duty >= 4096 ? 4096 : 0;
  int off = duty >= 4096 ? 0 : (duty <= 0 ? 4096 : duty);
  Wire.beginTransmission(v2Address);
  Wire.write(0x06 + 4 * channel);
  Wire.write(lowByte(on));
  Wire.write(highByte(on));
  Wire.write(lowByte(off));
  Wire.write(highByte(off));
  Wire.endTransmission();
}

// motor 0-3 is M1-M4; speed is -255 to 255, and 0 releases the motor.
void setMotor(byte motor, int speed) {
  bool forward = speed > 0, backward = speed < 0;
  int magnitude = min(abs(speed), 255);
  if (v2Address) {
    v2SetChannel(V2_IN1[motor], forward ? 4096 : 0);
    v2SetChannel(V2_IN2[motor], backward ? 4096 : 0);
    v2SetChannel(V2_PWM[motor], magnitude == 255 ? 4096 : magnitude * 16);
  } else {
    bitWrite(v1Latch, V1_BIT_A[motor], forward);
    bitWrite(v1Latch, V1_BIT_B[motor], backward);
    v1WriteLatch();
    analogWrite(V1_PWM[motor], magnitude);
  }
}

void setupShield() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);  // don't hang if the bus is stuck
  for (byte address = 0x60; address < 0x70 && !v2Address; address++) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) v2Address = address;
  }

  if (v2Address) {
    Wire.setClock(400000);
    v2WriteReg(0x00, 0x10);  // sleep: the prescaler can only be set asleep
    v2WriteReg(0xFE, 3);     // about 1.6 kHz PWM
    v2WriteReg(0x00, 0x20);  // wake, with register auto-increment
    delay(5);
  } else {
    pinMode(V1_LATCH, OUTPUT);
    pinMode(V1_CLOCK, OUTPUT);
    pinMode(V1_DATA, OUTPUT);
    digitalWrite(V1_ENABLE, HIGH);  // outputs off until the latch is cleared
    pinMode(V1_ENABLE, OUTPUT);
    for (byte i = 0; i < 4; i++) pinMode(V1_PWM[i], OUTPUT);
    v1WriteLatch();
    digitalWrite(V1_ENABLE, LOW);
  }
  for (byte i = 0; i < 4; i++) setMotor(i, 0);
}

// ------------------------------------------------------------------- tests

Mode mode = IDLE;
byte unit = 0;                // which servo, motor or stepper is under test
unsigned long startedAt = 0;  // when the current test began
unsigned long lastTick = 0;

Servo servos[2];
int servoUs = CENTRE_US;
int servoDirection = 1;
bool wideRange = false;

int stepCount = 0;
int stepDirection = 1;
int dcPhase = -1;

void stopAll() {
  for (byte i = 0; i < 2; i++) servos[i].detach();
  for (byte i = 0; i < 4; i++) setMotor(i, 0);
  mode = IDLE;
}

void start(Mode newMode, byte newUnit) {
  stopAll();
  mode = newMode;
  unit = newUnit;
  startedAt = lastTick = millis();
}

void sweepServo() {
  if (millis() - lastTick < SERVO_TICK_MS) return;
  lastTick = millis();
  int low = wideRange ? WIDE_MIN_US : NORMAL_MIN_US;
  int high = wideRange ? WIDE_MAX_US : NORMAL_MAX_US;
  servoUs += servoDirection * SERVO_STEP_US;
  if (servoUs >= high) { servoUs = high; servoDirection = -1; }
  if (servoUs <= low)  { servoUs = low;  servoDirection = 1; }
  servos[unit].writeMicroseconds(servoUs);
}

// 5 s each way: 2 s speeding up, 1 s flat out, 1.5 s slowing down, 0.5 s off.
void runDcMotor() {
  if (millis() - lastTick < 20) return;
  lastTick = millis();
  unsigned long t = (millis() - startedAt) % 10000;
  int phase = t / 5000;
  t %= 5000;
  int speed;
  if (t < 2000) speed = t * 255 / 2000;
  else if (t < 3000) speed = 255;
  else if (t < 4500) speed = (4500 - t) * 255 / 1500;
  else speed = 0;
  setMotor(unit, phase == 0 ? speed : -speed);

  if (phase != dcPhase) {
    dcPhase = phase;
    Serial.println(phase == 0 ? F("  forward") : F("  reverse"));
  }
}

// One turn each way, with both coils always energised for best torque.
void runStepper() {
  if (millis() - lastTick < STEP_MS) return;
  lastTick = millis();
  static const int COIL_A[4] = {255, -255, -255, 255};
  static const int COIL_B[4] = {255, 255, -255, -255};
  stepCount += stepDirection;
  byte phase = stepCount & 3;
  setMotor(unit * 2, COIL_A[phase]);
  setMotor(unit * 2 + 1, COIL_B[phase]);
  if (stepCount >= STEPPER_STEPS) {
    stepDirection = -1;
    Serial.println(F("  reverse"));
  } else if (stepCount <= 0) {
    stepDirection = 1;
    Serial.println(F("  forward"));
  }
}

// ---------------------------------------------------------------- commands

void printHelp() {
  Serial.println();
  Serial.println(F("=== Motor tester ==="));
  if (v2Address) {
    Serial.print(F("Shield: V2 found at I2C address 0x"));
    Serial.println(v2Address, HEX);
  } else {
    Serial.println(F("Shield: no V2 found, assuming V1"));
  }
  Serial.println(F("  1 2      sweep servo SER1 / SER2"));
  Serial.println(F("  n        hold the last servo at centre"));
  Serial.println(F("  w        switch normal / wide servo range"));
  Serial.println(F("  p2 1500  hold servo 2 at 1500 us (450-2550)"));
  Serial.println(F("  a b c d  run DC motor M1 / M2 / M3 / M4"));
  Serial.println(F("  x y      run stepper on M1+M2 / M3+M4"));
  Serial.println(F("  0        stop everything (space works too)"));
  Serial.println(F("  ?        show this list"));
}

byte lastServo = 0;

void handleCommand(char c) {
  switch (c) {
    case '1': case '2':
      lastServo = c - '1';
      start(SERVO_SWEEP, lastServo);
      servoUs = CENTRE_US;
      servoDirection = 1;
      servos[unit].writeMicroseconds(servoUs);  // so attach() starts centred
      servos[unit].attach(SERVO_PINS[unit], LIMIT_MIN_US, LIMIT_MAX_US);
      Serial.print(F("Sweeping servo SER"));
      Serial.println(unit + 1);
      break;
    case 'n':
      start(SERVO_CENTRE, lastServo);
      servos[unit].attach(SERVO_PINS[unit], LIMIT_MIN_US, LIMIT_MAX_US);
      servos[unit].writeMicroseconds(CENTRE_US);
      Serial.print(F("Holding centre on servo SER"));
      Serial.println(unit + 1);
      break;
    case 'p': {  // p<servo> <microseconds>, e.g. "p2 1500": hold that position
      long which = Serial.parseInt();
      long us = Serial.parseInt();
      if ((which != 1 && which != 2) || us < LIMIT_MIN_US || us > LIMIT_MAX_US) {
        Serial.println(F("Use p<servo> <us>, e.g. p2 1500 (servo 1-2, 450-2550 us)"));
        break;
      }
      // Each servo holds its own position, so both can be driven together
      // (e.g. a pan/tilt gimbal). Anything else running is stopped first.
      if (mode != SERVO_CENTRE) start(SERVO_CENTRE, which - 1);
      unit = lastServo = which - 1;
      if (!servos[unit].attached()) {
        servos[unit].writeMicroseconds(us);  // so attach() starts at the target
        servos[unit].attach(SERVO_PINS[unit], LIMIT_MIN_US, LIMIT_MAX_US);
      }
      servos[unit].writeMicroseconds(us);
      Serial.print(F("pos "));
      Serial.print(which);
      Serial.print(' ');
      Serial.println(us);
      break;
    }
    case 'w':
      wideRange = !wideRange;
      Serial.println(wideRange ? F("Servo range: wide, 600-2400 us. Stop if it buzzes at the ends.")
                               : F("Servo range: normal, 1000-2000 us"));
      break;
    case 'a': case 'b': case 'c': case 'd':
      start(DC_MOTOR, c - 'a');
      dcPhase = -1;
      Serial.print(F("Running DC motor M"));
      Serial.println(unit + 1);
      break;
    case 'x': case 'y':
      start(STEPPER, c - 'x');
      stepCount = 0;
      stepDirection = 1;
      Serial.println(unit == 0 ? F("Running stepper on M1+M2") : F("Running stepper on M3+M4"));
      break;
    case '0': case ' ':
      stopAll();
      Serial.println(F("Stopped"));
      break;
    case '?': case 'h':
      printHelp();
      break;
    case '\r': case '\n':
      break;
    default:
      Serial.println(F("Unknown command, send ? for the list"));
  }
}

void setup() {
  setupShield();
  Serial.begin(115200);
  Serial.setTimeout(200);  // for reading the numbers after 'p'

  printHelp();
}

void loop() {
  if (Serial.available()) handleCommand(Serial.read());
  switch (mode) {
    case SERVO_SWEEP: sweepServo(); break;
    case DC_MOTOR: runDcMotor(); break;
    case STEPPER: runStepper(); break;
    default: break;
  }
}
