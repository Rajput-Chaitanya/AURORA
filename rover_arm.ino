/*
  ============================================================================
  RC ROVER + ROBOTIC ARM CONTROLLER
  ============================================================================
  Hardware:
    - Arduino Uno
    - Raspberry Pi (sends commands over USB serial, i.e. Serial @ USB port)
    - 4x DC motors, skid-steer, driven through 1x L298N dual H-bridge
        - L298N channel A -> LEFT side motors (front-left + rear-left in parallel)
        - L298N channel B -> RIGHT side motors (front-right + rear-right in parallel)
    - 4x servos on the arm:
        - 2x shoulder servos, mechanically mirrored, must move in OPPOSITE
          directions (mirror angle math) so they push/pull together
        - 1x elbow servo
        - 1x gripper servo

  Serial protocol (from Raspberry Pi -> Arduino, USB serial):
    Text-based, newline-terminated, e.g.:

        M,150,-150\n            -> Move: leftSpeed=150, rightSpeed=-150  (range -255..255)
        A,90,90,45,0\n          -> Arm:  shoulder,elbow,gripper angles (see below)
        S\n                     -> STOP everything (motors to 0; arm holds position)
        H\n                     -> Home: arm to safe home pose, motors stopped

    Combined single-line command (recommended, one packet per control tick):
        M,150,-150;A,90,45,0\n

    Field meanings for "A" (arm):
        A,<shoulderAngle>,<elbowAngle>,<gripperAngle>
        - shoulderAngle: logical 0-180, applied as-is to shoulder servo 1,
          and mirrored (180 - angle) to shoulder servo 2, since they're
          reverse-mounted and must rotate opposite ways to act together.
        - elbowAngle: 0-180, applied directly.
        - gripperAngle: 0-180 (e.g. 0 = closed, 180 = open, tune to your gripper).

    Field meanings for "M" (motors):
        M,<leftSpeed>,<rightSpeed>
        - leftSpeed / rightSpeed: -255..255. Sign = direction, magnitude = PWM speed.
        - Skid steer: to turn in place, send opposite signs
          (e.g. M,150,-150 spins right in place).

    Any malformed line is ignored safely (no crash, no undefined motion).
    If no valid command is received for FAILSAFE_TIMEOUT_MS, motors auto-stop
    (arm holds last commanded position -- servos don't have a "neutral" stop).

  Wiring reference (edit pin numbers below to match your actual build):
    L298N:
        ENA -> D5   (PWM, left side speed)
        IN1 -> D4
        IN2 -> D3   NOTE: avoid D9/D10 for L298N if using Servo lib (see below)
        ENB -> D6   (PWM, right side speed)
        IN3 -> D7
        IN4 -> D8

    Servos (all standard hobby servos, 5V, common ground with Arduino & Pi):
        Shoulder servo 1 -> D9
        Shoulder servo 2 -> D10   (mirrored angle)
        Elbow servo      -> D11
        Gripper servo    -> D12

  IMPORTANT TIMER / PWM NOTE:
    The Arduino Servo library on Uno hijacks Timer1, which changes/steals
    PWM behavior on pins D9 and D10 (they become servo-only while any Servo
    object exists). That's fine here since D9/D10 ARE assigned to servos.
    Just do NOT also try to use D9/D10 for L298N ENA/ENB -- that conflict is
    exactly what got flagged during planning. ENA/ENB are on D5/D6 instead,
    which use Timer0 PWM (shared with millis()/delay() -- still safe to use
    normally, just don't disable Timer0).

  Power note:
    Servos + motors should NOT share the Arduino's 5V regulator for power.
    Motors run off the L298N's own supply; servos should get 5V from a
    separate BEC/UBEC or the Pi's 5V rail (with a COMMON GROUND to Arduino
    and L298N) -- do not power 4 servos off the Uno's onboard 5V pin, it
    will brown out.
  ============================================================================
*/

#include <Servo.h>

// ----------------------------------------------------------------------------
// PIN CONFIGURATION -- edit to match your wiring
// ----------------------------------------------------------------------------

// L298N - Left side (Channel A)
const uint8_t PIN_ENA = 5;   // PWM speed, left side
const uint8_t PIN_IN1 = 4;
const uint8_t PIN_IN2 = 3;

// L298N - Right side (Channel B)
const uint8_t PIN_ENB = 6;   // PWM speed, right side
const uint8_t PIN_IN3 = 7;
const uint8_t PIN_IN4 = 8;

// Servos
const uint8_t PIN_SHOULDER_1 = 9;   // primary shoulder
const uint8_t PIN_SHOULDER_2 = 10;  // mirrored shoulder (reverse-mounted)
const uint8_t PIN_ELBOW      = 11;
const uint8_t PIN_GRIPPER    = 12;

// Optional status LED (onboard LED on most Unos is pin 13)
const uint8_t PIN_STATUS_LED = 13;

// ----------------------------------------------------------------------------
// TUNABLE CONSTANTS
// ----------------------------------------------------------------------------

const unsigned long SERIAL_BAUD = 115200;   // match this on the Pi side

// If no valid command arrives within this window, motors are force-stopped.
// Prevents a runaway rover if the Pi crashes / USB disconnects mid-drive.
const unsigned long FAILSAFE_TIMEOUT_MS = 1000;

// Arm home pose (applied at boot and on "H" command)
const int HOME_SHOULDER_ANGLE = 90;   // logical angle, mirrored automatically
const int HOME_ELBOW_ANGLE    = 90;
const int HOME_GRIPPER_ANGLE  = 90;

// Shoulder mirroring: servo2 = SHOULDER_MIRROR_OFFSET - servo1
// Standard mirror is (180 - angle). If your linkage needs a different
// offset/center, change this single constant.
const int SHOULDER_MIRROR_OFFSET = 180;

// Clamp servo angles to a safe mechanical range (edit per your build to
// avoid over-rotating a joint into its own linkage/frame).
const int SHOULDER_MIN = 0,   SHOULDER_MAX = 180;
const int ELBOW_MIN    = 0,   ELBOW_MAX    = 180;
const int GRIPPER_MIN  = 0,   GRIPPER_MAX  = 180;

// Motor speed clamp (PWM 0-255)
const int MOTOR_SPEED_MIN = -255;
const int MOTOR_SPEED_MAX = 255;

// Max line length we'll accept from serial before discarding as garbage
const uint8_t SERIAL_LINE_MAX = 64;

// ----------------------------------------------------------------------------
// GLOBAL STATE
// ----------------------------------------------------------------------------

Servo shoulderServo1;
Servo shoulderServo2;
Servo elbowServo;
Servo gripperServo;

char lineBuf[SERIAL_LINE_MAX];
uint8_t lineLen = 0;

unsigned long lastCommandMs = 0;
bool motorsAreStopped = true;

// Track current commanded state (useful for debugging / future telemetry back to Pi)
int currentLeftSpeed = 0;
int currentRightSpeed = 0;
int currentShoulderAngle = HOME_SHOULDER_ANGLE;
int currentElbowAngle = HOME_ELBOW_ANGLE;
int currentGripperAngle = HOME_GRIPPER_ANGLE;

// ----------------------------------------------------------------------------
// UTILITY: clamp
// ----------------------------------------------------------------------------
long clampLong(long v, long lo, long hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// ----------------------------------------------------------------------------
// MOTOR CONTROL (skid steer via L298N)
// ----------------------------------------------------------------------------

// Drive one channel given a signed speed (-255..255).
// dirPinA/dirPinB set direction, enPin sets PWM speed magnitude.
void driveChannel(uint8_t enPin, uint8_t dirPinA, uint8_t dirPinB, int speed) {
  speed = clampLong(speed, MOTOR_SPEED_MIN, MOTOR_SPEED_MAX);

  if (speed > 0) {
    digitalWrite(dirPinA, HIGH);
    digitalWrite(dirPinB, LOW);
  } else if (speed < 0) {
    digitalWrite(dirPinA, LOW);
    digitalWrite(dirPinB, HIGH);
  } else {
    // Brake-ish stop: both direction pins LOW (coast). For active braking,
    // set both HIGH instead -- coasting is gentler on gearboxes/battery.
    digitalWrite(dirPinA, LOW);
    digitalWrite(dirPinB, LOW);
  }

  analogWrite(enPin, (uint8_t)abs(speed));
}

void setMotors(int leftSpeed, int rightSpeed) {
  leftSpeed  = clampLong(leftSpeed, MOTOR_SPEED_MIN, MOTOR_SPEED_MAX);
  rightSpeed = clampLong(rightSpeed, MOTOR_SPEED_MIN, MOTOR_SPEED_MAX);

  currentLeftSpeed = leftSpeed;
  currentRightSpeed = rightSpeed;

  driveChannel(PIN_ENA, PIN_IN1, PIN_IN2, leftSpeed);
  driveChannel(PIN_ENB, PIN_IN3, PIN_IN4, rightSpeed);

  motorsAreStopped = (leftSpeed == 0 && rightSpeed == 0);
}

void stopMotors() {
  setMotors(0, 0);
}

// ----------------------------------------------------------------------------
// ARM CONTROL
// ----------------------------------------------------------------------------

void setShoulderAngle(int angle) {
  angle = clampLong(angle, SHOULDER_MIN, SHOULDER_MAX);
  currentShoulderAngle = angle;

  int mirrored = SHOULDER_MIRROR_OFFSET - angle;
  mirrored = clampLong(mirrored, SHOULDER_MIN, SHOULDER_MAX);

  shoulderServo1.write(angle);
  shoulderServo2.write(mirrored);
}

void setElbowAngle(int angle) {
  angle = clampLong(angle, ELBOW_MIN, ELBOW_MAX);
  currentElbowAngle = angle;
  elbowServo.write(angle);
}

void setGripperAngle(int angle) {
  angle = clampLong(angle, GRIPPER_MIN, GRIPPER_MAX);
  currentGripperAngle = angle;
  gripperServo.write(angle);
}

void homeArm() {
  setShoulderAngle(HOME_SHOULDER_ANGLE);
  setElbowAngle(HOME_ELBOW_ANGLE);
  setGripperAngle(HOME_GRIPPER_ANGLE);
}

// ----------------------------------------------------------------------------
// SERIAL COMMAND PARSING
// ----------------------------------------------------------------------------
// Parses one full line (already stripped of \n) and dispatches it.
// Supports multiple ';'-separated segments in one line, e.g:
//   M,150,-150;A,90,45,0
//
// Each segment starts with a command letter followed by comma-separated
// integer args. Unknown or malformed segments are skipped (not fatal).

int parseIntArg(char* &cursor, bool &ok) {
  // Expects cursor to point just after a comma (or at start of number),
  // parses an optional-sign integer, advances cursor past it.
  ok = false;
  if (cursor == nullptr || *cursor == '\0') return 0;

  char* end;
  long val = strtol(cursor, &end, 10);
  if (end == cursor) {
    return 0; // no digits found
  }
  ok = true;
  cursor = end;
  return (int)val;
}

// Advance cursor past a single comma if present; returns true if found.
bool skipComma(char* &cursor) {
  if (cursor != nullptr && *cursor == ',') {
    cursor++;
    return true;
  }
  return false;
}

void handleMotorSegment(char* args) {
  // args points right after "M,"
  bool ok1, ok2;
  char* cursor = args;
  int leftSpeed  = parseIntArg(cursor, ok1);
  if (!skipComma(cursor)) { return; }
  int rightSpeed = parseIntArg(cursor, ok2);

  if (ok1 && ok2) {
    setMotors(leftSpeed, rightSpeed);
    lastCommandMs = millis();
  }
  // else: malformed -- silently ignore this segment, keep last known state
}

void handleArmSegment(char* args) {
  // args points right after "A,"
  bool ok1, ok2, ok3;
  char* cursor = args;

  int shoulderAngle = parseIntArg(cursor, ok1);
  if (!skipComma(cursor)) { return; }
  int elbowAngle = parseIntArg(cursor, ok2);
  if (!skipComma(cursor)) { return; }
  int gripperAngle = parseIntArg(cursor, ok3);

  if (ok1 && ok2 && ok3) {
    setShoulderAngle(shoulderAngle);
    setElbowAngle(elbowAngle);
    setGripperAngle(gripperAngle);
    lastCommandMs = millis();
  }
}

void handleStopSegment() {
  stopMotors();
  lastCommandMs = millis();
}

void handleHomeSegment() {
  homeArm();
  stopMotors();
  lastCommandMs = millis();
}

// Splits the full line on ';' and dispatches each segment by its leading letter.
void processLine(char* line) {
  char* segment = line;

  while (segment != nullptr && *segment != '\0') {
    // find next ';' or end of string
    char* nextSemi = strchr(segment, ';');
    if (nextSemi != nullptr) {
      *nextSemi = '\0'; // terminate this segment
    }

    // Trim leading whitespace, just in case
    while (*segment == ' ' || *segment == '\t') segment++;

    if (*segment != '\0') {
      char cmd = segment[0];
      // args start after "X," (skip letter + comma if present)
      char* args = segment + 1;
      if (*args == ',') args++;

      switch (cmd) {
        case 'M': case 'm':
          handleMotorSegment(args);
          break;
        case 'A': case 'a':
          handleArmSegment(args);
          break;
        case 'S': case 's':
          handleStopSegment();
          break;
        case 'H': case 'h':
          handleHomeSegment();
          break;
        default:
          // Unknown command letter -- ignore this segment only
          break;
      }
    }

    if (nextSemi == nullptr) break;
    segment = nextSemi + 1;
  }
}

// Reads available serial bytes, assembles them into lineBuf until '\n',
// then hands the completed line to processLine(). Non-blocking.
void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') {
      continue; // ignore CR, wait for LF
    }

    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      if (lineLen > 0) {
        processLine(lineBuf);
      }
      lineLen = 0;
      continue;
    }

    if (lineLen < (SERIAL_LINE_MAX - 1)) {
      lineBuf[lineLen++] = c;
    } else {
      // Line too long -- drop it (reset buffer) to avoid corrupting parser
      lineLen = 0;
    }
  }
}

// ----------------------------------------------------------------------------
// FAILSAFE
// ----------------------------------------------------------------------------
void checkFailsafe() {
  if (!motorsAreStopped && (millis() - lastCommandMs > FAILSAFE_TIMEOUT_MS)) {
    stopMotors();
    // Arm intentionally left at its last commanded pose -- servos don't
    // have a meaningful "zero," so a comms dropout shouldn't fling the arm.
  }
}

// ----------------------------------------------------------------------------
// SETUP / LOOP
// ----------------------------------------------------------------------------

void setup() {
  Serial.begin(SERIAL_BAUD);

  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  shoulderServo1.attach(PIN_SHOULDER_1);
  shoulderServo2.attach(PIN_SHOULDER_2);
  elbowServo.attach(PIN_ELBOW);
  gripperServo.attach(PIN_GRIPPER);

  stopMotors();
  homeArm();

  lastCommandMs = millis();

  // Brief boot blink to confirm the board is alive and ready for serial.
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(PIN_STATUS_LED, HIGH);
    delay(100);
    digitalWrite(PIN_STATUS_LED, LOW);
    delay(100);
  }

  Serial.println(F("READY"));
}

void loop() {
  pollSerial();
  checkFailsafe();

  // ---------------------------------------------------------------------
  // OPTIONAL FEATURES -- uncomment whichever you actually want to use.
  // Each block is self-contained; read the comment above it for any extra
  // wiring/setup it needs.
  // ---------------------------------------------------------------------

  // --- (1) Heartbeat LED while actively driving ---------------------------
  // Blinks PIN_STATUS_LED while motors are moving, solid-off when stopped.
  // Handy as an at-a-glance "is it actually receiving commands" indicator.
  /*
  static unsigned long lastBlinkMs = 0;
  if (!motorsAreStopped) {
    if (millis() - lastBlinkMs > 150) {
      digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
      lastBlinkMs = millis();
    }
  } else {
    digitalWrite(PIN_STATUS_LED, LOW);
  }
  */

  // --- (2) Telemetry echo back to the Pi -----------------------------------
  // Sends current state back over serial every 500ms so the Pi can log/
  // verify what the Arduino actually applied (useful for debugging drift
  // between commanded and executed values). Format: T,L,R,SH,EL,GR
  /*
  static unsigned long lastTelemetryMs = 0;
  if (millis() - lastTelemetryMs > 500) {
    Serial.print(F("T,"));
    Serial.print(currentLeftSpeed); Serial.print(',');
    Serial.print(currentRightSpeed); Serial.print(',');
    Serial.print(currentShoulderAngle); Serial.print(',');
    Serial.print(currentElbowAngle); Serial.print(',');
    Serial.println(currentGripperAngle);
    lastTelemetryMs = millis();
  }
  */

  // --- (3) Ultrasonic obstacle-stop (HC-SR04) ------------------------------
  // Wire TRIG to e.g. A0, ECHO to e.g. A1 (use a voltage divider on ECHO
  // if your Arduino is 5V logic and sensor echo is >5V -- most HC-SR04 are
  // fine at 5V though). Auto-stops forward motion if something is too close.
  // Needs: const uint8_t PIN_TRIG = A0; const uint8_t PIN_ECHO = A1;
  /*
  {
    const int OBSTACLE_STOP_CM = 15;
    digitalWrite(PIN_TRIG, LOW); delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);
    long duration = pulseIn(PIN_ECHO, HIGH, 20000); // 20ms timeout
    long distanceCm = duration / 58;
    if (distanceCm > 0 && distanceCm < OBSTACLE_STOP_CM &&
        currentLeftSpeed > 0 && currentRightSpeed > 0) {
      stopMotors();
    }
  }
  */

  // --- (4) Battery voltage monitor -----------------------------------------
  // Use a resistor divider from battery+ into an analog pin (e.g. A2) to
  // safely step voltage down to <5V, then compute real voltage from the
  // ratio. Halts motors below a safe cutoff to protect a LiPo/Li-ion pack.
  // Needs: const uint8_t PIN_VBATT = A2; and R1/R2 divider values below.
  /*
  {
    const float R1 = 30000.0; // ohms, battery-side resistor
    const float R2 = 7500.0;  // ohms, ground-side resistor
    const float LOW_VOLTAGE_CUTOFF = 6.4; // e.g. 2S Li-ion low cutoff
    float raw = analogRead(PIN_VBATT);
    float vAtPin = raw * (5.0 / 1023.0);
    float battVoltage = vAtPin * ((R1 + R2) / R2);
    if (battVoltage < LOW_VOLTAGE_CUTOFF) {
      stopMotors();
      // could also blink an LED rapidly here as a low-battery warning
    }
  }
  */

  // --- (5) Command-driven RGB / status LED (color = mode indicator) -------
  // If you add a common-cathode RGB LED, you could drive e.g. green while
  // idle, blue while driving, red on failsafe stop -- purely cosmetic but
  // useful when demoing the bot. Needs 3 PWM pins + resistors per channel.
  /*
  const uint8_t PIN_LED_R = A3, PIN_LED_G = A4, PIN_LED_B = A5;
  // ... setup: pinMode each OUTPUT in setup() ...
  // ... loop: analogWrite each channel based on motorsAreStopped, etc ...
  */

  // --- (6) Simple command acknowledgement --------------------------------
  // Sends "OK" back after every successfully parsed line, so the Pi side
  // can confirm receipt instead of just trusting fire-and-forget serial.
  // To use this, call Serial.println(F("OK")); at the end of processLine()
  // instead of here (left as a note since it changes a function above).
}
