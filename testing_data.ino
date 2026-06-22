#include <Servo.h>

enum AutoState {

  IDLE,

  A_SERVO,
  A_ANGLE,
  A_FINISHED,

  B_WAIT1,
  B_LIFT,
  B_ANGLE,
  B_RELAY2_OFF,
  B_WAIT2,
  B_FINISHED
};

AutoState autoState = IDLE;

unsigned long stateTimer = 0;

bool lastA = false;
bool lastB = false;

#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif

String inString = "";
// =====================================================
// RELAYS
// =====================================================

#define RELAY_1 11
#define RELAY_2 28
#define RELAY_3 38
#define RELAY_4 40

#define RELAY_ON LOW
#define RELAY_OFF HIGH

bool relayState[4] = { false, false, false, false };

// =====================================================
// LIFT MOTOR (0 - 110)
// BTS7960
// =====================================================

#define LIFT_R_EN 36
#define LIFT_R_PWM 5

#define LIFT_L_EN 26
#define LIFT_L_PWM 10

#define LIFT_ENCODER_PIN 12

#define BOTTOM_POS 0
#define TOP_POS 110

const int liftMotorSpeed = 100;

volatile long liftEncoderCount = 0;

long liftTargetPosition = 0;

volatile unsigned long lastLiftPulseMicros = 0;
const unsigned long MIN_PULSE_GAP_US = 800;

unsigned long liftMoveStartTime = 0;
const unsigned long MAX_MOVE_TIME_MS = 10000;

enum LiftState {
  LIFT_STOPPED,
  LIFT_MOVING_UP,
  LIFT_MOVING_DOWN
};

volatile LiftState liftState = LIFT_STOPPED;

bool liftTargetReachedMessageSent = false;

// =====================================================
// ANGLE MOTOR VARIABLES
// (used in Part 2)
// =====================================================

#define ANGLE_R_EN 24
#define ANGLE_R_PWM 9

#define ANGLE_L_EN 34
#define ANGLE_L_PWM 4

#define ANGLE_ENCODER_A 7
#define ANGLE_ENCODER_B 6

#define PPR 4500

volatile long angleEncoderCount = 0;

float targetAngle = 0;

float Kp = 6.0;
float Ki = 0.8;
float Kd = 1.5;

float integral = 0;
float lastError = 0;

unsigned long lastPIDTime = 0;

#define PWM_MAX 180
#define PWM_MIN 160

#define HOLD_BAND 0.5
#define DT 0.01

bool angleReachedMessageSent = false;

// =====================================================
// SERVO
// =====================================================

Servo myservo;

// =====================================================
// STATUS TIMERS
// =====================================================

unsigned long lastStatusTime = 0;

// =====================================================
// LIFT ENCODER ISR
// =====================================================

void liftEncoderISR() {

  unsigned long now = micros();

  if (now - lastLiftPulseMicros < MIN_PULSE_GAP_US) {
    return;
  }

  lastLiftPulseMicros = now;

  if (liftState == LIFT_MOVING_UP) {
    liftEncoderCount++;
  } else if (liftState == LIFT_MOVING_DOWN) {
    liftEncoderCount--;
  }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // ---------------------------
  // Relays
  // ---------------------------

  pinMode(RELAY_1, OUTPUT);
  pinMode(RELAY_2, OUTPUT);
  pinMode(RELAY_3, OUTPUT);
  pinMode(RELAY_4, OUTPUT);

  digitalWrite(RELAY_1, RELAY_OFF);
  digitalWrite(RELAY_2, RELAY_OFF);
  digitalWrite(RELAY_3, RELAY_OFF);
  digitalWrite(RELAY_4, RELAY_OFF);

  // ---------------------------
  // Lift BTS7960
  // ---------------------------
  pinMode(ANGLE_ENCODER_A, INPUT_PULLUP);
  pinMode(ANGLE_ENCODER_B, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ANGLE_ENCODER_A),
    angleEncoderISR,
    RISING);

  pinMode(LIFT_R_EN, OUTPUT);
  pinMode(LIFT_L_EN, OUTPUT);

  pinMode(LIFT_R_PWM, OUTPUT);
  pinMode(LIFT_L_PWM, OUTPUT);

  digitalWrite(LIFT_R_EN, HIGH);
  digitalWrite(LIFT_L_EN, HIGH);

  pinMode(LIFT_ENCODER_PIN, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(LIFT_ENCODER_PIN),
    liftEncoderISR,
    RISING);

  // ---------------------------
  // Angle BTS7960
  // ---------------------------

  pinMode(ANGLE_R_EN, OUTPUT);
  pinMode(ANGLE_L_EN, OUTPUT);

  pinMode(ANGLE_R_PWM, OUTPUT);
  pinMode(ANGLE_L_PWM, OUTPUT);

  digitalWrite(ANGLE_R_EN, HIGH);
  digitalWrite(ANGLE_L_EN, HIGH);


  // encoder configured in Part 2

  // ---------------------------
  // Servo
  // ---------------------------

  myservo.attach(30);
  myservo.write(90);

  Serial.println();
  Serial.println("==================================");
  Serial.println("Robot Test System Ready");
  Serial.println("Relay 1-4");
  Serial.println("Lift 0-110");
  Serial.println("Angle PID 0-360");
  Serial.println("Servo");
  Serial.println("==================================");
}

// =====================================================
// LIFT FUNCTIONS
// =====================================================

long getLiftPosition() {

  noInterrupts();
  long value = liftEncoderCount;
  interrupts();

  return value;
}

void setLiftPosition(long value) {

  noInterrupts();
  liftEncoderCount = value;
  interrupts();
}

void stopLiftMotor() {

  analogWrite(LIFT_R_PWM, 0);
  analogWrite(LIFT_L_PWM, 0);

  liftState = LIFT_STOPPED;
}

void liftMoveUp() {

  long pos = getLiftPosition();

  if (pos >= TOP_POS) {

    stopLiftMotor();

    setLiftPosition(TOP_POS);

    return;
  }

  liftState = LIFT_MOVING_UP;

  liftMoveStartTime = millis();

  analogWrite(LIFT_R_PWM, liftMotorSpeed);
  analogWrite(LIFT_L_PWM, 0);
}

void liftMoveDown() {

  long pos = getLiftPosition();

  if (pos <= BOTTOM_POS) {

    stopLiftMotor();

    setLiftPosition(BOTTOM_POS);

    return;
  }

  liftState = LIFT_MOVING_DOWN;

  liftMoveStartTime = millis();

  analogWrite(LIFT_R_PWM, 0);
  analogWrite(LIFT_L_PWM, liftMotorSpeed);
}

void moveLiftToPosition(long target) {

  target = constrain(
    target,
    BOTTOM_POS,
    TOP_POS);

  liftTargetPosition = target;

  liftTargetReachedMessageSent = false;

  long currentPos = getLiftPosition();

  if (currentPos < liftTargetPosition) {

    liftMoveUp();

    Serial.print("[OK] Lift moving to ");
    Serial.println(liftTargetPosition);
  } else if (currentPos > liftTargetPosition) {

    liftMoveDown();

    Serial.print("[OK] Lift moving to ");
    Serial.println(liftTargetPosition);
  } else {

    Serial.println("[DONE] Lift already at target");
  }
}

void updateLiftControl() {

  long pos = getLiftPosition();

  if (
    liftState == LIFT_MOVING_UP && pos >= liftTargetPosition) {

    stopLiftMotor();

    setLiftPosition(liftTargetPosition);

    if (!liftTargetReachedMessageSent) {

      liftTargetReachedMessageSent = true;

      Serial.print("[DONE] Lift reached ");
      Serial.println(liftTargetPosition);
    }
  }

  if (
    liftState == LIFT_MOVING_DOWN && pos <= liftTargetPosition) {

    stopLiftMotor();

    setLiftPosition(liftTargetPosition);

    if (!liftTargetReachedMessageSent) {

      liftTargetReachedMessageSent = true;

      Serial.print("[DONE] Lift reached ");
      Serial.println(liftTargetPosition);
    }
  }

  if (pos >= TOP_POS) {

    setLiftPosition(TOP_POS);

    if (liftState == LIFT_MOVING_UP) {

      stopLiftMotor();
    }
  }

  if (pos <= BOTTOM_POS) {

    setLiftPosition(BOTTOM_POS);

    if (liftState == LIFT_MOVING_DOWN) {

      stopLiftMotor();
    }
  }

  if (
    liftState != LIFT_STOPPED && millis() - liftMoveStartTime > MAX_MOVE_TIME_MS) {

    stopLiftMotor();

    Serial.println("[ERROR] Lift timeout");
  }
}
// =====================================================
// ANGLE ENCODER ISR
// =====================================================

void angleEncoderISR() {

  if (digitalRead(ANGLE_ENCODER_B) == LOW)
    angleEncoderCount--;
  else
    angleEncoderCount++;
}

// =====================================================
// ANGLE MOTOR FUNCTIONS
// =====================================================

float getCurrentAngle() {

  return (angleEncoderCount * 360.0f) / PPR;
}

void angleMotorForward(int pwm) {

  analogWrite(ANGLE_R_PWM, pwm);
  analogWrite(ANGLE_L_PWM, 0);
}

void angleMotorReverse(int pwm) {

  analogWrite(ANGLE_R_PWM, 0);
  analogWrite(ANGLE_L_PWM, pwm);
}

void stopAngleMotor() {

  analogWrite(ANGLE_R_PWM, 0);
  analogWrite(ANGLE_L_PWM, 0);
}

void setAngleTarget(float angle) {

  targetAngle = constrain(angle, -360, 360);

  integral = 0;
  lastError = 0;

  angleReachedMessageSent = false;

  Serial.print("[OK] Angle target = ");
  Serial.println(targetAngle);
}

void updateAnglePID() {

  static unsigned long lastRun = 0;

  if (millis() - lastRun < 10)
    return;

  lastRun = millis();

  float currentAngle = getCurrentAngle();

  float error = targetAngle - currentAngle;

  float P = Kp * error;

  if (abs(error) < 20.0) {
    integral += error * DT;
    integral = constrain(integral, -50, 50);
  }

  float I = Ki * integral;

  float derivative = (error - lastError) / DT;
  float D = Kd * derivative;

  lastError = error;

  float output = P + I + D;

  if (abs(error) < HOLD_BAND) {

    stopAngleMotor();

    if (!angleReachedMessageSent) {

      angleReachedMessageSent = true;

      Serial.print("[DONE] Angle reached ");
      Serial.println(targetAngle);
    }

    return;
  }

  int pwm = abs((int)output);

  pwm = constrain(
    pwm,
    PWM_MIN,
    PWM_MAX);

  if (output > 0)
    angleMotorForward(pwm);
  else
    angleMotorReverse(pwm);
}

// =====================================================
// RELAY FUNCTIONS
// =====================================================

void setRelay(uint8_t relayNum, bool state) {

  int pin = 0;

  switch (relayNum) {

    case 1: pin = RELAY_1; break;
    case 2: pin = RELAY_2; break;
    case 3: pin = RELAY_3; break;
    case 4: pin = RELAY_4; break;

    default:
      return;
  }

  digitalWrite(
    pin,
    state ? RELAY_ON : RELAY_OFF);

  relayState[relayNum - 1] = state;

  Serial.print("[OK] Relay ");
  Serial.print(relayNum);
  Serial.print(" ");

  if (state)
    Serial.println("ON");
  else
    Serial.println("OFF");
}

// =====================================================
// STATUS DISPLAY
// =====================================================

void printStatus() {

  if (millis() - lastStatusTime < 500)
    return;

  lastStatusTime = millis();

  Serial.println();

  Serial.println("========================");

  Serial.print("R1: ");
  Serial.println(relayState[0] ? "ON" : "OFF");

  Serial.print("R2: ");
  Serial.println(relayState[1] ? "ON" : "OFF");

  Serial.print("R3: ");
  Serial.println(relayState[2] ? "ON" : "OFF");

  Serial.print("R4: ");
  Serial.println(relayState[3] ? "ON" : "OFF");

  Serial.println();

  Serial.print("Lift Position: ");
  Serial.println(getLiftPosition());

  Serial.print("Lift Target: ");
  Serial.println(liftTargetPosition);

  Serial.print("Lift State: ");

  if (liftState == LIFT_MOVING_UP)
    Serial.println("UP");
  else if (liftState == LIFT_MOVING_DOWN)
    Serial.println("DOWN");
  else
    Serial.println("STOP");

  Serial.println();

  Serial.print("Angle: ");
  Serial.println(getCurrentAngle(), 2);

  Serial.print("Angle Target: ");
  Serial.println(targetAngle, 2);

  Serial.println("========================");
}

// =====================================================
// EMERGENCY STOP
// =====================================================

void stopEverything() {

  stopLiftMotor();
  stopAngleMotor();

  Serial.println("[STOP] All motors stopped");
}

// =====================================================
// SERIAL COMMANDS
// =====================================================

// void processCommand(String cmd) {

//   cmd.trim();
//   cmd.toLowerCase();

//   // -----------------
//   // Relay Commands
//   // -----------------

//   if (cmd == "r1,1") setRelay(1, true);
//   else if (cmd == "r1,0") setRelay(1, false);

//   else if (cmd == "r2,1") setRelay(2, true);
//   else if (cmd == "r2,0") setRelay(2, false);

//   else if (cmd == "r3,1") setRelay(3, true);
//   else if (cmd == "r3,0") setRelay(3, false);

//   else if (cmd == "r4,1") setRelay(4, true);
//   else if (cmd == "r4,0") setRelay(4, false);

//   // -----------------
//   // Lift
//   // -----------------

//   else if (cmd.startsWith("lift,")) {

//     int target = cmd.substring(5).toInt();

//     moveLiftToPosition(target);
//   }

//   // -----------------
//   // Angle
//   // -----------------

//   else if (cmd.startsWith("angle,")) {

//     float target = cmd.substring(6).toFloat();

//     setAngleTarget(target);
//   }

//   // -----------------
//   // Servo
//   // -----------------

//   else if (cmd.startsWith("servo,")) {

//     int angle = cmd.substring(6).toInt();

//     angle = constrain(angle, 0, 180);

//     myservo.write(angle);

//     Serial.print("[OK] Servo = ");
//     Serial.println(angle);
//   }

//   // -----------------
//   // Status
//   // -----------------

//   else if (cmd == "status") {

//     lastStatusTime = 0;
//     printStatus();
//   }

//   // -----------------
//   // Stop
//   // -----------------

//   else if (cmd == "stop") {

//     stopEverything();
//   }

//   // -----------------
//   // Reset Angle Encoder
//   // -----------------

//   else if (cmd == "zeroangle") {

//     noInterrupts();
//     angleEncoderCount = 0;
//     interrupts();

//     Serial.println("[OK] Angle encoder reset");
//   }

//   // -----------------
//   // Reset Lift Encoder
//   // -----------------

//   else if (cmd == "zerolift") {

//     setLiftPosition(0);

//     Serial.println("[OK] Lift encoder reset");
//   }

//   else {

//     Serial.println("[ERROR] Unknown command");
//   }
// }


void updateAutoSequence() {
  switch (autoState) {

    case A_SERVO:

      if (millis() - stateTimer > 1000) {
        setAngleTarget(-180);

        autoState = A_ANGLE;
      }

      break;

    case A_ANGLE:

      if (abs(getCurrentAngle() + 180) < 2) {
        setRelay(2, false);

        Serial.println("[DONE] Sequence A");

        autoState = IDLE;
      }

      break;

    case B_WAIT1:

      if (millis() - stateTimer > 1000) {
        setRelay(2, true);

        moveLiftToPosition(110);

        autoState = B_LIFT;
      }

      break;

    case B_LIFT:

      if (getLiftPosition() >= 110) {
        setAngleTarget(-360);

        autoState = B_ANGLE;
      }

      break;

    case B_ANGLE:

      if (abs(getCurrentAngle() + 360) < 2) {
        setRelay(2, false);

        stateTimer = millis();

        autoState = B_WAIT2;
      }

      break;

    case B_WAIT2:

      if (millis() - stateTimer > 500) {
        setRelay(2, true);

        Serial.println("[DONE] Sequence B");

        autoState = IDLE;
      }

      break;

    default:
      break;
  }
}

void parseSerialData(String data) {
  data.trim();

  int aIndex = data.indexOf("\"A\":");
  int bIndex = data.indexOf("\"B\":");

  if (aIndex == -1 || bIndex == -1)
    return;

  int A = data.substring(
                aIndex + 4,
                data.indexOf(",", aIndex))
            .toInt();

  int B = data.substring(
                bIndex + 4,
                data.indexOf(",", bIndex))
            .toInt();

  // Rising edge A
  if (A == 1 && !lastA) {

    Serial.println("[START] Sequence A");

    setRelay(4, true);

    myservo.write(0);

    autoState = A_SERVO;

    stateTimer = millis();
  }

  // Rising edge B
  if (B == 1 && !lastB) {

    Serial.println("[START] Sequence B");

    setRelay(1, false);

    autoState = B_WAIT1;

    stateTimer = millis();
  }

  lastA = A;
  lastB = B;
}

// =====================================================
// LOOP
// =====================================================

void loop()
{
    while (Serial.available())
    {
        char inChar = Serial.read();

        inString += inChar;

        if (inChar == '\n')
        {
            parseSerialData(inString);

            inString = "";
        }
    }

    updateLiftControl();

    updateAnglePID();

    updateAutoSequence();

    printStatus();
}