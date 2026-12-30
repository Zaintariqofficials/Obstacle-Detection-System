
#include <AFMotor.h>
#include <Servo.h>

// SMART FOV V8.1
// Developed for Zain Tariq

// PIN CONFIGURATION
const byte TRIG_PIN = A0;
const byte ECHO_PIN = A1;
const byte SERVO_PIN = 10;

// SERVO ANGLES
const int CENTER = 90;
const int RIGHT = 40;
const int LEFT = 140;
const int EXTREME_RIGHT = 10;
const int EXTREME_LEFT = 170;

// DISTANCE SETTINGS
const int STOP_CM = 25;
const int SAFE_CM = 35;
const int RESUME_CM = 40;
const int MAX_DISTANCE = 400;
const int FRONT_TOLERANCE = 10;

// MOTOR SPEEDS
const int FORWARD_SPEED = 145;
const int TURN_SPEED = 180;
const int REVERSE_SPEED = 130;

// MOVEMENT TIMING
const int NORMAL_TURN_MS = 450;
const int WIDE_TURN_MS = 650;
const int TILT_MS = 160;
const int REVERSE_MS = 300;

// RECOVERY LIMITS
const byte MAX_REVERSE = 3;
const byte MAX_TURNS = 5;

// SUPERVISED TEST ONLY
const bool ALLOW_TIMED_REVERSE = true;
const bool OPEN_SPACE_MODE = true;

// MOTOR OBJECTS
AF_DCMotor m1(1, MOTOR12_1KHZ);
AF_DCMotor m2(2, MOTOR12_1KHZ);
AF_DCMotor m3(3, MOTOR34_1KHZ);
AF_DCMotor m4(4, MOTOR34_1KHZ);

Servo sensorServo;

bool movingForward = false;
bool recoveryHold = false;

byte reverseCount = 0;
byte turnCount = 0;

int lastDirection = 1;

unsigned long forwardStart = 0;

// ==========================================
// MOTOR CONTROL
// ==========================================

void setMotor(AF_DCMotor &motor, int speed) {

  motor.setSpeed(constrain(abs(speed), 0, 255));

  if (speed > 0) {
    motor.run(FORWARD);
  }
  else if (speed < 0) {
    motor.run(BACKWARD);
  }
  else {
    motor.run(RELEASE);
  }
}

void drive(int left, int right) {

  setMotor(m1, left);
  setMotor(m2, left);
  setMotor(m3, right);
  setMotor(m4, right);
}

void stopCar() {

  drive(0, 0);
  movingForward = false;
}

void moveForward() {

  if (!movingForward) {

    drive(FORWARD_SPEED, FORWARD_SPEED);

    movingForward = true;
    forwardStart = millis();

    Serial.println(F("FORWARD"));
  }
}

// ==========================================
// ULTRASONIC SENSOR
// ==========================================

int rawDistance() {

  delay(60);

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, 25000UL);

  if (duration == 0) {
    return 0;
  }

  int cm = duration / 58;

  if (cm < 2) {
    return 2;
  }

  if (cm > MAX_DISTANCE) {
    return 0;
  }

  return cm;
}

int readDistance() {

  int first = rawDistance();

  if (first > 0) {
    return first;
  }

  int second = rawDistance();

  if (second > 0) {
    return second;
  }

  if (OPEN_SPACE_MODE) {
    return MAX_DISTANCE;
  }

  return 0;
}

int doubleCheck() {

  int first = readDistance();
  int second = readDistance();

  if (first == 0 || second == 0) {
    return 0;
  }

  return min(first, second);
}

// ==========================================
// SERVO CONTROL
// ==========================================

void centerSensor() {

  sensorServo.write(CENTER);
  delay(400);
}

int scanDirection(int angle) {

  sensorServo.write(angle);
  delay(450);

  int distance = doubleCheck();

  Serial.print(F("Angle: "));
  Serial.print(angle);

  Serial.print(F(" Distance: "));
  Serial.println(distance);

  return distance;
}

// ==========================================
// INTELLIGENT DIRECTION SELECTION
// ==========================================

int chooseDirection(int right, int left) {

  if (right < SAFE_CM && left < SAFE_CM) {
    return 0;
  }

  if (right >= SAFE_CM &&
      left >= SAFE_CM &&
      abs(right - left) <= 5) {

    return lastDirection;
  }

  if (right >= left) {
    return 1;
  }

  return -1;
}

// ==========================================
// TURNING
// ==========================================

bool turnCar(int direction, int duration) {

  stopCar();

  if (turnCount >= MAX_TURNS) {
    return false;
  }

  turnCount++;
  lastDirection = direction;

  if (direction == 1) {

    Serial.println(F("TURN RIGHT"));

    drive(TURN_SPEED, -TURN_SPEED);
  }
  else {

    Serial.println(F("TURN LEFT"));

    drive(-TURN_SPEED, TURN_SPEED);
  }

  delay(duration);

  stopCar();
  delay(150);

  return true;
}

// ==========================================
// SHORT REVERSE
// ==========================================

bool reverseCar() {

  stopCar();

  if (!ALLOW_TIMED_REVERSE ||
      reverseCount >= MAX_REVERSE) {

    return false;
  }

  reverseCount++;

  Serial.print(F("REVERSE ATTEMPT: "));
  Serial.println(reverseCount);

  drive(-REVERSE_SPEED, -REVERSE_SPEED);

  delay(REVERSE_MS);

  stopCar();
  delay(180);

  return true;
}

// ==========================================
// SMART CORNER RECOVERY
// ==========================================

void escapeObstacle() {

  stopCar();

  bool reversed = false;

  while (true) {

    int front = doubleCheck();

    if (!reversed && front >= RESUME_CM) {

      Serial.println(F("FRONT CLEAR"));
      return;
    }

    int right = scanDirection(RIGHT);
    int left = scanDirection(LEFT);

    centerSensor();

    int direction = chooseDirection(right, left);
    int turnDuration = NORMAL_TURN_MS;

    // Extended scanning
    if (direction == 0) {

      Serial.println(F("EXTENDED SCAN"));

      int wideRight = scanDirection(EXTREME_RIGHT);
      int wideLeft = scanDirection(EXTREME_LEFT);

      centerSensor();

      direction = chooseDirection(wideRight, wideLeft);
      turnDuration = WIDE_TURN_MS;
    }

    // Avoid immediately returning toward
    // the same obstacle after reversing.
    if (!reversed && doubleCheck() >= RESUME_CM) {
      return;
    }

    // Turn toward available space
    if (direction != 0 &&
        turnCount < MAX_TURNS) {

      turnCar(direction, turnDuration);

      if (doubleCheck() >= RESUME_CM) {

        Serial.println(F("PATH FOUND"));
        return;
      }

      continue;
    }

    Serial.println(F("CORNER DEADLOCK"));

    // Short reverse recovery
    if (!reverseCar()) {

      Serial.println(F("RECOVERY HOLD"));

      recoveryHold = true;
      stopCar();

      return;
    }

    reversed = true;

    // Rescan after reverse
    right = scanDirection(RIGHT);
    left = scanDirection(LEFT);

    centerSensor();

    direction = chooseDirection(right, left);

    if (direction != 0 &&
        turnCount < MAX_TURNS) {

      turnCar(direction, NORMAL_TURN_MS);

      if (doubleCheck() >= RESUME_CM) {
        return;
      }
    }

    // Slight tilt if sufficient clearance
    else if (turnCount < MAX_TURNS &&
             max(right, left) >= STOP_CM) {

      int tiltDirection =
        right >= left ? 1 : -1;

      Serial.println(F("CORNER TILT"));

      turnCar(tiltDirection, TILT_MS);
    }

    // Repeat recovery scan
  }
}

// ==========================================
// AUTOMATIC RECOVERY HOLD
// ==========================================

void checkRecoveryHold() {

  stopCar();
  delay(500);

  int first = rawDistance();
  int second = rawDistance();

  if (first >= RESUME_CM &&
      second >= RESUME_CM) {

    recoveryHold = false;

    reverseCount = 0;
    turnCount = 0;

    Serial.println(F("ROAD OPEN AGAIN"));
  }
}

// ==========================================
// INTELLIGENT STARTUP SCANNING
// ==========================================

void startupScan() {

  stopCar();

  Serial.println(F("STARTUP SCANNING"));

  // Scan all three directions
  int front = scanDirection(CENTER);
  int right = scanDirection(RIGHT);
  int left = scanDirection(LEFT);

  centerSensor();

  Serial.print(F("Front: "));
  Serial.println(front);

  Serial.print(F("Right: "));
  Serial.println(right);

  Serial.print(F("Left: "));
  Serial.println(left);

  // Prefer straight movement when
  // distances are approximately equal.
  if (front >= RESUME_CM &&
      front + FRONT_TOLERANCE >= max(right, left)) {

    if (doubleCheck() >= RESUME_CM) {

      Serial.println(F("STARTUP FORWARD"));
      return;
    }
  }

  // Choose the direction with more space
  int direction = chooseDirection(right, left);

  if (direction != 0) {

    turnCar(direction, NORMAL_TURN_MS);

    if (doubleCheck() >= RESUME_CM) {
      return;
    }
  }

  // No clear direction
  escapeObstacle();
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(9600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);

  stopCar();

  sensorServo.attach(SERVO_PIN);
  sensorServo.write(CENTER);

  delay(400);

  Serial.println(F("SMART FOV V8.1 READY"));

  // Scan immediately after power ON
  startupScan();
}

// ==========================================
// MAIN CONTINUOUS DRIVING LOOP
// ==========================================

void loop() {

  if (recoveryHold) {

    checkRecoveryHold();
    return;
  }

  int front = readDistance();

  if (front == 0) {

    stopCar();
    return;
  }

  // Continuous forward driving
  while (front > STOP_CM) {

    moveForward();

    // Keep checking while moving
    front = readDistance();

    Serial.print(F("FRONT: "));
    Serial.println(front);

    // Reset recovery counters after
    // two seconds of normal driving
    if (front > STOP_CM &&
        millis() - forwardStart >= 2000UL) {

      reverseCount = 0;
      turnCount = 0;
    }
  }

  stopCar();

  if (front == 0) {
    return;
  }

  Serial.println(F("OBSTACLE DETECTED"));

  escapeObstacle();
}
