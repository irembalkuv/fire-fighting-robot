/*
  ============================================================
   FIRE-FIGHTING ROBOT CAR - MAIN SKETCH
   Course : COM0454 Embedded Systems
   Board  : Arduino Uno
  ============================================================
   What the robot does:
   1) PATROL MODE (no fire reported by the Raspberry Pi)
      - Drives forward.
      - If an obstacle is closer than 30 cm on two readings in a row,
        it stops, slowly turns the ultrasonic sensor (on the servo)
        to the right and to the left, measures both sides and turns
        toward the clearer side for 400 ms. Then it drives about
        30 cm (1000 ms) and stops briefly before patrolling again.
      - If both sides are blocked it stays stopped.
   2) FIRE MODE (the Raspberry Pi camera sees a flame)
      - The Pi sends "A,<x>" over USB serial, where x is the
        horizontal position of the flame in the image (-1 = far left,
        0 = centre, +1 = far right). The Pi sends "Y" when no flame.
      - The robot turns until the flame is in the centre, then
        drives toward it.
      - When the flame is within 20 cm it stops and runs the water
        pump for 3 seconds.

   Pin map:
     L298N  : ENA-D5, IN1-D4, IN2-D7 (left motor)
              ENB-D6, IN3-D8, IN4-D12 (right motor)
     HC-SR04: TRIG-D2, ECHO-D3
     SG90   : signal-D9
     Pump MOSFET module (LR7843): signal-D10
     Raspberry Pi: USB cable (Serial, 9600 baud)
  ============================================================
*/

#include <Servo.h>

// ---------------- Pin definitions ----------------
const int ENA = 5;    // left motor speed (PWM)
const int IN1 = 4;    // left motor direction
const int IN2 = 7;    // left motor direction
const int IN3 = 8;    // right motor direction
const int IN4 = 12;   // right motor direction
const int ENB = 6;    // right motor speed (PWM)

const int TRIG = 2;   // HC-SR04 trigger
const int ECHO = 3;   // HC-SR04 echo

const int SERVO_PIN = 9;   // SG90 servo signal
const int PUMP_PIN  = 10;  // LR7843 MOSFET module signal

// ---------------- Settings ----------------
const int SPEED_LEFT   = 200;   // PWM 0-255, left motor cruise speed
const int SPEED_RIGHT  = 200;   // PWM 0-255, right motor cruise speed
                                // (separate values so the car drives straight)
const int TURN_SPEED   = 200;   // PWM used while turning
const int KICK_TIME    = 150;   // ms of full power when starting to move

const int OBSTACLE_CM  = 30;    // obstacle distance limit in patrol mode
const int FIRE_CM      = 20;    // distance at which the pump is started

const int SERVO_CENTER = 45;    // sensor looks straight ahead
const int SERVO_RIGHT  = 0;     // sensor looks right
const int SERVO_LEFT   = 90;    // sensor looks left

const unsigned long TURN_TIME    = 400;   // ms turn toward the clear side
const unsigned long FORWARD_TIME = 1000;  // ms drive (about 30 cm)
const unsigned long PUMP_TIME    = 3000;  // ms pump on time
const unsigned long AIM_PULSE    = 60;    // ms short turn while aiming at the fire
const float         AIM_TOLERANCE = 0.2;  // |x| below this = fire is centred
const unsigned long PI_TIMEOUT   = 500;   // ms; no "A" message for this long = no fire

// ---------------- Global variables ----------------
Servo sensorServo;
int  servoAngle   = SERVO_CENTER;  // current servo angle
bool moving       = false;         // true while the car drives forward
int  closeCount   = 0;             // consecutive "obstacle close" readings
bool pathBlocked  = false;         // true when both sides were blocked

bool  fireSeen     = false;        // last message from Pi said "fire"
float fireX        = 0.0;          // flame position from Pi (-1 .. 1)
unsigned long lastFireTime = 0;    // millis() of the last "A" message

char serialBuf[16];                // buffer for one line from the Pi
byte bufIndex = 0;

// =========================================================
//                    MOTOR FUNCTIONS
// =========================================================

// Set direction of both motors: 1 = forward, -1 = backward, 0 = stop
void setDirection(int left, int right) {
  digitalWrite(IN1, left  > 0 ? HIGH : LOW);
  digitalWrite(IN2, left  < 0 ? HIGH : LOW);
  digitalWrite(IN3, right > 0 ? HIGH : LOW);
  digitalWrite(IN4, right < 0 ? HIGH : LOW);
}

// Stop both motors
void stopCar() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  setDirection(0, 0);
  moving = false;
}

// Drive forward. When starting from rest, give a short full-power
// "kick" so both motors overcome friction at the same time.
void driveForward() {
  setDirection(1, 1);
  if (!moving) {
    analogWrite(ENA, 255);
    analogWrite(ENB, 255);
    delay(KICK_TIME);
    moving = true;
  }
  analogWrite(ENA, SPEED_LEFT);
  analogWrite(ENB, SPEED_RIGHT);
}

// Turn right on the spot (left wheel forward, right wheel backward)
void turnRight() {
  setDirection(1, -1);
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  moving = false;
}

// Turn left on the spot (left wheel backward, right wheel forward)
void turnLeft() {
  setDirection(-1, 1);
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  moving = false;
}

// =========================================================
//                 SENSOR / SERVO FUNCTIONS
// =========================================================

// Measure distance with the HC-SR04. Returns cm.
// Returns 999 if no echo was received (nothing in range).
long measureDistance() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);       // 10 us pulse starts a measurement
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  unsigned long t = pulseIn(ECHO, HIGH, 30000UL);  // wait max 30 ms
  if (t == 0) return 999;
  return t / 58;                  // echo time (us) -> distance (cm)
}

// Average of 3 readings; used while scanning to the sides
long measureAverage() {
  long sum = 0;
  for (int i = 0; i < 3; i++) {
    sum += measureDistance();
    delay(30);
  }
  return sum / 3;
}

// Move the servo slowly (1 degree every 15 ms) so the sensor
// does not shake and the readings stay stable
void servoSlowTo(int target) {
  while (servoAngle != target) {
    servoAngle += (target > servoAngle) ? 1 : -1;
    sensorServo.write(servoAngle);
    delay(15);
  }
  delay(150);  // let the sensor settle
}

// =========================================================
//               RASPBERRY PI COMMUNICATION
// =========================================================

// Read characters from the Pi without blocking. When a full line
// arrives, decode it:  "A,<x>" = fire at position x,  "Y" = no fire
void readPi() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialBuf[bufIndex] = '\0';
      if (serialBuf[0] == 'A' && serialBuf[1] == ',') {
        fireX = atof(serialBuf + 2);
        fireSeen = true;
        lastFireTime = millis();
      } else if (serialBuf[0] == 'Y') {
        fireSeen = false;
      }
      bufIndex = 0;
    } else if (bufIndex < sizeof(serialBuf) - 1) {
      serialBuf[bufIndex++] = c;
    }
  }
  // Safety: if the Pi stops sending, forget the fire after PI_TIMEOUT
  if (fireSeen && millis() - lastFireTime > PI_TIMEOUT) {
    fireSeen = false;
  }
}

// =========================================================
//                        MODES
// =========================================================

// Turn the pump on for PUMP_TIME, then off
void extinguish() {
  stopCar();
  digitalWrite(PUMP_PIN, HIGH);   // MOSFET on -> pump runs
  delay(PUMP_TIME);
  digitalWrite(PUMP_PIN, LOW);    // MOSFET off -> pump stops
  // Throw away old messages that arrived while the pump was running
  while (Serial.available() > 0) Serial.read();
  bufIndex = 0;
  fireSeen = false;
  delay(1000);
}

// FIRE MODE: aim at the flame, drive to it, spray water
void fireMode() {
  if (servoAngle != SERVO_CENTER) servoSlowTo(SERVO_CENTER);
  pathBlocked = false;

  long d = measureDistance();
  if (d >= 2 && d <= FIRE_CM) {   // close enough to the fire
    extinguish();
    return;
  }

  if (fireX > AIM_TOLERANCE) {          // fire is on the right
    turnRight();
    delay(AIM_PULSE);
    stopCar();
  } else if (fireX < -AIM_TOLERANCE) {  // fire is on the left
    turnLeft();
    delay(AIM_PULSE);
    stopCar();
  } else {                              // fire is in the centre
    driveForward();
  }
}

// Obstacle in front: look right and left, go to the clearer side
void avoidObstacle() {
  stopCar();
  delay(200);

  servoSlowTo(SERVO_RIGHT);
  long rightDist = measureAverage();
  servoSlowTo(SERVO_LEFT);
  long leftDist = measureAverage();
  servoSlowTo(SERVO_CENTER);

  bool rightFree = rightDist > OBSTACLE_CM;
  bool leftFree  = leftDist  > OBSTACLE_CM;

  if (!rightFree && !leftFree) {  // both sides blocked -> stay stopped
    pathBlocked = true;
    stopCar();
    return;
  }

  if (rightDist >= leftDist) turnRight();
  else                       turnLeft();
  delay(TURN_TIME);
  stopCar();
  delay(100);

  driveForward();                 // go about 30 cm
  delay(FORWARD_TIME);
  stopCar();
  delay(300);
}

// PATROL MODE: drive forward and avoid obstacles
void patrolMode() {
  if (pathBlocked) {              // dead end: wait here
    stopCar();
    return;
  }

  long d = measureDistance();
  // Readings under 2 cm are noise; need 2 close readings in a row
  if (d >= 2 && d <= OBSTACLE_CM) closeCount++;
  else                            closeCount = 0;

  if (closeCount >= 2) {
    closeCount = 0;
    avoidObstacle();
  } else {
    driveForward();
  }
}

// =========================================================
//                     SETUP AND LOOP
// =========================================================
void setup() {
  Serial.begin(9600);             // USB serial link to the Raspberry Pi

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Note: the Servo library uses Timer1, which disables PWM on D9 and
  // D10, so the pump on D10 is switched fully ON/OFF with digitalWrite.
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);    // pump off at start

  stopCar();
  sensorServo.attach(SERVO_PIN);
  sensorServo.write(SERVO_CENTER);  // sensor looks straight ahead
  servoAngle = SERVO_CENTER;

  delay(3000);                    // 3 s to place the car on the floor
}

void loop() {
  readPi();                       // check for messages from the camera

  if (fireSeen) fireMode();       // flame visible -> go and extinguish
  else          patrolMode();     // no flame -> patrol and avoid obstacles

  delay(30);                      // short pause between HC-SR04 readings
}
