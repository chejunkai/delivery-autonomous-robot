
#include <Servo.h>

// =====================================
// DC MOTOR - L298N
// =====================================

// Left Motor
const int ENA = 5;
const int IN1 = 7;
const int IN2 = 8;

// Right Motor
const int ENB = 6;
const int IN3 = 9;
const int IN4 = 10;

// Motor speed (0-255)
const int motorSpeed = 120;

// =====================================
// SERVO MOTORS - MG90S
// =====================================

Servo arm;
Servo gripper;

const int ARM_PIN = 45;
const int GRIPPER_PIN = 47;

// Arm angle limits
const int ARM_MIN = 60;
const int ARM_MID = 70;
const int ARM_MAX = 0;

// Gripper angle limits
const int GRIPPER_MIN = 0;
const int GRIPPER_MID = 0;
const int GRIPPER_MAX = 30;

// =====================================
// SETUP
// =====================================

void setup() {

  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Attach servos
  arm.attach(ARM_PIN);
  gripper.attach(GRIPPER_PIN);

  // Initial servo positions
  arm.write(ARM_MID);
  gripper.write(GRIPPER_MID);

  // Stop motors
  stopMotor();

  // USB Serial Monitor
  Serial.begin(9600);

  // HC-06 Bluetooth
  Serial1.begin(9600);

  Serial.println("ROBOT CONTROL READY");
  Serial.println("HC-06 Bluetooth Ready");
  Serial.println("-------------------");
  Serial.println("F = Forward");
  Serial.println("B = Backward");
  Serial.println("L = Left");
  Serial.println("R = Right");
  Serial.println("S = Stop");
  Serial.println("U = Arm Up");
  Serial.println("D = Arm Down");
  Serial.println("O = Gripper Open");
  Serial.println("C = Gripper Close");
  Serial.println("M = Both Servos Middle");
  Serial.println("1 = Servo Test");
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  // Receive command from Bluetooth or USB Serial
  if (Serial1.available() > 0 || Serial.available() > 0) {

    char command;

    if (Serial1.available() > 0) {
      command = Serial1.read();
    }
    else {
      command = Serial.read();
    }

    switch (command) {

      // DC MOTOR CONTROL

      case 'F':
      case 'f':
        forward();
        Serial.println("Moving Forward");
        break;

      case 'B':
      case 'b':
        backward();
        Serial.println("Moving Backward");
        break;

      case 'L':
      case 'l':
        turnLeft();
        Serial.println("Turning Left");
        break;

      case 'R':
      case 'r':
        turnRight();
        Serial.println("Turning Right");
        break;

      case 'S':
      case 's':
        stopMotor();
        Serial.println("Motor Stopped");
        break;

      // ARM SERVO

      case 'U':
      case 'u':
        arm.write(ARM_MIN);
        Serial.println("Arm Up");
        break;

      case 'D':
      case 'd':
        arm.write(ARM_MAX);
        Serial.println("Arm Down");
        break;

      // GRIPPER SERVO

      case 'O':
      case 'o':
        gripper.write(GRIPPER_MAX);
        Serial.println("Gripper Open");
        break;

      case 'C':
      case 'c':
        gripper.write(GRIPPER_MIN);
        Serial.println("Gripper Close");
        break;

      // BOTH SERVOS TO MIDDLE

      case 'M':
      case 'm':
        arm.write(ARM_MID);
        gripper.write(GRIPPER_MID);
        Serial.println("Both Servos Middle");
        break;

      // SERVO TEST

      case '1':
        servoTest();
        Serial.println("Servo Test Completed");
        break;
    }
  }
}

// =====================================
// DC MOTOR FUNCTIONS
// =====================================

void backward() {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, motorSpeed);
  analogWrite(ENB, motorSpeed);
}

void forward() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, motorSpeed);
  analogWrite(ENB, motorSpeed);
}

void turnLeft() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, motorSpeed);
  analogWrite(ENB, motorSpeed);
}

void turnRight() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, motorSpeed);
  analogWrite(ENB, motorSpeed);
}

void stopMotor() {

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =====================================
// SERVO FUNCTIONS
// =====================================

void setServos(int armAngle, int gripperAngle) {

  armAngle = constrain(armAngle, ARM_MIN, ARM_MAX);

  gripperAngle = constrain(
    gripperAngle,
    GRIPPER_MIN,
    GRIPPER_MAX
  );

  arm.write(armAngle);
  gripper.write(gripperAngle);
}

// =====================================
// SERVO TEST
// =====================================

void servoTest() {

  // Minimum positions
  setServos(ARM_MIN, GRIPPER_MIN);
  delay(1000);

  // Middle positions
  setServos(ARM_MID, GRIPPER_MID);
  delay(1000);

  // Maximum positions
  setServos(ARM_MAX, GRIPPER_MAX);
  delay(1000);

  // Return to middle
  setServos(ARM_MID, GRIPPER_MID);
  delay(1000);
}
