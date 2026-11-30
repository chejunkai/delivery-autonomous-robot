/*
=========================================================
 AIROST ADVANCED CHALLENGE
 DUAL-MODE AUTONOMOUS DELIVERY ROBOT
 Arduino MEGA 2560

 MANUAL MODE: HC-06 Bluetooth
 AUTO MODE: Line following + colour detection

 Hardware:
 - 5 Channel Digital IR Sensor
 - TCS3200 Colour Sensor
 - L298N Motor Driver
 - 2 DC Motors
 - 2 MG90S Servo Motors
 - HC-06 Bluetooth
=========================================================
*/

#include <Servo.h>

// =======================================================
// 1. MOTOR DRIVER - L298N
// =======================================================

const int ENA = 5;
const int IN1 = 7;
const int IN2 = 8;

const int ENB = 6;
const int IN3 = 9;
const int IN4 = 10;

// Motor speeds
int motorSpeed = 120;
int slowSpeed = 85;
int turnSpeed = 110;

// =======================================================
// 2. SERVO MOTORS
// =======================================================

Servo arm;
Servo gripper;

const int ARM_PIN = 45;
const int GRIPPER_PIN = 47;

// Preserve the movement from your original program
const int ARM_UP = 60;
const int ARM_MIDDLE = 50;
const int ARM_DOWN = 0;

const int GRIPPER_OPEN = 150;
const int GRIPPER_MIDDLE = 80;
const int GRIPPER_CLOSE = 100;

// =======================================================
// 3. FIVE CHANNEL IR SENSOR
// =======================================================

const int IR[5] = {22, 23, 24, 25, 26};

// IMPORTANT:
// Change this after testing your sensor.
//
// LOW  = Black
// HIGH = White
//
const int BLACK_LEVEL = LOW;

// =======================================================
// 4. TCS3200 COLOUR SENSOR
// =======================================================

const int TCS_S0 = 30;
const int TCS_S1 = 31;
const int TCS_S2 = 32;
const int TCS_S3 = 33;
const int TCS_OUT = 34;
const int TCS_LED = 35;

// Set true if HIGH turns the LED on.
// Change to false if your module uses active LOW.
const bool LED_ACTIVE_HIGH = true;

// =======================================================
// 5. SPEED AND TURN SETTINGS
// =======================================================

// These are initial test values.
// Tune on your actual robot.

const int BASE_SPEED = 120;
const int CORRECTION_SPEED = 35;

const unsigned long TURN_90_TIME = 450;
const unsigned long TURN_180_TIME = 900;

const unsigned long BRANCH_DRIVE_TIME = 900;
const unsigned long PICKUP_TIME = 1200;
const unsigned long DELIVERY_TIME = 1200;

// Junction debounce
const int JUNCTION_CONFIRM_COUNT = 3;
const unsigned long JUNCTION_LOCK_TIME = 800;

// Maximum time to tolerate a temporary line gap
const unsigned long LINE_LOST_LIMIT = 350;

// =======================================================
// 6. MISSION VARIABLES
// =======================================================

int ballNumber = 0;
int stationNumber = 0;
int baseNumber = 0;

// Colour:
// 1 = Red
// 2 = Blue
// 3 = Green
// 0 = Unknown

enum Colour {
  NO_COLOUR = 0,
  RED = 1,
  BLUE = 2,
  GREEN = 3
};

// =======================================================
// 7. ROBOT STATES
// =======================================================

enum RobotState {

  MANUAL_MODE,

  AUTO_TOP_LINE,
  AUTO_DOWN_RIGHT,
  AUTO_BALL_SEARCH,
  AUTO_PICK_BALL,
  AUTO_RETURN_FROM_BALL,
  AUTO_MOVE_TO_STATIONS,
  AUTO_STATION_SEARCH,
  AUTO_DELIVER_BALL,
  AUTO_RETURN_FROM_STATION,
  AUTO_RETURN_BASE,

  MISSION_COMPLETE,
  EMERGENCY_STOP
};

RobotState currentState = MANUAL_MODE;

// =======================================================
// 8. CONTROL VARIABLES
// =======================================================

bool autoMode = false;

int junctionCounter = 0;
int junctionStable = 0;

bool junctionLocked = false;
unsigned long lastJunctionTime = 0;

unsigned long lineLostTime = 0;

bool colourReady = true;

int colourPaperCounter = 0;

bool ballCollected = false;
bool ballDelivered = false;

bool missionError = false;

// =======================================================
// 9. SETUP
// =======================================================

void setup() {

  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // IR sensor
  for (int i = 0; i < 5; i++) {
    pinMode(IR[i], INPUT);
  }

  // TCS3200
  pinMode(TCS_S0, OUTPUT);
  pinMode(TCS_S1, OUTPUT);
  pinMode(TCS_S2, OUTPUT);
  pinMode(TCS_S3, OUTPUT);

  pinMode(TCS_OUT, INPUT);
  pinMode(TCS_LED, OUTPUT);

  digitalWrite(
    TCS_LED,
    LED_ACTIVE_HIGH ? HIGH : LOW
  );

  // TCS3200 frequency scaling: 20%
  digitalWrite(TCS_S0, HIGH);
  digitalWrite(TCS_S1, LOW);

  // Servos
  arm.attach(ARM_PIN);
  gripper.attach(GRIPPER_PIN);

  arm.write(ARM_MIDDLE);
  gripper.write(GRIPPER_MIDDLE);

  // Communication
  Serial.begin(9600);
  Serial1.begin(9600);

  stopMotor();

  Serial.println();
  Serial.println("================================");
  Serial.println(" AIROST DELIVERY ROBOT READY");
  Serial.println(" Arduino MEGA 2560");
  Serial.println("================================");

  Serial.println("MANUAL COMMANDS:");
  Serial.println("F = Forward");
  Serial.println("B = Backward");
  Serial.println("L = Left");
  Serial.println("R = Right");
  Serial.println("S = Stop");
  Serial.println("U = Arm Up");
  Serial.println("D = Arm Down");
  Serial.println("O = Gripper Open");
  Serial.println("C = Gripper Close");
  Serial.println("M = Servo Middle");
  Serial.println("1 = Servo Test");

  Serial.println("A = Automatic Mode");
  Serial.println("X = Cancel Auto Mode");
}

// =======================================================
// 10. MAIN LOOP
// =======================================================

void loop() {

  readBluetooth();

  if (currentState == EMERGENCY_STOP) {
    stopMotor();
    return;
  }

  if (currentState == MANUAL_MODE) {
    return;
  }

  automaticMission();
}

// =======================================================
// 11. BLUETOOTH CONTROL
// =======================================================

void readBluetooth() {

  while (Serial1.available() || Serial.available()) {

    char command;

    if (Serial1.available()) {
      command = Serial1.read();
    }
    else {
      command = Serial.read();
    }

    switch (command) {

      case 'F':
      case 'f':
        if (currentState == MANUAL_MODE) {
          forward(motorSpeed);
        }
        break;

      case 'B':
      case 'b':
        if (currentState == MANUAL_MODE) {
          backward(motorSpeed);
        }
        break;

      case 'L':
      case 'l':
        if (currentState == MANUAL_MODE) {
          turnLeft();
        }
        break;

      case 'R':
      case 'r':
        if (currentState == MANUAL_MODE) {
          turnRight();
        }
        break;

      case 'S':
      case 's':
        stopMotor();
        currentState = EMERGENCY_STOP;
        autoMode = false;
        announce("Emergency stop");
        break;

      case 'U':
      case 'u':
        if (currentState == MANUAL_MODE) {
          arm.write(ARM_UP);
        }
        break;

      case 'D':
      case 'd':
        if (currentState == MANUAL_MODE) {
          arm.write(ARM_DOWN);
        }
        break;

      case 'O':
      case 'o':
        if (currentState == MANUAL_MODE) {
          gripper.write(GRIPPER_OPEN);
        }
        break;

      case 'C':
      case 'c':
        if (currentState == MANUAL_MODE) {
          gripper.write(GRIPPER_CLOSE);
        }
        break;

      case 'M':
      case 'm':
        if (currentState == MANUAL_MODE) {
          arm.write(ARM_MIDDLE);
          gripper.write(GRIPPER_MIDDLE);
        }
        break;

      case '1':
        if (currentState == MANUAL_MODE) {
          servoTest();
        }
        break;

      case 'A':
      case 'a':
        startAutomaticMode();
        break;

      case 'X':
      case 'x':
        stopMotor();
        autoMode = false;
        currentState = MANUAL_MODE;
        announce("Manual mode activated");
        break;
    }
  }
}

// =======================================================
// 12. START AUTOMATIC MODE
// =======================================================

void startAutomaticMode() {

  stopMotor();

  ballNumber = 0;
  stationNumber = 0;
  baseNumber = 0;

  junctionCounter = 0;
  junctionStable = 0;

  ballCollected = false;
  ballDelivered = false;
  missionError = false;

  colourPaperCounter = 0;
  colourReady = true;

  junctionLocked = false;

  arm.write(ARM_MIDDLE);
  gripper.write(GRIPPER_MIDDLE);

  autoMode = true;

  currentState = AUTO_TOP_LINE;

  announce("Automatic mode started");
}

// =======================================================
// 13. MOTOR FUNCTIONS
// =======================================================

void forward(int speedValue) {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, speedValue);
  analogWrite(ENB, speedValue);
}

void backward(int speedValue) {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, speedValue);
  analogWrite(ENB, speedValue);
}

void turnLeft() {

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, turnSpeed);
  analogWrite(ENB, turnSpeed);
}

void turnRight() {

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  analogWrite(ENA, turnSpeed);
  analogWrite(ENB, turnSpeed);
}

void stopMotor() {

  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =======================================================
// 14. TURNING FUNCTIONS
// =======================================================

void turnLeft90() {

  stopMotor();
  delay(150);

  turnLeft();
  delay(TURN_90_TIME);

  stopMotor();
  delay(150);

  resetJunction();
}

void turnRight90() {

  stopMotor();
  delay(150);

  turnRight();
  delay(TURN_90_TIME);

  stopMotor();
  delay(150);

  resetJunction();
}

void turnAround() {

  stopMotor();
  delay(150);

  turnRight();
  delay(TURN_180_TIME);

  stopMotor();
  delay(150);

  resetJunction();
}

void resetJunction() {

  junctionStable = 0;
  junctionLocked = true;

  lastJunctionTime = millis();
}

// =======================================================
// 15. READ FIVE IR SENSORS
// =======================================================

bool isBlack(int sensorValue) {

  return sensorValue == BLACK_LEVEL;
}

int readLinePosition() {

  const int weights[5] = {
    -2, -1, 0, 1, 2
  };

  long weightedSum = 0;
  int total = 0;

  for (int i = 0; i < 5; i++) {

    int value = digitalRead(IR[i]);

    if (isBlack(value)) {

      weightedSum += weights[i] * 100;
      total++;
    }
  }

  if (total == 0) {
    return 999;
  }

  return weightedSum / total;
}

// =======================================================
// 16. JUNCTION DETECTION
// =======================================================

bool detectJunction() {

  int blackCount = 0;

  for (int i = 0; i < 5; i++) {

    if (isBlack(digitalRead(IR[i]))) {
      blackCount++;
    }
  }

  // Initial assumption:
  // Four or five sensors detect black.
  bool possibleJunction = blackCount >= 4;

  if (junctionLocked) {

    if (millis() - lastJunctionTime >
        JUNCTION_LOCK_TIME) {

      junctionLocked = false;
    }
    else {
      return false;
    }
  }

  if (possibleJunction) {
    junctionStable++;
  }
  else {
    junctionStable = 0;
  }

  if (junctionStable >= JUNCTION_CONFIRM_COUNT) {

    junctionStable = 0;

    junctionLocked = true;
    lastJunctionTime = millis();

    return true;
  }

  return false;
}

// =======================================================
// 17. PID-STYLE LINE FOLLOWING
// =======================================================

void lineFollow() {

  int position = readLinePosition();

  if (position == 999) {

    if (lineLostTime == 0) {
      lineLostTime = millis();
    }

    // Brief gap: continue forward slowly.
    if (millis() - lineLostTime < LINE_LOST_LIMIT) {
      forward(slowSpeed);
    }
    else {
      stopMotor();
    }

    return;
  }

  lineLostTime = 0;

  int correction = position * CORRECTION_SPEED;

  int leftSpeed = BASE_SPEED + correction;
  int rightSpeed = BASE_SPEED - correction;

  leftSpeed = constrain(leftSpeed, 0, 200);
  rightSpeed = constrain(rightSpeed, 0, 200);

  // Left motor
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  // Right motor
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  analogWrite(ENA, leftSpeed);
  analogWrite(ENB, rightSpeed);
}

// =======================================================
// 18. TCS3200 RAW COLOUR READING
// =======================================================

unsigned long readTCS(bool s2, bool s3) {

  digitalWrite(TCS_S2, s2);
  digitalWrite(TCS_S3, s3);

  delay(30);

  unsigned long reading =
    pulseIn(TCS_OUT, LOW, 100000);

  return reading;
}

// =======================================================
// 19. COLOUR CLASSIFICATION
// =======================================================

int detectColour() {

  unsigned long red =
    readTCS(LOW, LOW);

  unsigned long blue =
    readTCS(LOW, HIGH);

  unsigned long green =
    readTCS(HIGH, HIGH);

  // Zero means timeout or invalid measurement.
  if (red == 0 || blue == 0 || green == 0) {
    return NO_COLOUR;
  }

  unsigned long smallest = min(red, min(blue, green));

  unsigned long middle = max(
    min(red, blue),
    min(max(red, blue), green)
  );

  // Reject readings without enough colour separation.
  // This is an initial threshold, not calibrated data.
  if (smallest * 100 > middle * 85) {
    return NO_COLOUR;
  }

  if (smallest == red) {
    return RED;
  }

  if (smallest == blue) {
    return BLUE;
  }

  if (smallest == green) {
    return GREEN;
  }

  return NO_COLOUR;
}

// =======================================================
// 20. READ THREE COLOUR PAPERS
// =======================================================

void readMissionColours() {

  int colour = detectColour();

  if (colour == NO_COLOUR) {

    colourReady = true;
    return;
  }

  if (!colourReady) {
    return;
  }

  colourReady = false;

  if (colourPaperCounter == 0) {

    if (colour == RED) ballNumber = 1;
    if (colour == BLUE) ballNumber = 2;
    if (colour == GREEN) ballNumber = 3;

    if (ballNumber != 0) {

      announce(
        ballNumber == 1 ? "Red. Ball number one" :
        ballNumber == 2 ? "Blue. Ball number two" :
                          "Green. Ball number three"
      );

      colourPaperCounter = 1;
    }
  }

  else if (colourPaperCounter == 1) {

    if (colour == RED) stationNumber = 1;
    if (colour == BLUE) stationNumber = 2;
    if (colour == GREEN) stationNumber = 3;

    if (stationNumber != 0) {

      announce(
        stationNumber == 1 ? "Red. Station number one" :
        stationNumber == 2 ? "Blue. Station number two" :
                             "Green. Station number three"
      );

      colourPaperCounter = 2;
    }
  }

  else if (colourPaperCounter == 2) {

    if (colour == RED) {
      baseNumber = 1;
    }
    else if (colour == BLUE) {
      baseNumber = 2;
    }
    else {
      announce("Invalid base colour");
      return;
    }

    announce(
      baseNumber == 1 ?
      "Red. Base one" :
      "Blue. Base two"
    );

    colourPaperCounter = 3;

    Serial.println("MISSION INFORMATION STORED");
    Serial.print("Ball: ");
    Serial.println(ballNumber);

    Serial.print("Station: ");
    Serial.println(stationNumber);

    Serial.print("Base: ");
    Serial.println(baseNumber);
  }
}

// =======================================================
// 21. SERVO PICKUP FUNCTION
// =======================================================

void pickBall() {

  stopMotor();

  announce("Picking up ball");

  // Open gripper
  gripper.write(GRIPPER_OPEN);
  delay(500);

  // Lower arm
  arm.write(ARM_DOWN);
  delay(PICKUP_TIME);

  // Close gripper
  gripper.write(GRIPPER_CLOSE);
  delay(700);

  // Raise arm
  arm.write(ARM_UP);
  delay(PICKUP_TIME);

  ballCollected = true;

  announce("Ball collected");
}

// =======================================================
// 22. SERVO DELIVERY FUNCTION
// =======================================================

void deliverBall() {

  stopMotor();

  announce("Delivering ball");

  // Lower arm
  arm.write(ARM_DOWN);
  delay(DELIVERY_TIME);

  // Open gripper
  gripper.write(GRIPPER_OPEN);
  delay(700);

  // Raise arm
  arm.write(ARM_UP);
  delay(DELIVERY_TIME);

  // Return gripper to middle
  gripper.write(GRIPPER_MIDDLE);

  ballDelivered = true;

  announce("Ball delivered successfully");
}

// =======================================================
// 23. BLUETOOTH ANNOUNCEMENTS
// =======================================================

void announce(const char *message) {

  Serial.println(message);
  Serial1.println(message);
}

// =======================================================
// 24. AUTOMATIC MISSION CONTROLLER
// =======================================================

void automaticMission() {

  switch (currentState) {

    // ---------------------------------
    // FOLLOW TOP LINE
    // ---------------------------------

    case AUTO_TOP_LINE:

      lineFollow();

      // Read colour papers while travelling.
      readMissionColours();

      // Top-right corner.
      if (detectJunction() &&
          colourPaperCounter == 3) {

        announce("Top line completed");

        turnRight90();

        junctionCounter = 0;

        currentState = AUTO_DOWN_RIGHT;
      }

      break;

    // ---------------------------------
    // FOLLOW RIGHT SIDE DOWN
    // ---------------------------------

    case AUTO_DOWN_RIGHT:

      lineFollow();

      if (detectJunction()) {

        announce("Bottom route detected");

        // Turn from right vertical line
        // onto bottom horizontal line.
        turnRight90();

        junctionCounter = 0;

        currentState = AUTO_BALL_SEARCH;
      }

      break;

    // ---------------------------------
    // SEARCH FOR SELECTED BALL
    // ---------------------------------

    case AUTO_BALL_SEARCH:

      lineFollow();

      if (detectJunction()) {

        junctionCounter++;

        Serial.print("Ball branch: ");
        Serial.println(junctionCounter);

        // Travelling left:
        // Ball 1, then Ball 2, then Ball 3.

        if (junctionCounter == ballNumber) {

          stopMotor();

          announce("Target ball branch found");

          // Ball branches extend downwards.
          turnRight90();

          currentState = AUTO_PICK_BALL;
        }
      }

      break;

    // ---------------------------------
    // PICK BALL
    // ---------------------------------

    case AUTO_PICK_BALL:

      forward(slowSpeed);
      delay(BRANCH_DRIVE_TIME);

      stopMotor();

      pickBall();

      // Turn around inside the branch.
      turnAround();

      currentState = AUTO_RETURN_FROM_BALL;

      break;

    // ---------------------------------
    // RETURN FROM BALL BRANCH
    // ---------------------------------

    case AUTO_RETURN_FROM_BALL:

      // Follow branch back to main line.
      lineFollow();

      if (detectJunction()) {

        // Face towards the right-side corner.
        // Rejoin the bottom main line.
        turnRight90();

        junctionCounter = 0;

        currentState = AUTO_MOVE_TO_STATIONS;

        announce("Returning to station route");
      }

      break;

    // ---------------------------------
    // MOVE TO RIGHT CORNER
    // ---------------------------------

    case AUTO_MOVE_TO_STATIONS:

      lineFollow();

      if (detectJunction()) {

        // Bottom-right corner:
        // Turn left to travel upwards.
        turnLeft90();

        junctionCounter = 0;

        currentState = AUTO_STATION_SEARCH;

        announce("Searching for station");
      }

      break;

    // ---------------------------------
    // SEARCH FOR STATION
    // ---------------------------------

    case AUTO_STATION_SEARCH:

      lineFollow();

      if (detectJunction()) {

        junctionCounter++;

        Serial.print("Station branch: ");
        Serial.println(junctionCounter);

        // Travelling upwards:
        // Station 3, then 2, then 1.

        int encounteredStation = 4 - junctionCounter;

        if (encounteredStation == stationNumber) {

          announce("Target station found");

          // Station branches extend to the right.
          turnRight90();

          currentState = AUTO_DELIVER_BALL;
        }
      }

      // Top-right corner:
      // Only exit if all three stations have
      // been passed and none was selected.
      if (junctionCounter >= 3) {

        if (!ballDelivered) {

          announce("Station not found");
          stopMotor();

          currentState = EMERGENCY_STOP;
        }
      }

      break;

    // ---------------------------------
    // DELIVER BALL
    // ---------------------------------

    case AUTO_DELIVER_BALL:

      forward(slowSpeed);
      delay(BRANCH_DRIVE_TIME);

      stopMotor();

      deliverBall();

      turnAround();

      currentState = AUTO_RETURN_FROM_STATION;

      break;

    // ---------------------------------
    // RETURN FROM STATION
    // ---------------------------------

    case AUTO_RETURN_FROM_STATION:

      lineFollow();

      if (detectJunction()) {

        // Rejoin the vertical main route.
        turnLeft90();

        junctionCounter = 0;

        currentState = AUTO_RETURN_BASE;

        announce("Returning to selected base");
      }

      break;

    // ---------------------------------
    // RETURN TO SELECTED BASE
    // ---------------------------------

    case AUTO_RETURN_BASE:

      lineFollow();

      if (baseNumber == 1) {

        // Follow vertical line to top corner.
        // Then turn left towards Base 1.

        if (detectJunction()) {

          turnLeft90();

          delay(100);

          lineFollow();
        }

        // Base 1 arrival must be confirmed
        // with the actual map marker or
        // calibrated arrival distance.

      }

      else if (baseNumber == 2) {

        // Follow vertical route towards bottom.
        // At bottom corner, turn right towards Base 2.

        if (detectJunction()) {

          junctionCounter++;

          if (junctionCounter == 1) {
            turnRight90();
          }
        }

        // Base 2 arrival must be confirmed
        // with the actual map marker or
        // calibrated arrival distance.
      }

      break;

    // ---------------------------------
    // MISSION COMPLETE
    // ---------------------------------

    case MISSION_COMPLETE:

      stopMotor();

      announce("Mission complete");

      autoMode = false;

      currentState = MANUAL_MODE;

      break;

    // ---------------------------------
    // EMERGENCY STOP
    // ---------------------------------

    case EMERGENCY_STOP:

      stopMotor();

      break;

    default:
      stopMotor();
      break;
  }
}

// =======================================================
// 25. SERVO TEST
// =======================================================

void servoTest() {

  arm.write(ARM_UP);
  gripper.write(GRIPPER_OPEN);
  delay(1000);

  arm.write(ARM_MIDDLE);
  gripper.write(GRIPPER_MIDDLE);
  delay(1000);

  arm.write(ARM_DOWN);
  gripper.write(GRIPPER_CLOSE);
  delay(1000);

  arm.write(ARM_MIDDLE);
  gripper.write(GRIPPER_MIDDLE);
  delay(1000);
}