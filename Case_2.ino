#include "MeMegaPi.h"

// Hardware Setup
MeMegaPiDCMotor motor1(PORT1A);
MeMegaPiDCMotor motor2(PORT1B);
MeMegaPiDCMotor motor3(PORT2A);
MeMegaPiDCMotor motor4(PORT2B);
	
MeUltrasonicSensor ultraSensor(PORT_6);
MeLineFollower lineFinder(PORT_5);

// Movement Settings
int leftMotor = 210;
int rightMotor = -210;

float turnRatio = 0.6;
float slowRatio = 0.75;

int stopDistance = 10;

// Line-Following State
int lastDirection = 0;
unsigned long lineLostTime = 0;
const unsigned long recoveryDuration = 5000;
bool searchingForLine = false;

// Obstacle Detection and Turn State
int distance = 100;
unsigned long lastUltraTime = 0;
const unsigned long ultraInterval = 50;

bool turningAround = false;
unsigned long turnStartTime = 0;
const unsigned long uTurnDuration = 800; // Blind spin time (ms) before searching for the line

// Motor Control Functions
void stopMotors() {
  motor1.stop();
  motor2.stop();
  motor3.stop();
  motor4.stop();
}

void moveForward() {
  motor2.run(rightMotor);
  motor4.run(leftMotor);
}

void moveBackwards() {
  motor2.run(-rightMotor * slowRatio);
  motor4.run(-leftMotor * slowRatio);
}

void turnLeft() {
  motor2.run(rightMotor);
  motor4.run(-leftMotor * turnRatio);
}

void turnRight() {
  motor2.run(-rightMotor * turnRatio);
  motor4.run(leftMotor);
}

void fastRight() {
  motor2.run(-rightMotor);
  motor4.run(leftMotor);
}

// Line-Following Behavior
void followLine(int sensorState, bool reachingEnd, unsigned long currentMillis) {
  if (sensorState == S1_IN_S2_IN) {
    moveForward();
    searchingForLine = false;
    lastDirection = 0;
  }
  else if (sensorState == S1_IN_S2_OUT) {
    turnLeft();
    lastDirection = -1;
    searchingForLine = false;
  }
  else if (sensorState == S1_OUT_S2_IN) {
    turnRight();
    lastDirection = 1;
    searchingForLine = false;
  }
  else if (sensorState == S1_OUT_S2_OUT) {
    if (reachingEnd) {
      stopMotors();
    }
    else {
      if (!searchingForLine) {
        lineLostTime = currentMillis;
        searchingForLine = true;
      }

      unsigned long elapsedTime = currentMillis - lineLostTime;

      if (elapsedTime <= recoveryDuration) {
        stopMotors();
      }
      else if (lastDirection == -1) {
        turnLeft();
      }
      else if (lastDirection == 1) {
        turnRight();
      }
      else {
        moveBackwards();
      }
    }
  }
}

// Obstacle Handling
void handleObstacle(int sensorState, unsigned long currentMillis) {
  if (!turningAround && distance < 10) {
    turningAround = true;
    turnStartTime = currentMillis;
    searchingForLine = false;
  }

  if (!turningAround) {
    return;
  }

  unsigned long turnElapsed = currentMillis - turnStartTime;

  if (turnElapsed < uTurnDuration || sensorState == S1_OUT_S2_OUT) {
    fastRight();
  }
  else {
    turningAround = false;
    lastDirection = 0;
    moveForward();
  }
}

// Arduino Setup
void setup() {
  stopMotors();
}

// Main Control Loop
void loop() {
  // Read the ultrasonic sensor every "ultraInterval" milliseconds
  unsigned long currentMillis = millis();
  if (currentMillis - lastUltraTime >= ultraInterval) {
    lastUltraTime = currentMillis;
    distance = ultraSensor.distanceCm() - 4;
  }

  // Read the line sensor state
  int sensorState = lineFinder.readSensors();

  if (currentMillis > 40000) {
    // Time Out
    stopMotors();
  }
  else if (currentMillis > 38900) {
    // Reaching end of time
    followLine(sensorState, true, currentMillis);
  }
  else if (distance < 10 || turningAround) {
    // Obstacle Handling
    handleObstacle(sensorState, currentMillis);
  }
  else {
    // Normal Operation
    followLine(sensorState, false, currentMillis);
  }
}
