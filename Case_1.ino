#include "MeMegaPi.h"

MeMegaPiDCMotor motor1(PORT1A);
MeMegaPiDCMotor motor2(PORT1B);
MeMegaPiDCMotor motor3(PORT2A);
MeMegaPiDCMotor motor4(PORT2B);

MeUltrasonicSensor ultraSensor(PORT_6);
MeLineFollower lineFinder(PORT_5);

int leftMotor = 200;
int rightMotor = -200;

float turnRatio = 0.5;
float slowRatio = 0.75;

int stopDistance = 10; // Distance in cm from front tread


// Last known direction:
// -1 = Left
//  1 = Right
//  0 = Unknown

int lastDirection = 0;

// Time when the line was first lost
unsigned long lineLostTime = 0;

// Maximum recovery duration (milliseconds)
const unsigned long recoveryDuration = 5000;

// Whether robot is currently searching
bool searchingForLine = false;

// ==========================================
// MOTOR CONTROL FUNCTIONS
// ==========================================

// Stop all motors
void stopMotors() {
  motor1.stop();
  motor2.stop();
  motor3.stop();
  motor4.stop();
}

// Drive forward
void moveForward() {
  motor2.run(rightMotor);
  motor4.run(leftMotor);
}

// Drive backwards
void moveBackwards() {
  motor2.run(-rightMotor);
  motor4.run(-leftMotor);
}

// Back Slow
void moveBackSlow() {
  motor2.run(-rightMotor*slowRatio);
  motor4.run(-leftMotor*slowRatio);
}

// Fast Right
void fastRight() {
  motor2.run(-rightMotor);
  motor4.run(leftMotor);
}

// Fast Left
void fastLeft() {
  motor2.run(rightMotor);
  motor4.run(-leftMotor);
}

// Turn left
void turnLeft() {
  motor2.run(rightMotor);
  motor4.run(-leftMotor*turnRatio);
}

// Turn right
void turnRight() {
  motor2.run(-rightMotor*turnRatio);
  motor4.run(leftMotor);
}

// SETUP

void setup() {
  stopMotors();
}

// MAIN CONTROL LOOP
void loop() {
  // Read line follower sensors
  int sensorState = lineFinder.readSensors();
  
  int distance = ultraSensor.distanceCm() - 4;

  if (distance >= 5) {
    // CASE 1: BOTH SENSORS DETECT BLACK
    if (sensorState == S1_IN_S2_IN) {
      moveForward();
      searchingForLine = false;
      lastDirection = 0;
    }

    // CASE 2: SENSOR 2 OUTSIDE BLACK LINE
    else if (sensorState == S1_IN_S2_OUT) {
      turnLeft();
      lastDirection = -1;
      searchingForLine = false;
    }

    // CASE 3: SENSOR 1 OUTSIDE BLACK LINE
    else if (sensorState == S1_OUT_S2_IN) {
      turnRight();
      lastDirection = 1;
      searchingForLine = false;
    }

    // CASE 4: BOTH SENSORS LOSE THE LINE
    else if (sensorState == S1_OUT_S2_OUT) {

      // Start the recovery timer only once
      if (!searchingForLine) {
        lineLostTime = millis();
        searchingForLine = true;
      }

      // Calculate elapsed recovery time
      unsigned long elapsedTime = millis() - lineLostTime;

      // RECOVERY ACTIVE (first half of recovery)
      if (elapsedTime < recoveryDuration) {
        // Last detected line was to the left
        if (lastDirection == -1) {
          turnLeft();
        }
        // Last detected line was to the right
        else if (lastDirection == 1) {
          turnRight();
        }
        // No known previous direction
        else if (elapsedTime < recoveryDuration) {
          moveBackSlow();
        }
        else {
          stopMotors();
        }
      }
      // RECOVERY TIMEOUT (2.5 SEC REACHED)
      else {
        stopMotors();
      }
    }
  }
  // Obsticle Detected
  else {
    stopMotors();
  }
}
