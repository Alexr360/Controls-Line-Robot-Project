#include "MeMegaPi.h"


MeMegaPiDCMotor motor1(PORT1A);
MeMegaPiDCMotor motor2(PORT1B);
MeMegaPiDCMotor motor3(PORT2A);
MeMegaPiDCMotor motor4(PORT2B);


MeUltrasonicSensor ultraSensor(PORT_6);


// Ultrasonic & detection thresholds (cm)
const float detectDistance = 25.0;
const float targetDistance = 10.0;
const float distTolerance = 0.5;
float distance = 100.0;


// Sweep & open-loop angle estimation parameters
const int slowSweepSpeed = 55;
const float sweepDegPerSec = 60.0;
const unsigned long leftSweepMs = 250;
const unsigned long rightMinimumMs = 250;
const unsigned long rightMaximumMs = 500;


float currentAngle = 0.0;
float minAngle = 0.0;
float minDistance = 999.0;
bool obstacleRoutineStarted = false;
unsigned long routineStartTime = 0;
unsigned long leftSweepCompletedElapsed = 0;
bool leftSweepComplete = false;
bool rightSweepComplete = false;
bool minimumAlignmentComplete = false;
float previousSweepDistance = 100.0;
int increasingSweepReadings = 0;
int alignmentDirection = 0;
float previousAlignmentDistance = 100.0;
int increasingAlignmentReadings = 0;
bool alignmentReversing = false;


// Distance PID gains
float Kp_dist = 10.0;
float Ki_dist = 0.5;
float Kd_dist = 1.2;
float distIntegral = 0.0;
float prevDistError = 0.0;


unsigned long lastLoopTime = 0;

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

void driveAtSpeed(int speed) {
  int motorSpeed = constrain(speed, -255, 255);
  motor2.run(motorSpeed);
  motor4.run(motorSpeed);
}

void turnLeftAtSpeed(int speed) {
  int turnSpeed = constrain(speed, 0, 255);
  motor2.run(turnSpeed);
  motor4.run(constrain(-turnSpeed * turnRatio, -255, 255));
}

void turnRightAtSpeed(int speed) {
  int turnSpeed = constrain(speed, 0, 255);
  motor2.run(constrain(-turnSpeed * turnRatio, -255, 255));
  motor4.run(turnSpeed);
}


void setup() {
 stopMotors();
 distance = ultraSensor.distanceCm() - 4;
}

// Sweep for minimum distance and align to it
int sweepStage = 0;
float previousDistance = 0.0;
int increasingReadings = 0;

bool stepScan(int dir, float angleScale, float dt) {
  if (dir < 0) turnLeftAtSpeed(slowSweepSpeed);
  else turnRightAtSpeed(slowSweepSpeed);

  currentAngle += dir * sweepDegPerSec * dt * angleScale;

  if (distance < minDistance) {
    minDistance = distance;
    minAngle = currentAngle;
  }

  increasingReadings = (distance > previousDistance) ? increasingReadings + 1 : 0;
  previousDistance = distance;

  return increasingReadings >= 5;
}

bool returnToMinimum(float dt) {
  if (stepScan(alignmentDirection, 0.5f, dt)) {
    stopMotors();
    if (!alignmentReversing) {
      alignmentDirection = -alignmentDirection;
      alignmentReversing = true;
      increasingReadings = 0;
    } else {
      distIntegral = 0.0;
      prevDistError = distance - targetDistance;
      sweepStage = 3;
    }
  }
  return sweepStage == 3;
}

bool sweepForMinimumDistance(unsigned long now, float dt) {
  unsigned long elapsed = now - routineStartTime;

  if (sweepStage == 0) {
    if (stepScan(-1, 1.0f, dt) || elapsed >= leftSweepMs) {
      sweepStage = 1;
      leftSweepCompletedElapsed = elapsed;
      previousDistance = distance;
      increasingReadings = 0;
    }
    return false;
  }

  if (sweepStage == 1) {
    unsigned long rightElapsed = elapsed - leftSweepCompletedElapsed;
    bool rising = stepScan(1, 1.0f, dt);
    if (rightElapsed >= rightMaximumMs || (rightElapsed >= rightMinimumMs && rising)) {
      stopMotors();
      sweepStage = 2;
      alignmentDirection = minAngle < currentAngle ? -1 : 1;
      previousDistance = distance;
      increasingReadings = 0;
      alignmentReversing = false;
    }
    return false;
  }

  return returnToMinimum(dt);
}


// Move to exact distance using PID control
void moveToExactDistance(float dt) {
 float distError = distance - targetDistance;

 if (abs(distError) <= distTolerance) {
   stopMotors();
   distIntegral = 0.0;
 } 
 else {
   distIntegral = constrain(distIntegral + distError * dt, -30.0, 30.0);
   float derivative = (distError - prevDistError) / dt;
   prevDistError = distError;

   float rawFwd = (Kp_dist * distError) + (Ki_dist * distIntegral) + (Kd_dist * derivative);
   int activeFwdCmd = (int)rawFwd;
   driveAtSpeed(activeFwdCmd);
 }
}



// Main loop
void loop() {
  unsigned long now = millis();
  float dt = (now - lastLoopTime) / 1000.0;
  if (dt <= 0.0) return;
  lastLoopTime = now;

  distance = ultraSensor.distanceCm() - 4;

  if (!obstacleRoutineStarted) {
    stopMotors();
    if (distance <= detectDistance) {
      currentAngle = 0.0;
      minAngle = 0.0;
      minDistance = distance;
      routineStartTime = now;
      leftSweepCompletedElapsed = 0;
      sweepStage = 0;
      previousDistance = distance;
      increasingReadings = 0;
      alignmentDirection = 0;
      alignmentReversing = false;
      obstacleRoutineStarted = true;
    }
  } 
  else {
    if (sweepStage == 3 || sweepForMinimumDistance(now, dt)) {
      moveToExactDistance(dt);
    }
  }
}
