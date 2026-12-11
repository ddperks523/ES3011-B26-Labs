#include <Arduino.h>
#include <simplesmartmotor.h>
#include <Wire.h>

#define MAX_DISTANCE 1.0 //will never need to travel more than 1 meter
#define MAX_ANGLE 180.0 //will never need to turn more than 180 degrees
#define MAX_RPM 70.0 //maximum wheel speed in RPM
#define MIN_RPM 10.0 //minimum wheel speed in RPM
#define RAMP_RATE 10.0 //absolute value of slope of RPM (RPM/sec)
#define D 0.07 // wheel diameter in m
#define W 0.115 //track width
#define L 0.195 //length of vehicle

//define left motor + related parameters
SimpleSmartMotor wheelLeft(Wire,0x0B);
float currLeft = 0.0; //current velocity of left wheel
float goalLeft = 0.0; //goal velocity of left wheel
//Velocity PID coefficients
float KpL = 1.0;
float KiL = 12.0;
float KdL = 0.0;

//define right motor + related parameters
SimpleSmartMotor wheelRight(Wire,0x0A);
float currRight = 0.0; //current velocity of right wheel
float goalRight = 0.0; //goal velocity of right wheel
//Velocity PID coefficients
float KpR = 1.0;
float KiR = 12.0;
float KdR = 0.0;

struct VelocityProfile {
  float tRamp; //time to ramp up/dpwm
  float tCruise; //time for constant rpm
  float tTotal; //total time
  float peakRPM; //maxRPM
};

float currHeading = 0.0;

VelocityProfile veloProfileBuild(float revs, float maxRPM, float accel){ //construct the velocity profile
  float a = accel / 60.0;      // rev/s^2
  float vMax = maxRPM / 60.0;    // rev/s
  float rampRevs = (vMax * vMax) / (2.0 * a); // revolutions for ONE ramp (accel or decel)

  VelocityProfile profile;
  if (revs <= 0.0f || a <= 0.0f || vMax <= 0.0f) {
    prof.peakRPM = 0.0f;
    prof.tRamp = 0.0f;
    prof.tCruise = 0.0f;
    prof.tTotal = 0.0f;
    return profile;
  }

  if (revs < (2.0 * rampRevs)) {
    // Triangular profile: 2 * (0.5 * vPeak * tRamp) = revs, with tRamp = vPeak / a
    float vPeak = sqrtf(revs * a);
    prof.peakRPM = vPeak * 60.0;
    prof.tRamp = vPeak / a;
    prof.tCruise = 0.0;
    prof.tTotal = 2.0 * prof.tRamp;
  } else {
    // Trapezoidal profile
    prof.peakRPM = maxRPM;
    prof.tRamp = vMax / a;
    prof.tCruise = (revs - 2.0 * rampRevs) / vMax;
    prof.tTotal = 2.0 * prof.tRamp + prof.tCruise;
  }
  return profile;
}

float evalProfile(float elapsedSec, const VelocityProfile &prof) {
if (elapsedSec <= 0.0 || elapsedSec >= prof.tTotal || prof.tTotal <= 0.0) {
    return 0.0;
  }

  float rawRPM = 0.0;
  if (elapsedSec < prof.tRamp) {
    // Accelerate smoothly from 0 to peakRPM
    rawRPM = prof.peakRPM * (elapsedSec / prof.tRamp);
  } else if (elapsedSec < prof.tRamp + prof.tCruise) {
    // Cruise at peakRPM
    rawRPM = prof.peakRPM;
  } else {
    // Decelerate smoothly from peakRPM to 0 without going negative
    float decelElapsed = elapsedSec - prof.tRamp - prof.tCruise;
    float decelProgress = decelElapsed / prof.tRamp;
    if (decelProgress >= 1.0) {
      return 0.0;
    }
    if (decelProgress < 0.0) {
      decelProgress = 0.0;
    }
    rawRPM = prof.peakRPM * (1.0 - decelProgress);
  }

  // Only clamp to MIN_RPM during ramp-up/cruise; let deceleration taper to 0
  bool inDecel = (elapsedSec >= prof.tRamp + prof.tCruise);
  if (!inDecel && rawRPM > 0.0 && rawRPM < MIN_RPM) {
    return (MIN_RPM < prof.peakRPM) ? MIN_RPM : prof.peakRPM;
  }
  return (rawRPM > 0.0) ? rawRPM : 0.0;
}

void move(float leftRevs, float rightRevs) {
  float targetLeftRevs = fabsf(leftRevs);
  float targetRightRevs = fabsf(rightRevs);
  float maxRevs = max(targetLeftRevs, targetRightRevs);

  VelocityProfile prof = veloProfileBuild(maxRevs, MAX_RPM, RAMP_RATE);
  if ((prof.tTotal <= 0.0) || (maxRevs < pow(10.0, -5))) {
    stop();
    delay(150);
    return;
  }

  float lScale = (targetLeftRevs > pow(10.0, -5)) ? (leftRevs / targetLeftRevs) : 0.0;
  float rScale = (targetRightRevs > pow(10.0, -5)) ? (rightRevs / targetRightRevs) : 0.0;

  float leftRevsDone = 0.0;
  float rightRevsDone = 0.0;

  unsigned long startMs = millis();
  unsigned long lastLoopMs = startMs;
  const float maxDurationSec = prof.tTotal * 2.0 + 2.0;

  while (true) {
    unsigned long nowMs = millis();
    if (nowMs - lastLoopMs < LOOP_INTERVAL_MS) {
      continue;
    }

    float dt = (nowMs - lastLoopMs) / 1000.0;
    lastLoopMs = nowMs;
    if (dt <= 0.0) {
      continue;
    }

    float elapsedSec = (nowMs - startMs) / 1000.0;
    if (elapsedSec >= maxDurationSec) {
      break;
    }

    bool leftDone = (leftRevsDone >= targetLeftRevs);
    bool rightDone = (rightRevsDone >= targetRightRevs);
    if (leftDone && rightDone) {
      break;
    }

    float fbLeftRPM = wheelLeft.read_feedback();
    float fbRightRPM = wheelRight.read_feedback();

    leftRevsDone += fabsf(fbLeftRPM / 60.0) * dt;
    rightRevsDone += fabsf(fbRightRPM / 60.0) * dt;

    leftDone = (leftRevsDone >= targetLeftRevs);
    rightDone = (rightRevsDone >= targetRightRevs);
    if (leftDone && rightDone) {
      break;
    }

    float RPM = evalProfile(elapsedSec, prof);
    if (elapsedSec >= prof.tTotal) {
      float leftRem = targetLeftRevs - leftRevsDone;
      float rightRem = targetRightRevs - rightRevsDone;
      bool needsFinish = (!leftDone && leftRem > 0.01) || (!rightDone && rightRem > 0.01);
      rpm = needsFinish ? CREEP_RPM : 0.0;
    }

    goalLeft = leftDone ? 0.0 : (RPM * lScale);
    goalRight = rightDone ? 0.0 : (RPM * rScale);

    wheelLeft.write_rpm(goalLeft);
    wheelRight.write_rpm(goalRight);
  }

  stop();
  delay(150);
}

//to drive along a linear path, count the amount of times you need to 
void drive(float distance){
  float rotations = distance/(D*PI);
  move(rotations, -rotations);
}

void turn(float angleTurn){
  float rotations = (W/D)*(angleTurn/360.0);
  move(rotations, rotations);
}

void stop(){ //stop the  motors
  wheelLeft.write_rpm(0);
  wheelRight.write_rpm(0);
}

void printWheelStats(){
  Serial.print("Left Goal: ");
  Serial.print(goalLeft);
  Serial.print(" | Left Current: ");
  Serial.print(wheelLeft.read_feedback());

  Serial.print(" || Right Goal: ");
  Serial.print(goalRight);
  Serial.print(" | Right Current: ");
  Serial.println(wheelRight.read_feedback());
}

void setup() {
  Serial.begin(115200); //serial monitor initialize
  while(!Serial);

  Wire.begin(); // Init master i2c device
  wheelLeft.begin(); 
  wheelRight.begin();
  wheelLeft.tune_vel_pid(KpL, KiL, KdL); //Set velocity controller gains
  wheelRight.tune_vel_pid(KpR, KiR, KdR); //Set velocity controller gains

  delay(3000);

  //first 1m leg
  Serial.println("driving 1m forward...");
  drive(MAX_DISTANCE);
  stop();

  //180-degree turn
  Serial.println("turning 180 degrees...");
  turn(MAX_ANGLE);
  stop();

  //second 1m leg back
  Serial.println("driving 1m back...");
  drive(MAX_DISTANCE);
  stop();

  Serial.println("sequence finished!");
}

void loop() {
  //printWheelStats();
  //delay(20);
}
