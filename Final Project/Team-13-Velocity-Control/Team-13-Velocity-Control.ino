#include <Arduino.h>
#include <simplesmartmotor.h>
#include <Wire.h>

#define MAX_DISTANCE 1.0 //will never need to travel more than 1 meter
#define MAX_ANGLE 180 //will never need to turn more than 180 degrees
#define MAX_RPM 30.0 //maximum wheel speed in RPM
#define MIN_RPM 5.0 //minimum wheel speed in RPM
#define RAMP_RATE 2.0 //absolute value of slope of RPM (RPM/sec)
#define D 0.07 // wheel diameter in m
#define W 0.115 //track width
#define L 0.195 //length of vehicle

//define left motor + related parameters
SimpleSmartMotor wheelLeft(Wire,0x0B);
float currLeft = 0.0; //current velocity of left wheel
float goalLeft = 0.0; //goal velocity of left wheel
//Velocity PID coefficients
float KpL = 10.0;
float KiL = 60.0;
float KdL = 0.0;

//define right motor + related parameters
SimpleSmartMotor wheelRight(Wire,0x0A);
float currRight = 0.0; //current velocity of right wheel
float goalRight = 0.0; //goal velocity of right wheel
//Velocity PID coefficients
float KpR = 10.0;
float KiR = 60.0;
float KdR = 0.0;


struct VelocityProfile {
  float tRamp; //time to ramp up/dpwm
  float tCruise; //time for constant rpm
  float tTotal; //total time
  float peakRPM; //maxRPM
};

VelocityProfile veloProfileBuild(float revs, float maxRPM, float accel){ //construct the velocity profile
  float a = accel/60.0; // rev/s^2
  float vMax = maxRPM/60.0; // rev/s
  float rampRevs = (vMax * vMax)/a;

  VelocityProfile prof;
  if (revs < rampRevs) {
    // Triangular profile when distance is too short to reach maxRPM
    float vPeak = sqrtf(revs * a);
    prof.peakRPM = vPeak * 60.0;
    prof.tRamp = vPeak/a;
    prof.tCruise = 0.0;
    prof.tTotal = 2.0*prof.tRamp;
  } else {
    // Trapezoidal profile
    prof.peakRPM = maxRPM;
    prof.tRamp = vMax/a;
    prof.tCruise = (revs - rampRevs)/vMax;
    prof.tTotal = 2.0 * prof.tRamp + prof.tCruise;
  }
  return prof;
}

float evalProfile(float elapsedSec, const VelocityProfile &prof) {
  if (elapsedSec <= 0.0 || elapsedSec >= prof.tTotal) {
    return 0.0;
  }

  //evaluate RPM based on where in profile motion is in
  float rawRPM = 0.0;
  if (elapsedSec < prof.tRamp) {
    rawRPM = prof.peakRPM * (elapsedSec/prof.tRamp);
  } else if (elapsedSec < prof.tRamp + prof.tCruise) {
    rawRPM = prof.peakRPM;
  } else {
    float decelElapsed = elapsedSec - prof.tRamp - prof.tCruise;
    float fracRemaining = 1.0 - (decelElapsed / prof.tRamp);
    rawRPM = prof.peakRPM * (fracRemaining > 0.0 ? fracRemaining : 0.0);
  }
  // Clamp RPM value
  if (rawRPM > 0.0 && rawRPM < MIN_RPM) {
    return (MIN_RPM < prof.peakRPM) ? MIN_RPM : prof.peakRPM;
  }
  return rawRPM;
}

void move(float leftRevs, float rightRevs) {
  float maxRevs = max(abs(leftRevs), abs(rightRevs));
  VelocityProfile prof = veloProfileBuild(maxRevs, MAX_RPM, RAMP_RATE);
  if ((prof.tTotal <= 0.0) || (maxRevs < pow(10, -5))) {
    stop();
    return;
  }

  float lScale = leftRevs/maxRevs; //effectively 1
  float rScale = rightRevs/maxRevs; //effectivel 1

  unsigned long startMs = millis();
  while (true) {
    float tSec = (millis() - startMs)/1000.0;
    if (tSec >= prof.tTotal) {
      break;
    }

    float RPM = evalProfile(tSec, prof);
    goalLeft = RPM*lScale;
    goalRight = RPM*rScale;
    printWheelStats();
    wheelLeft.write_rpm(goalLeft);
    wheelRight.write_rpm(goalRight);
    delay(20);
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
