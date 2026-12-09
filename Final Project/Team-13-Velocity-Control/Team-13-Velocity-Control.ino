#include <Arduino.h>
#include <simplesmartmotor.h>
#include <Wire.h>

#define MAX_DISTANCE 1.0 //will never need to travel more than 1 meter
#define MAX_ANGLE 180 //will never need to turn more than 180 degrees
#define MAX_RPM 40.0 //maximum wheel speed
#define MIN_RPM 1.0 //minimum wheel speed
#define RAMP_RATE //slope of ramp
#define T_STEADY //time velocity will be steady at max velocity
#define T_RAMP //time velocity will be ramping up/down
#define TOLERANCE = 2.0; //RPM tolerance
#define D = (7.0)/100.0 // wheel diameter
#define W = (11.5)/100.0 //track width
#define L = (19.5)/100.0 //length of vehicle

//vehicle proportions, in m
float wheelDiameter = (7.0)/100.0;
float trackWidth = (11.5)/100.0;
float carLength = (19.5)/100.0;

//define left motor + related parameters
SimpleSmartMotor wheelLeft(Wire,0x0B);
float KpL = 3.5;
float KiL = 0.5;
float KdL = 1.5;
float currLeft = 0.0; //current position of left wheel
float goalLeft = 0.0;

//define right motor + related parameters
SimpleSmartMotor wheelRight(Wire,0x0A);
float KpR = 1.5;
float KiR = 0.5;
float KdR = 3.5;
float currRight = 0.0; //current position of right wheel
float goalRight = 0.0;

float trapRPM(float elapsedSec, float revs, float maxRpm, float accelRpmS) { //RPM calculation based on trapezoidal profile
  float a = accelRpmS/60.0;  // rev/s^2
  float vMax = maxRpm/60.0;  // rev/s
  float rampRevs = (vMax * vMax) / a;

  // Use triangular profile if revs is too short to reach maxRpm
  if (revs < rampRevs) {
    vMax = sqrtf(revs * a);
    rampRevs = revs;
  }

  float tRamp = vMax / a;
  float tCruise = (revs - rampRevs) / vMax;
  float tTotal = 2.0 * tRamp + tCruise;

  if (elapsedSec <= 0.0 || elapsedSec >= tTotal){
    return 0.0;
  }
  if (elapsedSec < tRamp){
    return (vMax * 60.0) * (elapsedSec / tRamp);
  }
  if (elapsedSec < tRamp + tCruise){
    return vMax * 60.0;
  }
  return (vMax * 60.0) * (1.0 - (elapsedSec - tRamp - tCruise) / tRamp);
}

void move(float leftRevs, float rightRevs) {
  float maxRevs = max(abs(leftRevs), abs(rightRevs));
  if (maxRevs < (10^(-5))) return;

  float a = RAMP_SLOPE / 60.0;
  float vMax = MAX_RPM / 60.0;
  float rampRevs = (maxRevs < (vMax^2)/a) ? maxRevs : (vMax*vMax)/a;
  float peakRPM = (maxRevs < (vMax^2)/a) ? sqrt(maxRevs*a)*60.0 : MAX_RPM;
  float tRamp = (peakRPM/60.0)/a;
  float tCruise = (maxRevs-rampRevs)/(peakRPM/60.0);
  float tTotal = 2.0 * tRamp + tCruise;

  float lScale = leftRevs / maxRevs;
  float rScale = rightRevs / maxRevs;

  unsigned long start = millis();
  while (true) {
    float t = (millis() - start)/1000.0;
    if (t >= tTotal) break;

    float rpm = trapRPM(t, maxRevs, MAX_RPM, RAMP_SLOPE);
    wheelLeft.write_rpm(rpm * lScale);
    wheelRight.write_rpm(rpm * rScale);
    delay(20);
  }
  stop();
  delay(150);
}

//to drive along a linear path, count the amount of times you need to 
void drive(float distance){ //input of distance in meters
  float revs = distance/(PI*wheelDiameter);
  move(revs, revs);
}

void turn(float angleTurn){
  float revs = (0.5*trackWidth*(angleTurn*PI/180.0))/(PI*wheelDiameter);
  move(-revs, revs);
}

void stop(){ //stop the  motors
  wheelLeft.write_rpm(0);
  wheelLeft.write_rpm(0);
}

float velocityProfile(float elapsedSec, float revs, float maxRpm, float accelRpmS) {
  float a = accelRpmS/60.0;  // rev/s^2
  float vMax = maxRpm/60.0;  // rev/s
  float rampRevs = (vMax*vMax)/a;

  // Use triangular profile if revs is too short to reach maxRpm
  if (revs < rampRevs) {
    vMax = sqrt(revs*a);
    rampRevs = revs;
  }

  float tRamp = vMax / a;
  float tCruise = (revs - rampRevs) / vMax;
  float tTotal = 2.0*tRamp + tCruise;

  if (elapsedSec <= 0.0 || elapsedSec >= tTotal) return 0.0;
  if (elapsedSec < tRamp) return (vMax * 60.0) * (elapsedSec / tRamp);
  if (elapsedSec < tRamp + tCruise) return vMax * 60.0;
  return (vMax * 60.0) * (1.0 - (elapsedSec - tRamp - tCruise) / tRamp);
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
  printWheelStats();
  delay(20);
}
