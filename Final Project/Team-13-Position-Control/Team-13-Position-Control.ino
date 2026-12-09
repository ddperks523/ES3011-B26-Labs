#include <Arduino.h>
#include <simplesmartmotor.h>
#include <Wire.h>

#define MAX_DISTANCE 1.0 //will never need to travel more than 1 meter
#define MAX_ANGLE 180.0 //will never need to turn more than 180 degrees
#define TOLERANCE 15.0 //linear drive tolerance
#define ANG_TOLERANCE 8.0 //angle tolerance
#define D 0.07 // wheel diameter in m
#define W 0.115 //track width
#define L 0.195 //length of vehicle
unsigned long TIMESTEP = 8000; //timeout, in ms; mostly a failsafe, with good tuning this should never be hit


//define left motor + related parameters
SimpleSmartMotor wheelLeft(Wire,0x0B);
float currLeft = 0.0; //current position of left wheel
float goalLeft = 0.0;

//define right motor + related parameters
SimpleSmartMotor wheelRight(Wire,0x0A);
float currRight = 0.0; //current position of right wheel
float goalRight = 0.0;

//Position PID coefficients
float KpL = 120.0;
float KiL = 120.0;
float KdL = 20.0;


//Position PID coefficients
float KpR = 120.0;
float KiR = 120.0;
float KdR = 20.0;

//velocity debugging
float currTime = 0.0;
float lastTime = 0.0;
float lastLeft = 0.0;
float lastRight = 0.0;
float deltaTime;
float presentLeft;
float presentRight;
float leftSpeed;
float rightSpeed;
float lastLeftSpeed = 0.0;
float lastRightSpeed = 0.0;
float leftAvg;
float rightAvg;

//signage for offset
float leftSign;
float rightSign;

//to drive along a linear path, count the amount of times you need to 
void drive(float distance){ //input of distance in meters
  float rotations = distance/(D*PI);
    Serial.println(rotations);
  //get current motor positions
  currLeft = wheelLeft.read_feedback();
  currRight = wheelRight.read_feedback();  
  
  //move wheels
  goalLeft = currLeft + rotations*360.0;
  goalRight = currRight - rotations*360.0; //compensating for observed constant 10.0 position offset

  //offset signage calc
  leftSign = goalLeft/abs(goalLeft);
  rightSign = goalRight/abs(goalRight);

  //offset calc
  goalLeft += (leftSign * 15.0);
  goalRight += (rightSign * 15.0);

  Serial.print("Left Goal: ");
  Serial.print(goalLeft);

  Serial.print(" || Right Goal: ");
  Serial.println(goalRight);

  wheelLeft.write_angle(goalLeft);
  wheelRight.write_angle(goalRight);
}

void turn(float angleTurn){
  float rotations = (W/D)*(angleTurn/360.0);
  Serial.println(rotations);
  //get current motor positions
  currLeft = wheelLeft.read_feedback();
  currRight = wheelRight.read_feedback();
   
  //move wheels
  goalLeft = currLeft + rotations*360.0 + 15;
  goalRight = currRight + rotations*360.0 - 15; //compensating for observed constant 10.0 position offset

  //offset signage calc
  leftSign = goalLeft/abs(goalLeft);
  rightSign = goalRight/abs(goalRight);
//
//  //offset calc
//  goalLeft += (leftSign * 15.0);
//  goalRight += (rightSign * 15.0);
  
  wheelLeft.write_angle(goalLeft);
  wheelRight.write_angle(goalRight);
}

void stop(){ //stop the  motors
  wheelLeft.home();
  wheelRight.home();
}

void waitForCompletion(unsigned long timestep, bool isTurning){ //blocking timer to allow us allow motors to reach goal position
  unsigned long start = millis();
    while ((millis() - start) < timestep) {
      printWheelStats();
      if (checkReached(isTurning)) {
        Serial.println("goal reached!");
        Serial.print("Left diff: "); Serial.print(goalLeft - wheelLeft.read_feedback());
        Serial.print(" || Right diff: "); Serial.println(goalRight - wheelRight.read_feedback());
        delay(200);
        return;
      }
      delay(20);
    }
    Serial.print("Left diff: "); Serial.print(goalLeft - wheelLeft.read_feedback());
    Serial.print(" || Right diff: "); Serial.println(goalRight - wheelRight.read_feedback());
    Serial.println("timed out, moving on... ");
}

bool checkReached(bool isTurning){
  if (isTurning){
    return (fabs(wheelLeft.read_feedback() - goalLeft) < ANG_TOLERANCE) && (fabs(wheelRight.read_feedback() - goalRight) < ANG_TOLERANCE);
  } else{
    return (fabs(wheelLeft.read_feedback() - goalLeft) < TOLERANCE) && (fabs(wheelRight.read_feedback() - goalRight) < TOLERANCE);
  }
}

void printWheelStats(){
  currTime = millis();
  deltaTime = currTime - lastTime;
  presentLeft = wheelLeft.read_feedback();
  presentRight = wheelRight.read_feedback();

  leftSpeed = (presentLeft - lastLeft) / deltaTime;
  rightSpeed = (presentRight - lastRight) / deltaTime;

  leftAvg = (leftSpeed + lastLeftSpeed) / 2.0;
  rightAvg = (rightSpeed + lastRightSpeed) / 2.0;
  
  Serial.print("Left Goal: ");
  Serial.print(goalLeft);
  Serial.print(" | Left Current: ");
  Serial.print(presentLeft);
  Serial.print(" | Left Avg Speed: ");
  Serial.print(leftAvg);

  Serial.print(" || Right Goal: ");
  Serial.print(goalRight);
  Serial.print(" | Right Current: ");
  Serial.print(presentRight);
  Serial.print(" | Right Avg Speed: ");
  Serial.println(rightAvg);
  
  lastTime = currTime;
  lastLeft = presentLeft;
  lastRight = presentRight;
  lastLeftSpeed = leftSpeed;
  lastRightSpeed = rightSpeed;
}

void setup() {
  Serial.begin(115200); //serial monitor initialize
  while(!Serial);

  Wire.begin(); // Init master i2c device
  wheelLeft.begin(); 
  wheelLeft.tune_pos_pid(KpL, KiL, KdL); //Set position controller gains
  
  wheelRight.begin(); 
  wheelRight.tune_pos_pid(KpR, KiR, KdR); //Set position controller gains

  delay(3000);

  stop();

  //first 1m leg
  Serial.println("driving 1m forward...");
  drive(MAX_DISTANCE);
  waitForCompletion(TIMESTEP, false);
  //stop();

  //180-degree turn
  Serial.println("turning 180 degrees...");
  turn(MAX_ANGLE);
  waitForCompletion(TIMESTEP, true);
  //stop();

  //second 1m leg back
  Serial.println("driving 1m back...");
  drive(MAX_DISTANCE);
  waitForCompletion(TIMESTEP, false);
  //stop();

  Serial.println("sequence finished!");
  stop();
}

void loop() {

  //printWheelStats();
   delay(20);

}
