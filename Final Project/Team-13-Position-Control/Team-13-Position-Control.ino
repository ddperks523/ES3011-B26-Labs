#include <args_write_target.h>
#include <smcop.h>
#include <simplesmartmotor.h>
#include <return_modes.h>
#include <pid_gains.h>
#include <control_modes.h>
#include <args_set_return_mode.h>
#include <smc_header.h>
#include <feedback.h>
#include <args_set_pid_gains.h>

#include <args_write_target.h>
#include <smcop.h>
#include <simplesmartmotor.h>
#include <return_modes.h>
#include <pid_gains.h>
#include <control_modes.h>
#include <args_set_return_mode.h>
#include <smc_header.h>
#include <feedback.h>
#include <args_set_pid_gains.h>

#include <Arduino.h>
#include <simplesmartmotor.h>
#include <Wire.h>

#define MAX_DISTANCE 1.0 //will never need to travel more than 1 meter
#define MAX_ANGLE 180 //will never need to turn more than 180 degrees

//vehicle proportions, in m
float wheelDiameter = (7.0)/100.0;
float trackWidth = (11.5)/100.0;
float carLength = (19.5)/100.0;

//define left motor + related parameters
SimpleSmartMotor wheelLeft(Wire,0x0B);
float KpL = 20.5;
float KiL = 1.0;
float KdL = 2.0;
float currLeft = 0.0; //current position of left wheel
float goalLeft = 0.0;

//define right motor + related parameters
SimpleSmartMotor wheelRight(Wire,0x0A);
float KpR = 20.5;
float KiR = 0.1;
float KdR = 1.0;
float currRight = 0.0; //current position of right wheel
float goalRight = 0.0;

float TOLERANCE = 20.0; //angle tolerance
unsigned long TIMESTEP = 10000; //timeout, in ms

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

//to drive along a linear path, count the amount of times you need to 
void drive(float distance){ //input of distance in meters
  float rotations = distance/(wheelDiameter * PI);
    Serial.println(rotations);
  //get current motor positions
  currLeft = wheelLeft.read_feedback();
  currRight = wheelRight.read_feedback(); 
  //move wheels
  goalLeft = currLeft + rotations*360.0;
  goalRight = currRight - rotations*360.0;
    Serial.print("Left Goal:"); Serial.println(goalLeft);
    Serial.print("Left Current:"); Serial.println(currLeft);
    Serial.print("Right Goal:"); Serial.println(goalRight);
    Serial.print("Right Current:"); Serial.println(currRight);
  wheelLeft.write_angle(goalLeft);
  wheelRight.write_angle(goalRight);
}

void turn(float angleTurn){
  float rotations = (trackWidth/wheelDiameter) * (angleTurn/360.0);
  //Serial.println(rotations);
  //get current motor positions
  currLeft = wheelLeft.read_feedback();
  currRight = wheelRight.read_feedback(); 
  //move wheels
  goalLeft = currLeft + rotations*360.0;
  goalRight = currRight + rotations*360.0;
  wheelLeft.write_angle(goalLeft);
  wheelRight.write_angle(goalRight);
}

void stop(){ //stop the  motors
  wheelLeft.home();
  wheelRight.home();
}

void waitForCompletion(unsigned long timestep){ //blocking timer to allow us allow motors to reach goal position
  unsigned long start = millis();
    while ((millis() - start) < timestep) {
      printWheelStats();
      if (checkReached()) {
        Serial.println("goal reached!");
        Serial.print("Left diff: "); Serial.print(goalLeft - presentLeft);
        Serial.print(" || Right diff: "); Serial.println(goalRight - presentRight);
        delay(200);
        return;
      }
      delay(20);
    }
    Serial.println("moving on... ");
}

bool checkReached(){
  return (fabs(wheelLeft.read_feedback() - goalLeft) < TOLERANCE && fabs(wheelRight.read_feedback() - goalRight) < TOLERANCE);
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
  waitForCompletion(TIMESTEP);
  stop();

  //180-degree turn
  Serial.println("turning 180 degrees...");
  turn(MAX_ANGLE);
  waitForCompletion(TIMESTEP);
  stop();

  //second 1m leg back
  Serial.println("driving 1m back...");
  drive(MAX_DISTANCE);
  waitForCompletion(TIMESTEP);
  stop();

  Serial.println("sequence finished!");
  stop();
}

void loop() {

  //printWheelStats();
  // delay(20);

}
