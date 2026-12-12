#include <Arduino.h>
#include <simplesmartmotor.h>
#include <Wire.h>

#define MAX_DISTANCE 1.0 //will never need to travel more than 1 meter
#define MAX_ANGLE 250.0 //will never need to turn more than 180 degrees
#define TOLERANCE 15.0 //linear drive tolerance
#define ANG_TOLERANCE 8.0 //angle tolerance
#define D 0.07 // wheel diameter in m
#define W 0.115 //track width
#define L 0.195 //length of vehicle
unsigned long TIMESTEP = 8000.0; //timeout, in ms; mostly a failsafe, with good tuning this should never be hit

//define left motor + related parameters
SimpleSmartMotor wheelLeft(Wire,0x0B);
float KpL = 0.5;
float KiL = 0.1;
float KdL = 2.5;
float currLeft = 0.0; //current position of left wheel
float goalLeft = 0.0;

//define right motor + related parameters
SimpleSmartMotor wheelRight(Wire,0x0A);
float KpR = 0.5;
float KiR = 0.1;
float KdR = 2.5;
float currRight = 0.0; //current position of right wheel
float goalRight = 0.0;

//signage for offset
float leftSign;
float rightSign;

//to drive along a linear path, count the amount of times you need to 
void drive(float distance){ //input of distance in meters
  float rotations = distance/(D*PI);
  //get current motor positions
  currLeft = wheelLeft.read_feedback();
  currRight = wheelRight.read_feedback();  
  
  //move wheels
  goalLeft = currLeft + rotations*360.0;
  goalRight = currRight - rotations*360.0; 

  //offset signage calc
  leftSign = goalLeft/abs(goalLeft);
  rightSign = goalRight/abs(goalRight);

  //offset calc
  goalLeft += (leftSign * 15.0);
  goalRight += (rightSign * 15.0);

  wheelLeft.write_angle(goalLeft);
  wheelRight.write_angle(goalRight);
}

void turn(float angleTurn){
  float rotations = (W/D)*(angleTurn/360.0);
  //get current motor positions
  currLeft = wheelLeft.read_feedback();
  currRight = wheelRight.read_feedback();
   
  //move wheels
  goalLeft = currLeft + rotations*360.0 + 15;
  goalRight = currRight + rotations*360.0 - 15; //compensating for observed constant 15.0 position offset

  //offset signage calc
  leftSign = goalLeft/abs(goalLeft);
  rightSign = goalRight/abs(goalRight);
  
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
  wheelLeft.tune_pos_pid(KpL, KiL, KdL); //Set position controller gains
  
  wheelRight.begin(); 
  wheelRight.tune_pos_pid(KpR, KiR, KdR); //Set position controller gains

  delay(7000);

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
