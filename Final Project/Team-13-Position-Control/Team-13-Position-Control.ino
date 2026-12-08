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
float KpL = 5.5;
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

float tolerance = 100.0;

//to drive along a linear path, count the amount of times you need to 
void drive(float distance){ //input of distance in meters
  float rotations = distance/(wheelDiameter * PI);
  //get current motor positions
  currLeft = wheelLeft.read_feedback();
  currRight = wheelRight.read_feedback(); 
  //move wheels
  goalLeft = currLeft + rotations*360.0;
  goalRight = currRight - rotations*360.0;
  wheelLeft.write_angle(goalLeft);
  wheelRight.write_angle(goalRight);
}

void turn(float angleTurn){
  float rotations = (trackWidth/wheelDiameter) * (angleTurn/360.0);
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

bool checkReached(){
  return (abs(wheelLeft.read_feedback() - goalLeft) < tolerance && abs(wheelRight.read_feedback() - goalRight) < tolerance);
}

void printWheelStats(){
  Serial.print("Left Goal: ");
  Serial.print(goalLeft);
  Serial.print(" | Left Current: ");
  Serial.println(wheelLeft.read_feedback());

  Serial.print("Right Goal: ");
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

  delay(3000);

  //first 1m leg
  Serial.println("Step 1: Driving 1.0m forward...");
  drive(MAX_DISTANCE);
  executeStepAndWait();

  //180-degree turn
  Serial.println("Step 2: Turning 180 degrees...");
  turn(MAX_ANGLE);
  executeStepAndWait();

  //second 1m leg back
  Serial.println("Step 3: Driving 1.0m back...");
  drive(MAX_DISTANCE);
  executeStepAndWait();

  Serial.println("Sequence finished.");
}

void loop() {

  printWheelStats();
  delay(20);
}
