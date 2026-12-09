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

float TOLERANCE = 50.0; //angle tolerance
unsigned long TIMESTEP = 10000; //timeout, in ms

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

void waitForCompletion(unsigned long timestep){ //blocking timer to allow us allow motors to reach goal position
  unsigned long start = millis();
    while ((millis() - start) < timestep) {
      //printWheelStats();
      if (checkReached()) {
        Serial.println("goal reached!");
        delay(200);
        return;
      }
      delay(20);
    }
    Serial.println("moving on... ");
}

bool checkReached(){
  return (abs(wheelLeft.read_feedback() - goalLeft) < TOLERANCE && abs(wheelRight.read_feedback() - goalRight) < TOLERANCE);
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

  delay(3000);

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
  printWheelStats();
  delay(20);
}
