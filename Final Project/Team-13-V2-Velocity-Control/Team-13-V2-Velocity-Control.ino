#include <Arduino.h>
#include <simplesmartmotor.h>
#include <Wire.h>

#define MAX_DISTANCE 1.0 //will never need to travel more than 1 meter
#define MAX_ANGLE 180 //will never need to turn more than 180 degrees
#define RPM 30.0 //maximum wheel speed in RPM
#define D 0.07 // wheel diameter in m
#define W 0.115 //track width
#define L 0.195 //length of vehicle

//define left motor + related parameters
SimpleSmartMotor wheelLeft(Wire,0x0B);
float currLeft = 0.0; //current velocity of left wheel
float goalLeft = 0.0; //goal velocity of left wheel
float KpL = 10.0;
float KiL = 45.0;
float KdL = 0.0;

//define right motor + related parameters
SimpleSmartMotor wheelRight(Wire,0x0A);
float currRight = 0.0; //current velocity of right wheel
float goalRight = 0.0; //goal velocity of right wheel
float KpR = 10.0;
float KiR = 45.0;
float KdR = 0.0;

unsigned long initTime = 0;

//to drive along a linear path, count the amount of times you need to 
void drive(float distance){
  initTime =  millis();
  while (((D*PI*(RPM/60.0))*((millis()-initTime)/1000.0)) < distance) { //while the travelled distance is less than the desired distance
    wheelLeft.write_rpm(RPM);
    wheelRight.write_rpm(RPM);
  }
  stop();
}

void turn(float angleTurn){
  initTime =  millis();
  while (((((RPM/60.0)*D)/W)*((millis()-initTime)/1000)) < angleTurn) { //while the traveled turn angle is less than the desired turn angle
    wheelLeft.write_rpm(RPM);
    wheelLeft.write_rpm(-RPM);
  }
  stop();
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
