#include <Arduino.h>
#include <args_set_pid_gains.h>
#include <args_set_return_mode.h>
#include <args_write_target.h>
#include <control_modes.h>
#include <feedback.h>
#include <pid_gains.h>
#include <return_modes.h>
#include <simplesmartmotor.h>
#include <smc_header.h>
#include <smcop.h>
#include <simplesmartmotor.h>
#include <Servo.h>
#include <Wire.h>

#define MAX_DISTANCE 1.0 //will never need to travel more than 1 meter
#define MAX_ANGLE 180 //will never need to turn more than 180 degrees
#define RPM 5 //will never go higher than 5 RPM

//vehicle proportions, in m
float wheelDiameter = (7.0)/100.0;
float trackWidth = (11.5)/100.0;
float carLength = (19.5)/100.0;

//pins and constants for motor
SimpleSmartMotor wheelLeft(Wire,0x0A);
SimpleSmartMotor wheelRight(Wire,0x0B);
float Kp = 1.0;
float Ki = 1.0;
float Kd = 1.0;
float currLeft = 0.0; //current velocity of left wheel
float currRight = 0.0; //current velocity of right wheel

//to drive along a linear path, count the amount of times you need to 
void drive(float distance){ //input of distance in meters
  initTime =  millis();
  while ((wheelDiameter*PI*RPM)*((millis()-initTime)/1000)) < distance{ //while the travelled distance is less than the desired distance
    wheelLeft.write_rpm(RPM);
    wheelLeft.write_rpm(RPM);
  }
  stop();
}

void turn(float angleTurn){
  initTime =  millis();
  while (360*RPM*((millis()-initTime)/1000)) < angleTurn{ //while the traveled turn angle is less than the desired turn angle
    wheelLeft.write_rpm(RPM);
    wheelLeft.write_rpm(-RPM);
  }
  stop();
}

void stop(){ //stop the  motors
  wheelLeft.write_rpm(0);
  wheelLeft.write_rpm(0);
}

void setup() {
  Serial.begin(115200); //serial monitor initialize
  while(!Serial);

  Wire.begin(); // Init master i2c device
  wheelLeft.begin(); 
  wheelRight.begin();
  wheelLeft.tune_vel_pid(Kp, Ki, Kd); //Set position controller gains
  wheelRight.tune_vel_pid(Kp, Ki, Kd); //Set position controller gains

  delay(2000);
}

void loop() {
  Serial.println("Driving forward");
  drive(MAX_DISTANCE); //first 1m leg
  stop();

  turn(MAX_ANGLE); // 180-deg turn
  stop();

  Serial.println("Driving back to home");
  drive(MAX_DISTANCE); //second 1m leg
  stop();

  exit(0);
}
