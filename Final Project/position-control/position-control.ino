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

#define MAX_DISTANCE = 1.0 //will never need to travel more than 1 meter
#define MAX_TURN = 180 //will never need to turn more than 180 degrees

//vehicle proportions, in cm
float wheelDiameter = 7.0;
float trackWidth = 11.5;
float carLength = 19.5;

//pins and constants for motor
SimpleSmartMotor wheels(Wire,0x0A);
float Kp = 1.0;
float Ki = 1.0;
float Kd = 1.0;

int driveCount = 0;

void drive(float distance){
  driveCount ++;
}


void turn(float angleTurn){

}

void stop(){
  if currState = IDLE;
}

void setup() {
  Serial.begin(115200); //serial monitor initialize
  delay(500);
  Wire.begin();

  currState = IDLE;
  prevState = currState;

  delay(1000);

}

void loop() {
  if driveCount >=2{ //driveCount hits two only after the second 1-meter leg is complete
    exit(0);
  }

  Serial.println("Driving forward");
  drive(MAX_DISTANCE); //first 1m leg


  turn(MAX_ANGLE); // 180-deg turn

  Serial.println("Driving back to home");
  drive(MAX_DISTANCE); //second 1m leg



}
