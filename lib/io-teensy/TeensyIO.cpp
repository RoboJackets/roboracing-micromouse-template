#include "TeensyIO.h"

#include <Arduino.h>
#include <cstdarg>
#include <cstdio>

void TeensyIO::setMotorPwm(double left, double right) {

}

void TeensyIO::poll() {
  motor.drive(256);

  
  int out1 = analogRead(_out1);
  int out2 = analogRead(_out2);
  Serial.printf("O1: %d", out1);
  Serial.printf(" O2: %d", out2);
  Serial.println("");
  

  delay(100);

  // IR sensor code
  ir.poll();

  // Gyro Code
  if (gyro.update())
  {
    Serial.printf("Yaw: %.02f", gyro.ypr[0]);
    Serial.printf("Yaw: %.02f", gyro.ypr[1]);
    Serial.printf("Yaw: %.02f", gyro.ypr[2]);
  }
}

bool TeensyIO::buttonPressed() {
    return false;
}

double TeensyIO::now() {
  return 0.0;
}

void TeensyIO::init() {
  // Gyro code
  gyro.initializeGyro();

  Serial.begin(9600);

  // IR STUFF
  ir.init();

  // H Bridge
  motor.begin();
  pinMode(_out1, INPUT);
  pinMode(_out2, INPUT);
}