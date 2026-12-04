
#include <Arduino.h>

#include "StateMachine.h"
#include "robot/Robot.h"
#include "TeensyIO.h"

#include "Gyro.h"
#include "DRV8833.h"
#include "IRSensor.h"

TeensyIO mouseIO{};
Robot robot{mouseIO};
StateMachine mouse{};

Gyro gyro{};
DRV8833Motor motor(2, 3, 1, 1);
IRSensor ir{};

void setup() {
  Serial.begin(9600);

  motor.begin();

  /* Gyro code*/
  gyro.initializeGyro();
  

  /* IR STUFF*/
  ir.init();
  
}

void loop() {
  motor.drive(256);

  delay(100);

  /* IR sensor code*/
  ir.poll();


  /* Gyro Code*/
  if (gyro.update())
  {
    Serial.printf("Yaw: %.02f", gyro.ypr[0]);
    Serial.printf("Yaw: %.02f", gyro.ypr[1]);
    Serial.printf("Yaw: %.02f", gyro.ypr[2]);
  }

}
