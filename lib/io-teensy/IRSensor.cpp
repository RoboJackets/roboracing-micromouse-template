#include "IRSensor.h"

void IRSensor::init() {
  pinMode(emitterPin, OUTPUT);
  pinMode(recieverPin, INPUT);
}

void IRSensor::poll() {
  digitalWrite(emitterPin, HIGH);
  delayMicroseconds(300);

  val = analogRead(recieverPin);
  Serial.println(val);

  digitalWrite(emitterPin, HIGH);
  delay(200);
}
