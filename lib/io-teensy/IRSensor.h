#pragma once
#include <Arduino.h>

struct IRSensor {
  int emitterPin = 33;
  int recieverPin = 41;
  int val;

  void init();
  void poll();
};
