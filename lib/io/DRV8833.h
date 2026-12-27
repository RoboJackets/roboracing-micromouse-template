#pragma once
#include <Arduino.h>

class DRV8833Motor {
public:
    DRV8833Motor(int in1Pin, int in2Pin, int stbyPin);

    void begin();
    void drive(int speed);
    void drive(int speed, uint32_t durationMs);
    void brake();

private:
    int _in1;
    int _in2;
    int _stby;

    void setStandbyHigh_();
};