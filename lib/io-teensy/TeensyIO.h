#pragma once
#include <array>

#include "MouseIO.h"
#include "DRV8833.h"
#include "Gyro.h"
#include "IRSensor.h"

struct TeensyIO : MouseIO {
  Gyro gyro{};
  IRSensor ir{};

  DRV8833Motor motor{2, 3, 1, 1};

  int _out1 = 23;
  int _out2 = 22;

  std::array<double, 4> sampledIr{};

  void init() override;

  void poll() override;

  void setMotorPwm(double left, double right) override;

  double leftMeters() const override { return 0.0; }
  double rightMeters() const override { return 0.0; }
  double gyroYaw() const override { return 0.0; }

  const std::array<double, 4> &irMeters() const override {
    return sampledIr;
  }

  bool buttonPressed() override;
  double now() override;

};
