#pragma once
#include <array>
#include <memory>

#include <Encoder.h>

#include "DRV8833.h"
#include "IRSensor.h"
#include "MPU6050Gyro.h"
#include "MouseIO.h"
#include "Pins.h"

struct TeensyIO : MouseIO {
  // 0 front left, 1 front right, 2 back left, 3 back right.
  std::array<IRSensor, 4> sensors{IRSensor{EMIT_1, RECV_1, IR_A, IR_B},
                                IRSensor{EMIT_2, RECV_2, IR_A, IR_B},
                                IRSensor{EMIT_3, RECV_3, IR_A, IR_B},
                                IRSensor{EMIT_4, RECV_4, IR_A, IR_B}};

  MPU6050Gyro gyro;
  double sampledYaw = 0;
  uint32_t lastMicros = 0;
  uint64_t microsAccum = 0;

  std::array<double, 4> sampledIr{0, 0, 0, 0};

  DRV8833Motor mLeft = DRV8833Motor(AIN1, AIN2, STBY);
  DRV8833Motor mRight = DRV8833Motor(BIN1, BIN2, STBY);

  std::unique_ptr<Encoder> leftEncoder;
  std::unique_ptr<Encoder> rightEncoder;

  void init() override;

  void poll() override;

  void setMotorPwm(double left, double right) override;

  double leftMeters() const override;
  double rightMeters() const override;
  double gyroYaw() const override { return sampledYaw; }

  const std::array<double, 4> &irMeters() const override { return sampledIr; }

  bool buttonPressed() override;
  double now() override;
  void cue(int pattern) override;
};
