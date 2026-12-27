#pragma once

#include "actions/Action.h"

struct PulseMotorAction : Action {
  PulseMotorAction(bool leftMotor, double pwm, double durationSeconds);

  void run(Robot &robot) override;
  void end(Robot &robot) override;
  bool completed() const override;

 private:
  bool leftMotor;
  double pwm;
  double durationSeconds;
  double startedAt = 0;
  bool started = false;
  bool done = false;
};
