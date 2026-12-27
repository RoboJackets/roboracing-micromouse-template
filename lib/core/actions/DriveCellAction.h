#pragma once

#include "ControlAlgorithms.h"
#include "actions/Action.h"

struct DriveCellAction : Action {
  DriveCellAction(double maxVelocity, double maxAcceleration, int cells = 1);

  void run(Robot &robot) override;
  void end(Robot &robot) override;
  bool completed() const override;

 private:
  TrapezoidalProfile profile;
  PIDController distancePid;
  PIDController headingPid;
  MotorFeedforward feedforward;
  int cells = 1;
  double startDistance = 0;
  double targetYaw = 0;
  bool started = false;
  bool done = false;
};
