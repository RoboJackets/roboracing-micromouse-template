#pragma once

#include "ControlAlgorithms.h"
#include "actions/Action.h"
#include "maze/Maze.h"

struct DriveDiagonalAction : Action {
  DriveDiagonalAction(int dx, int dy, Heading exitHeading, double maxVelocity,
                      double maxAcceleration);

  void run(Robot &robot) override;
  void end(Robot &robot) override;
  bool completed() const override;

 private:
  int dx;
  int dy;
  Heading exitHeading;
  TrapezoidalProfile profile;
  PIDController distancePid;
  PIDController headingPid;
  MotorFeedforward feedforward;
  double startDistance = 0;
  double targetYaw = 0;
  bool started = false;
  bool aligned = false;
  bool done = false;
};
