#pragma once

#include "ControlAlgorithms.h"
#include "actions/Action.h"
#include "maze/Maze.h"

struct TurnAction : Action {
  TurnAction(Heading targetHeading, double maxVelocity, double maxAcceleration);

  void run(Robot &robot) override;
  void end(Robot &robot) override;
  bool completed() const override;

 private:
  Heading targetHeading;
  TrapezoidalProfile profile;
  PIDController yawPid;
  double targetYaw = 0;
  double settleStartedAt = 0;
  bool started = false;
  bool settling = false;
  bool done = false;
};
