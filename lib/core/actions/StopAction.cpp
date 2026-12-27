#include "actions/StopAction.h"

#include "robot/Robot.h"

void StopAction::run(Robot &robot) {
  robot.io.setMotorPwm(0, 0);
  done = true;
}

void StopAction::end(Robot &robot) {
  robot.io.setMotorPwm(0, 0);
}

bool StopAction::completed() const {
  return done || canceled;
}
