#include "actions/PulseMotorAction.h"

#include "robot/Robot.h"

PulseMotorAction::PulseMotorAction(bool leftMotor, double pwm, double durationSeconds)
    : leftMotor(leftMotor), pwm(pwm), durationSeconds(durationSeconds) {}

void PulseMotorAction::run(Robot &robot) {
  if (canceled) {
    robot.io.setMotorPwm(0, 0);
    return;
  }

  if (!started) {
    started = true;
    startedAt = robot.io.now();
  }

  if (robot.io.now() - startedAt >= durationSeconds) {
    robot.io.setMotorPwm(0, 0);
    done = true;
    return;
  }

  if (leftMotor) {
    robot.io.setMotorPwm(pwm, 0);
  } else {
    robot.io.setMotorPwm(0, pwm);
  }
}

void PulseMotorAction::end(Robot &robot) {
  robot.io.setMotorPwm(0, 0);
}

bool PulseMotorAction::completed() const {
  return done || canceled;
}
