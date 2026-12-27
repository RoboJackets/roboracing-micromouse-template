#include "actions/TurnAction.h"

#include <algorithm>
#include <cmath>

#include "robot/Robot.h"

namespace {

constexpr double kYawKp = 1.6;
constexpr double kYawKi = 0.0;
constexpr double kYawKd = 0.04;
constexpr double kYawTolerance = 0.03;

double clampUnit(double value) {
  return std::clamp(value, -1.0, 1.0);
}

}  // namespace

TurnAction::TurnAction(Heading targetHeading, double maxVelocity, double maxAcceleration)
    : targetHeading(targetHeading),
      profile(maxVelocity, maxAcceleration),
      yawPid(kYawKp, kYawKi, kYawKd) {
  yawPid.setOutputLimits(-1.0, 1.0);
}

void TurnAction::run(Robot &robot) {
  if (canceled) {
    robot.io.setMotorPwm(0, 0);
    return;
  }

  if (!started) {
    started = true;
    const double currentYaw = robot.io.gyroYaw();
    const double desired = robot.yawZero + headingYaw(targetHeading);
    targetYaw = currentYaw + wrapAngle(desired - currentYaw);
    profile.start(currentYaw, targetYaw);
    yawPid.reset();
  }

  const Setpoint setpoint = profile.calculate(robot.getDt());
  const double error = wrapAngle(setpoint.position - robot.io.gyroYaw());
  const double turn = yawPid.calculate(error, robot.getDt());

  const double yawError = std::abs(wrapAngle(targetYaw - robot.io.gyroYaw()));
  if (profile.isFinished() && yawError < kYawTolerance) {
    robot.io.setMotorPwm(0, 0);
    robot.pose.heading = targetHeading;
    done = true;
    return;
  }

  // Profile finished but yaw has not settled. Keep correcting, then accept
  // the heading so a stuck gyro cannot hang the turn.
  if (profile.isFinished()) {
    if (!settling) {
      settling = true;
      settleStartedAt = robot.io.now();
    }
    if (robot.io.now() - settleStartedAt >= 0.4) {
      robot.io.setMotorPwm(0, 0);
      robot.pose.heading = targetHeading;
      done = true;
      return;
    }
    const double settle = yawPid.calculate(wrapAngle(targetYaw - robot.io.gyroYaw()),
                                           robot.getDt());
    robot.io.setMotorPwm(clampUnit(-settle), clampUnit(settle));
    return;
  }

  // Positive yaw is counterclockwise: left wheel back, right wheel forward.
  robot.io.setMotorPwm(clampUnit(-turn), clampUnit(turn));
}

void TurnAction::end(Robot &robot) {
  robot.io.setMotorPwm(0, 0);
}

bool TurnAction::completed() const {
  return done || canceled;
}
