#include "actions/DriveDiagonalAction.h"

#include <algorithm>
#include <cmath>

#include "robot/Robot.h"

namespace {

constexpr double kDistanceKp = 4.0;
constexpr double kDistanceKi = 0.2;
constexpr double kDistanceKd = 0.05;
constexpr double kHeadingKp = 1.8;
constexpr double kHeadingKd = 0.05;
constexpr double kFeedKS = 0.06;
constexpr double kFeedKV = 1.4;
constexpr double kFeedKA = 0.15;
constexpr double kPi = 3.14159265358979323846;

double clampUnit(double value) {
  return std::clamp(value, -1.0, 1.0);
}

double wheelDistance(const Robot &robot) {
  return 0.5 * (robot.io.leftMeters() + robot.io.rightMeters());
}

double diagonalYaw(int dx, int dy) {
  // North is 0, west is positive, matching headingYaw.
  if (dx > 0 && dy > 0) {
    return -kPi / 4;
  }
  if (dx < 0 && dy > 0) {
    return kPi / 4;
  }
  if (dx < 0 && dy < 0) {
    return 3 * kPi / 4;
  }
  return -3 * kPi / 4;
}

}  // namespace

DriveDiagonalAction::DriveDiagonalAction(int dx, int dy, Heading exitHeading,
                                         double maxVelocity, double maxAcceleration)
    : dx(dx),
      dy(dy),
      exitHeading(exitHeading),
      profile(maxVelocity, maxAcceleration),
      distancePid(kDistanceKp, kDistanceKi, kDistanceKd),
      headingPid(kHeadingKp, 0.0, kHeadingKd),
      feedforward(kFeedKS, kFeedKV, kFeedKA) {
  distancePid.setOutputLimits(-1.0, 1.0);
  headingPid.setOutputLimits(-0.4, 0.4);
}

void DriveDiagonalAction::run(Robot &robot) {
  if (canceled) {
    robot.io.setMotorPwm(0, 0);
    return;
  }

  const double goal = kCellSize * std::sqrt(2.0);
  if (!started) {
    started = true;
    targetYaw = robot.yawZero + diagonalYaw(dx, dy);
    headingPid.reset();
  }

  if (!aligned) {
    const double error = wrapAngle(targetYaw - robot.io.gyroYaw());
    const double turn = headingPid.calculate(error, robot.getDt());
    if (std::abs(error) < 0.05) {
      aligned = true;
      startDistance = wheelDistance(robot);
      profile.start(0, goal);
      distancePid.reset();
      robot.io.setMotorPwm(0, 0);
      return;
    }
    robot.io.setMotorPwm(clampUnit(-turn), clampUnit(turn));
    return;
  }

  const double traveled = wheelDistance(robot) - startDistance;
  const Setpoint setpoint = profile.calculate(robot.getDt());
  const double forward =
      feedforward.calculate(setpoint) +
      distancePid.calculate(setpoint.position - traveled, robot.getDt());
  const double turn = headingPid.calculate(wrapAngle(targetYaw - robot.io.gyroYaw()),
                                           robot.getDt());

  if (traveled >= goal) {
    robot.io.setMotorPwm(0, 0);
    robot.pose.x += dx;
    robot.pose.y += dy;
    robot.pose.heading = exitHeading;
    done = true;
    return;
  }

  robot.io.setMotorPwm(clampUnit(forward - turn), clampUnit(forward + turn));
}

void DriveDiagonalAction::end(Robot &robot) {
  robot.io.setMotorPwm(0, 0);
}

bool DriveDiagonalAction::completed() const {
  return done || canceled;
}
