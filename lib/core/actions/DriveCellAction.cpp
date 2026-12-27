#include "actions/DriveCellAction.h"

#include <algorithm>

#include "maze/Maze.h"
#include "robot/Robot.h"

namespace {

constexpr double kDistanceKp = 4.0;
constexpr double kDistanceKi = 0.2;
constexpr double kDistanceKd = 0.05;
constexpr double kHeadingKp = 1.8;
constexpr double kHeadingKi = 0.0;
constexpr double kHeadingKd = 0.05;
constexpr double kFeedKS = 0.06;
constexpr double kFeedKV = 1.4;
constexpr double kFeedKA = 0.15;

double clampUnit(double value) {
  return std::clamp(value, -1.0, 1.0);
}

double wheelDistance(const Robot &robot) {
  return 0.5 * (robot.io.leftMeters() + robot.io.rightMeters());
}

}  // namespace

DriveCellAction::DriveCellAction(double maxVelocity, double maxAcceleration, int cells)
    : profile(maxVelocity, maxAcceleration),
      distancePid(kDistanceKp, kDistanceKi, kDistanceKd),
      headingPid(kHeadingKp, kHeadingKi, kHeadingKd),
      feedforward(kFeedKS, kFeedKV, kFeedKA),
      cells(cells < 1 ? 1 : cells) {
  distancePid.setOutputLimits(-1.0, 1.0);
  headingPid.setOutputLimits(-0.4, 0.4);
}

void DriveCellAction::run(Robot &robot) {
  if (canceled) {
    robot.io.setMotorPwm(0, 0);
    return;
  }

  if (!started) {
    started = true;
    startDistance = wheelDistance(robot);
    targetYaw = robot.yawZero + headingYaw(robot.pose.heading);
    profile.start(0, kCellSize * cells);
    distancePid.reset();
    headingPid.reset();
  }

  const double traveled = wheelDistance(robot) - startDistance;
  const Setpoint setpoint = profile.calculate(robot.getDt());
  const double forward =
      feedforward.calculate(setpoint) +
      distancePid.calculate(setpoint.position - traveled, robot.getDt());
  const double turn = headingPid.calculate(
      wrapAngle(targetYaw - robot.io.gyroYaw()), robot.getDt());

  if (traveled >= kCellSize * cells) {
    robot.io.setMotorPwm(0, 0);
    for (int i = 0; i < cells; ++i) {
      const Cell next = step(Cell{robot.pose.x, robot.pose.y}, robot.pose.heading);
      if (inBounds(next)) {
        robot.pose.x = next.x;
        robot.pose.y = next.y;
      }
    }
    done = true;
    return;
  }

  // The profile ends at rest. The distance PID keeps closing the remaining
  // gap so the cell finishes on the encoders rather than on elapsed time.
  robot.io.setMotorPwm(clampUnit(forward - turn), clampUnit(forward + turn));
}

void DriveCellAction::end(Robot &robot) {
  robot.io.setMotorPwm(0, 0);
}

bool DriveCellAction::completed() const {
  return done || canceled;
}
