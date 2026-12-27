#include "actions/SenseWallsAction.h"

#include "robot/Robot.h"

SenseWallsAction::SenseWallsAction(Heading wallDirection)
    : frontOnly(true), wallDirection(wallDirection) {}

void SenseWallsAction::run(Robot &robot) {
  if (frontOnly) {
    robot.maze.senseFrontAs(robot, wallDirection);
  } else {
    robot.maze.sense(robot);
  }
  done = true;
}

bool SenseWallsAction::completed() const {
  return done || canceled;
}
