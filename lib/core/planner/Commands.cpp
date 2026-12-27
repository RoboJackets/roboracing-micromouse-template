#include "planner/Commands.h"

#include "actions/DriveCellAction.h"
#include "actions/DriveDiagonalAction.h"
#include "actions/SequentialAction.h"
#include "actions/StopAction.h"
#include "actions/TurnAction.h"

namespace {

Heading headingBetween(Cell from, Cell to) {
  if (to.y == from.y + 1 && to.x == from.x) {
    return Heading::North;
  }
  if (to.x == from.x + 1 && to.y == from.y) {
    return Heading::East;
  }
  if (to.y == from.y - 1 && to.x == from.x) {
    return Heading::South;
  }
  return Heading::West;
}

Heading apply(Heading heading, DriveCommand command) {
  switch (command) {
    case DriveCommand::TurnLeft:
      return leftOf(heading);
    case DriveCommand::TurnRight:
      return rightOf(heading);
    case DriveCommand::TurnAround:
      return opposite(heading);
    case DriveCommand::Forward:
      return heading;
  }
  return heading;
}

}  // namespace

std::vector<DriveCommand> routeToCommands(const std::vector<Cell> &route,
                                          Heading heading) {
  std::vector<DriveCommand> commands;
  for (size_t i = 1; i < route.size(); ++i) {
    const Heading needed = headingBetween(route[i - 1], route[i]);
    const int delta =
        (static_cast<int>(needed) - static_cast<int>(heading) + 4) % 4;
    if (delta == 1) {
      commands.push_back(DriveCommand::TurnRight);
    } else if (delta == 2) {
      commands.push_back(DriveCommand::TurnAround);
    } else if (delta == 3) {
      commands.push_back(DriveCommand::TurnLeft);
    }
    commands.push_back(DriveCommand::Forward);
    heading = needed;
  }
  return commands;
}

std::unique_ptr<Action> commandsToAction(const std::vector<DriveCommand> &commands,
                                         Heading heading,
                                         const MotionLimits &limits) {
  std::vector<std::unique_ptr<Action>> actions;
  for (DriveCommand command : commands) {
    heading = apply(heading, command);
    if (command == DriveCommand::Forward) {
      actions.push_back(std::make_unique<DriveCellAction>(limits.maxVelocity,
                                                          limits.maxAcceleration));
    } else {
      actions.push_back(std::make_unique<TurnAction>(
          heading, limits.maxTurnVelocity, limits.maxTurnAcceleration));
    }
  }
  actions.push_back(std::make_unique<StopAction>());
  return std::make_unique<SequentialAction>(std::move(actions));
}

namespace {

bool cornerOpen(const Maze &maze, Cell from, int dx, int dy) {
  const Heading eastWest = dx > 0 ? Heading::East : Heading::West;
  const Heading northSouth = dy > 0 ? Heading::North : Heading::South;
  const Cell sideX{from.x + dx, from.y};
  const Cell sideY{from.x, from.y + dy};
  return maze.knownOpen(from.x, from.y, eastWest) &&
         maze.knownOpen(sideX.x, sideX.y, northSouth) &&
         maze.knownOpen(from.x, from.y, northSouth) &&
         maze.knownOpen(sideY.x, sideY.y, eastWest);
}

Heading exitHeading(Cell from, Cell to) {
  if (to.x != from.x && to.y != from.y) {
    return to.y > from.y ? Heading::North : Heading::South;
  }
  return headingBetween(from, to);
}

}  // namespace

std::vector<Cell> collapseDiagonals(const Maze &maze, const std::vector<Cell> &route) {
  std::vector<Cell> collapsed;
  if (route.empty()) {
    return collapsed;
  }
  collapsed.push_back(route.front());
  size_t i = 0;
  while (i + 1 < route.size()) {
    if (i + 2 < route.size()) {
      const int dx = route[i + 2].x - route[i].x;
      const int dy = route[i + 2].y - route[i].y;
      const bool stair = (dx == 1 || dx == -1) && (dy == 1 || dy == -1) &&
                         route[i + 1].x != route[i + 2].x &&
                         route[i + 1].y != route[i + 2].y;
      if (stair && cornerOpen(maze, route[i], dx, dy)) {
        collapsed.push_back(route[i + 2]);
        i += 2;
        continue;
      }
    }
    collapsed.push_back(route[i + 1]);
    i += 1;
  }
  return collapsed;
}

std::unique_ptr<Action> routeToSpeedAction(const Maze &maze,
                                           const std::vector<Cell> &route,
                                           Heading heading,
                                           const MotionLimits &limits) {
  const std::vector<Cell> path = collapseDiagonals(maze, route);
  std::vector<std::unique_ptr<Action>> actions;
  size_t i = 1;
  while (i < path.size()) {
    const int dx = path[i].x - path[i - 1].x;
    const int dy = path[i].y - path[i - 1].y;
    if (dx != 0 && dy != 0) {
      const Heading exit = (i + 1 < path.size()) ? exitHeading(path[i], path[i + 1])
                                                 : exitHeading(path[i - 1], path[i]);
      actions.push_back(std::make_unique<DriveDiagonalAction>(
          dx, dy, exit, limits.maxVelocity, limits.maxAcceleration));
      heading = exit;
      i += 1;
      continue;
    }

    const Heading needed = headingBetween(path[i - 1], path[i]);
    const int delta =
        (static_cast<int>(needed) - static_cast<int>(heading) + 4) % 4;
    if (delta == 1) {
      heading = rightOf(heading);
      actions.push_back(std::make_unique<TurnAction>(
          heading, limits.maxTurnVelocity, limits.maxTurnAcceleration));
    } else if (delta == 2) {
      heading = opposite(heading);
      actions.push_back(std::make_unique<TurnAction>(
          heading, limits.maxTurnVelocity, limits.maxTurnAcceleration));
    } else if (delta == 3) {
      heading = leftOf(heading);
      actions.push_back(std::make_unique<TurnAction>(
          heading, limits.maxTurnVelocity, limits.maxTurnAcceleration));
    }

    int cells = 1;
    while (i + cells < path.size() &&
           path[i + cells].x - path[i + cells - 1].x == dx &&
           path[i + cells].y - path[i + cells - 1].y == dy) {
      cells += 1;
    }
    actions.push_back(std::make_unique<DriveCellAction>(
        limits.maxVelocity, limits.maxAcceleration, cells));
    i += static_cast<size_t>(cells);
  }
  actions.push_back(std::make_unique<StopAction>());
  return std::make_unique<SequentialAction>(std::move(actions));
}
