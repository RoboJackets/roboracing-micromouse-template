#pragma once

#include <memory>
#include <vector>

#include "actions/Action.h"
#include "maze/Maze.h"

enum class DriveCommand { TurnLeft, TurnRight, TurnAround, Forward };

struct MotionLimits {
  double maxVelocity;
  double maxAcceleration;
  double maxTurnVelocity;
  double maxTurnAcceleration;
};

constexpr MotionLimits kSearchLimits{0.25, 0.6, 3.0, 8.0};
constexpr MotionLimits kSpeedLimits{0.55, 1.2, 5.0, 12.0};

std::vector<DriveCommand> routeToCommands(const std::vector<Cell> &route,
                                          Heading heading);

std::unique_ptr<Action> commandsToAction(const std::vector<DriveCommand> &commands,
                                         Heading heading,
                                         const MotionLimits &limits);

// Collapse clear stair-steps, then build one speed-run action list.
std::vector<Cell> collapseDiagonals(const Maze &maze, const std::vector<Cell> &route);
std::unique_ptr<Action> routeToSpeedAction(const Maze &maze,
                                           const std::vector<Cell> &route,
                                           Heading heading,
                                           const MotionLimits &limits);
