#pragma once

#include "actions/Action.h"
#include "maze/Maze.h"

struct SenseWallsAction : Action {
  SenseWallsAction() = default;
  explicit SenseWallsAction(Heading wallDirection);

  void run(Robot &robot) override;
  bool completed() const override;

 private:
  bool frontOnly = false;
  Heading wallDirection = Heading::North;
  bool done = false;
};
