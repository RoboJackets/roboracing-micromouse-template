#pragma once
#include <array>

#include "MouseIO.h"
#include "maze/Maze.h"

struct Robot {
  MouseIO &io;
  Maze maze;
  Pose pose;
  double yawZero = 0;

  double lastNow = 0;
  double cachedDt = 0;

  explicit Robot(MouseIO &io) : io(io) {}

  void init();
  void update();

  double getDt() const { return cachedDt; }
};
