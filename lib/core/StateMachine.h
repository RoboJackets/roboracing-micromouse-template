#pragma once

#include <memory>
#include <vector>

#include "actions/Action.h"
#include "maze/Maze.h"
#include "robot/Robot.h"

enum class State {
  Idle,
  Explore,
  ReturnToStart,
  WaitForSpeedRun,
  SpeedRun,
  Finished,
  BenchSensors,
  BenchMotors,
  FieldStraight,
  FieldTurn
};

enum class Mode {
  Competition,
  BenchSensors,
  BenchMotors,
  FieldStraight,
  FieldTurn
};

struct StateMachine {
  State state = State::Idle;
  Mode mode = Mode::Competition;
  std::unique_ptr<Action> current;

  void init(Robot &robot);
  void tick(Robot &robot);
  void setMode(Mode nextMode);

 private:
  bool buttonWasDown = false;
  bool holdCycled = false;
  bool holdCleared = false;
  bool exploreSensing = true;
  bool reachedCenter = false;
  int bestRouteLength = 1000;
  int stableRouteChecks = 0;
  double pressStartedAt = 0;
  double lastPrintAt = 0;
  std::vector<Cell> speedRoute;
  size_t speedIndex = 0;

  void startSelected(Robot &robot);
  void startExploreStep(Robot &robot);
  void beginReturn(Robot &robot);
  void beginSpeedRun(Robot &robot);
  void startSpeedSegment(Robot &robot);
  bool speedRouteStillGood(Robot &robot);
  bool exploreShouldReturn(Robot &robot);
  void onActionFinished(Robot &robot);
  void abort(Robot &robot);
  void cycleMode();
  const char *modeName() const;
};
