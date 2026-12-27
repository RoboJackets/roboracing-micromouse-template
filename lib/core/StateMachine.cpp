#include "StateMachine.h"

#include <Arduino.h>

#include <memory>
#include <vector>

#include "actions/DriveCellAction.h"
#include "actions/PulseMotorAction.h"
#include "actions/SenseWallsAction.h"
#include "actions/SequentialAction.h"
#include "actions/StopAction.h"
#include "actions/TurnAction.h"
#include "planner/CellSearch.h"
#include "planner/Commands.h"
#include "robot/Robot.h"

namespace {

constexpr double kHoldSeconds = 1.0;
constexpr double kPrintPeriod = 0.25;
constexpr double kBenchPwm = 0.3;
constexpr double kBenchPulseSeconds = 0.4;

}  // namespace

void StateMachine::init(Robot &robot) {
  Serial.begin(9600);
  robot.init();
  state = State::Idle;
  mode = Mode::Competition;
  current.reset();
  buttonWasDown = false;
  holdCycled = false;
}

void StateMachine::setMode(Mode nextMode) {
  mode = nextMode;
}

const char *StateMachine::modeName() const {
  switch (mode) {
    case Mode::Competition:
      return "Competition";
    case Mode::BenchSensors:
      return "BenchSensors";
    case Mode::BenchMotors:
      return "BenchMotors";
    case Mode::FieldStraight:
      return "FieldStraight";
    case Mode::FieldTurn:
      return "FieldTurn";
  }
  return "Competition";
}

void StateMachine::cycleMode() {
  switch (mode) {
    case Mode::Competition:
      mode = Mode::BenchSensors;
      break;
    case Mode::BenchSensors:
      mode = Mode::BenchMotors;
      break;
    case Mode::BenchMotors:
      mode = Mode::FieldStraight;
      break;
    case Mode::FieldStraight:
      mode = Mode::FieldTurn;
      break;
    case Mode::FieldTurn:
      mode = Mode::Competition;
      break;
  }
  Serial.println(modeName());
  // Cue is issued by the caller, which has the robot.
}

void StateMachine::abort(Robot &robot) {
  if (current) {
    current->cancel();
    current->end(robot);
    current.reset();
  }
  robot.io.setMotorPwm(0, 0);
  state = State::Idle;
  holdCycled = false;
}

void StateMachine::startExploreStep(Robot &robot) {
  std::vector<std::unique_ptr<Action>> actions;
  const Heading heading = robot.pose.heading;
  const Heading left = leftOf(heading);
  const Heading right = rightOf(heading);

  actions.push_back(std::make_unique<SenseWallsAction>());

  if (!robot.maze.isKnown(robot.pose.x, robot.pose.y, left)) {
    actions.push_back(std::make_unique<TurnAction>(
        left, kSearchLimits.maxTurnVelocity, kSearchLimits.maxTurnAcceleration));
    actions.push_back(std::make_unique<SenseWallsAction>(left));
  }

  if (!robot.maze.isKnown(robot.pose.x, robot.pose.y, right)) {
    actions.push_back(std::make_unique<TurnAction>(
        right, kSearchLimits.maxTurnVelocity, kSearchLimits.maxTurnAcceleration));
    actions.push_back(std::make_unique<SenseWallsAction>(right));
  }

  current = std::make_unique<SequentialAction>(std::move(actions));
}

void StateMachine::beginReturn(Robot &robot) {
  const std::vector<Cell> route =
      planFastRoute(robot.maze, Cell{robot.pose.x, robot.pose.y},
                    robot.pose.heading, true);
  if (route.empty()) {
    abort(robot);
    return;
  }
  state = State::ReturnToStart;
  const auto commands = routeToCommands(route, robot.pose.heading);
  current = commandsToAction(commands, robot.pose.heading, kSearchLimits);
}

void StateMachine::beginSpeedRun(Robot &robot) {
  speedRoute = planFastRoute(robot.maze, Cell{robot.pose.x, robot.pose.y},
                             robot.pose.heading, false);
  speedRoute = collapseDiagonals(robot.maze, speedRoute);
  speedIndex = 0;
  if (speedRoute.empty()) {
    abort(robot);
    return;
  }
  state = State::SpeedRun;
  robot.maze.sense(robot);
  startSpeedSegment(robot);
}

void StateMachine::startSpeedSegment(Robot &robot) {
  if (speedIndex + 1 >= speedRoute.size()) {
    robot.io.setMotorPwm(0, 0);
    robot.io.cue(4);
    state = State::Finished;
    current.reset();
    return;
  }

  std::vector<Cell> segment;
  segment.push_back(speedRoute[speedIndex]);
  const int dx = speedRoute[speedIndex + 1].x - speedRoute[speedIndex].x;
  const int dy = speedRoute[speedIndex + 1].y - speedRoute[speedIndex].y;
  segment.push_back(speedRoute[speedIndex + 1]);
  speedIndex += 1;
  if (dx == 0 || dy == 0) {
    while (speedIndex + 1 < speedRoute.size() &&
           speedRoute[speedIndex + 1].x - speedRoute[speedIndex].x == dx &&
           speedRoute[speedIndex + 1].y - speedRoute[speedIndex].y == dy) {
      segment.push_back(speedRoute[speedIndex + 1]);
      speedIndex += 1;
    }
  }
  current = routeToSpeedAction(robot.maze, segment, robot.pose.heading, kSpeedLimits);
}

bool StateMachine::speedRouteStillGood(Robot &robot) {
  const bool mismatch = robot.maze.senseDisagrees(robot);
  robot.maze.sense(robot);
  return !mismatch;
}

bool StateMachine::exploreShouldReturn(Robot &robot) {
  if (!reachedCenter) {
    return false;
  }
  const std::vector<Cell> route =
      planFastRoute(robot.maze, Cell{0, 0}, Heading::North, false);
  const int length = route.empty() ? 1000 : static_cast<int>(route.size());
  if (length < bestRouteLength) {
    bestRouteLength = length;
    stableRouteChecks = 0;
    return false;
  }

  bool bordersKnown = true;
  for (const Cell &cell : route) {
    for (int d = 0; d < 4; ++d) {
      const Heading direction = static_cast<Heading>(d);
      const Cell next = step(cell, direction);
      if (!inBounds(next)) {
        continue;
      }
      if (!robot.maze.isKnown(cell.x, cell.y, direction)) {
        bordersKnown = false;
      }
    }
  }
  if (bordersKnown) {
    stableRouteChecks += 1;
  }
  return bordersKnown && stableRouteChecks >= 1;
}

void StateMachine::startSelected(Robot &robot) {
  robot.pose = Pose{};
  robot.io.cue(2);
  robot.yawZero = robot.io.gyroYaw();
  robot.io.setMotorPwm(0, 0);
  lastPrintAt = robot.io.now();

  switch (mode) {
    case Mode::Competition:
      state = State::Explore;
      exploreSensing = true;
      reachedCenter = false;
      bestRouteLength = 1000;
      stableRouteChecks = 0;
      startExploreStep(robot);
      break;
    case Mode::BenchSensors:
      state = State::BenchSensors;
      current.reset();
      break;
    case Mode::BenchMotors: {
      state = State::BenchMotors;
      std::vector<std::unique_ptr<Action>> actions;
      actions.push_back(std::make_unique<PulseMotorAction>(true, kBenchPwm, kBenchPulseSeconds));
      actions.push_back(std::make_unique<StopAction>());
      actions.push_back(std::make_unique<PulseMotorAction>(false, kBenchPwm, kBenchPulseSeconds));
      actions.push_back(std::make_unique<StopAction>());
      current = std::make_unique<SequentialAction>(std::move(actions));
      break;
    }
    case Mode::FieldStraight:
      state = State::FieldStraight;
      current = std::make_unique<DriveCellAction>(kSearchLimits.maxVelocity,
                                                  kSearchLimits.maxAcceleration);
      break;
    case Mode::FieldTurn:
      state = State::FieldTurn;
      current = std::make_unique<TurnAction>(Heading::West, kSearchLimits.maxTurnVelocity,
                                             kSearchLimits.maxTurnAcceleration);
      break;
  }
}

void StateMachine::onActionFinished(Robot &robot) {
  switch (state) {
    case State::Explore: {
      if (!exploreSensing) {
        exploreSensing = true;
        startExploreStep(robot);
        return;
      }

      if (isCenter(Cell{robot.pose.x, robot.pose.y}) && !reachedCenter) {
        reachedCenter = true;
        robot.io.cue(3);
      }
      if (exploreShouldReturn(robot)) {
        beginReturn(robot);
        return;
      }

      Cell next{};
      const Pose pose = robot.pose;
      if (!nextExploreCell(robot.maze, pose, next)) {
        if (reachedCenter) {
          beginReturn(robot);
        } else {
          abort(robot);
        }
        return;
      }

      const std::vector<Cell> stepRoute{Cell{pose.x, pose.y}, next};
      const auto commands = routeToCommands(stepRoute, pose.heading);
      current = commandsToAction(commands, pose.heading, kSearchLimits);
      exploreSensing = false;
      break;
    }
    case State::ReturnToStart:
      robot.io.setMotorPwm(0, 0);
      state = State::WaitForSpeedRun;
      break;
    case State::SpeedRun:
      if (!speedRouteStillGood(robot)) {
        speedRoute = planFastRoute(robot.maze, Cell{robot.pose.x, robot.pose.y},
                                   robot.pose.heading, false);
        speedRoute = collapseDiagonals(robot.maze, speedRoute);
        speedIndex = 0;
        if (speedRoute.empty()) {
          abort(robot);
          return;
        }
      }
      if (isCenter(Cell{robot.pose.x, robot.pose.y})) {
        robot.io.setMotorPwm(0, 0);
        robot.io.cue(4);
        state = State::Finished;
        return;
      }
      startSpeedSegment(robot);
      break;
    case State::BenchMotors:
    case State::FieldStraight:
    case State::FieldTurn:
      robot.io.setMotorPwm(0, 0);
      state = State::Idle;
      break;
    default:
      break;
  }
}

void StateMachine::tick(Robot &robot) {
  robot.update();

  const bool pressed = robot.io.buttonPressed();
  const bool rising = pressed && !buttonWasDown;
  const bool falling = !pressed && buttonWasDown;
  const double now = robot.io.now();

  if (state == State::Idle) {
    if (rising) {
      pressStartedAt = now;
      holdCycled = false;
      holdCleared = false;
    }
    if (pressed && !holdCycled && now - pressStartedAt >= kHoldSeconds) {
      cycleMode();
      robot.io.cue(1);
      holdCycled = true;
    }
    if (pressed && !holdCleared && now - pressStartedAt >= 3.0) {
      robot.maze.reset();
      robot.io.cue(4);
      holdCleared = true;
    }
    if (falling && !holdCycled) {
      startSelected(robot);
    }
    buttonWasDown = pressed;
    return;
  }

  if (state == State::WaitForSpeedRun) {
    if (rising) {
      beginSpeedRun(robot);
    }
    buttonWasDown = pressed;
    if (state == State::SpeedRun && current) {
      current->run(robot);
    }
    return;
  }

  if (state == State::Finished) {
    if (rising) {
      abort(robot);
    }
    buttonWasDown = pressed;
    return;
  }

  if (rising) {
    buttonWasDown = pressed;
    abort(robot);
    return;
  }
  buttonWasDown = pressed;

  if (state == State::BenchSensors) {
    robot.io.setMotorPwm(0, 0);
    if (now - lastPrintAt >= kPrintPeriod) {
      lastPrintAt = now;
      const auto &ir = robot.io.irMeters();
      Serial.print(ir[0]);
      Serial.print(' ');
      Serial.print(ir[1]);
      Serial.print(' ');
      Serial.print(ir[2]);
      Serial.print(' ');
      Serial.print(ir[3]);
      Serial.print(' ');
      Serial.println(robot.io.gyroYaw());
    }
    return;
  }

  if (!current) {
    return;
  }

  current->run(robot);
  if (!current->completed()) {
    return;
  }

  current->end(robot);
  current.reset();
  onActionFinished(robot);
}
