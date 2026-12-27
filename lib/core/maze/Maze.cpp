#include "maze/Maze.h"

#include <Arduino.h>
#include <EEPROM.h>

#include <cmath>

#include "robot/Robot.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

uint8_t bitFor(Heading direction) {
  return static_cast<uint8_t>(1u << static_cast<uint8_t>(direction));
}

}  // namespace

Heading leftOf(Heading heading) {
  return static_cast<Heading>((static_cast<uint8_t>(heading) + 3) % 4);
}

Heading rightOf(Heading heading) {
  return static_cast<Heading>((static_cast<uint8_t>(heading) + 1) % 4);
}

Heading opposite(Heading heading) {
  return static_cast<Heading>((static_cast<uint8_t>(heading) + 2) % 4);
}

Cell step(Cell cell, Heading heading) {
  switch (heading) {
    case Heading::North:
      return Cell{cell.x, cell.y + 1};
    case Heading::East:
      return Cell{cell.x + 1, cell.y};
    case Heading::South:
      return Cell{cell.x, cell.y - 1};
    case Heading::West:
      return Cell{cell.x - 1, cell.y};
  }
  return cell;
}

bool inBounds(Cell cell) {
  return cell.x >= 0 && cell.x < kMazeSize && cell.y >= 0 && cell.y < kMazeSize;
}

bool isCenter(Cell cell) {
  const bool xCenter = cell.x == kMazeSize / 2 - 1 || cell.x == kMazeSize / 2;
  const bool yCenter = cell.y == kMazeSize / 2 - 1 || cell.y == kMazeSize / 2;
  return xCenter && yCenter;
}

int turnCount(Heading from, Heading to) {
  const int delta = (static_cast<int>(to) - static_cast<int>(from) + 4) % 4;
  if (delta == 0) {
    return 0;
  }
  if (delta == 2) {
    return 2;
  }
  return 1;
}

double headingYaw(Heading heading) {
  switch (heading) {
    case Heading::North:
      return 0;
    case Heading::West:
      return kPi / 2;
    case Heading::South:
      return kPi;
    case Heading::East:
      return -kPi / 2;
  }
  return 0;
}

double wrapAngle(double radians) {
  while (radians > kPi) {
    radians -= 2 * kPi;
  }
  while (radians < -kPi) {
    radians += 2 * kPi;
  }
  return radians;
}

namespace {

constexpr int kMazeMarkerAddress = 32;
constexpr int kMazeWallAddress = 33;
constexpr int kMazeKnownAddress = kMazeWallAddress + kMazeSize * kMazeSize;
constexpr uint8_t kMazeMarker = 0x5A;

}  // namespace

void Maze::save() const {
  EEPROM.write(kMazeMarkerAddress, kMazeMarker);
  int address = kMazeWallAddress;
  for (int x = 0; x < kMazeSize; ++x) {
    for (int y = 0; y < kMazeSize; ++y) {
      EEPROM.write(address++, walls_[x][y]);
    }
  }
  address = kMazeKnownAddress;
  for (int x = 0; x < kMazeSize; ++x) {
    for (int y = 0; y < kMazeSize; ++y) {
      EEPROM.write(address++, known_[x][y]);
    }
  }
}

bool Maze::load() {
  if (EEPROM.read(kMazeMarkerAddress) != kMazeMarker) {
    return false;
  }
  int address = kMazeWallAddress;
  for (int x = 0; x < kMazeSize; ++x) {
    for (int y = 0; y < kMazeSize; ++y) {
      walls_[x][y] = EEPROM.read(address++);
    }
  }
  address = kMazeKnownAddress;
  for (int x = 0; x < kMazeSize; ++x) {
    for (int y = 0; y < kMazeSize; ++y) {
      known_[x][y] = EEPROM.read(address++);
    }
  }
  return true;
}

void Maze::reset() {
  for (int x = 0; x < kMazeSize; ++x) {
    for (int y = 0; y < kMazeSize; ++y) {
      walls_[x][y] = 0;
      known_[x][y] = 0;
    }
  }

  for (int i = 0; i < kMazeSize; ++i) {
    setWall(i, 0, Heading::South, true);
    setWall(i, kMazeSize - 1, Heading::North, true);
    setWall(0, i, Heading::West, true);
    setWall(kMazeSize - 1, i, Heading::East, true);
  }
  save();
}

bool Maze::hasWall(int x, int y, Heading direction) const {
  return (walls_[x][y] & bitFor(direction)) != 0;
}

bool Maze::isKnown(int x, int y, Heading direction) const {
  return (known_[x][y] & bitFor(direction)) != 0;
}

bool Maze::searchOpen(int x, int y, Heading direction) const {
  const Cell next = step(Cell{x, y}, direction);
  if (!inBounds(next)) {
    return false;
  }
  return !hasWall(x, y, direction);
}

bool Maze::knownOpen(int x, int y, Heading direction) const {
  const Cell next = step(Cell{x, y}, direction);
  if (!inBounds(next) || !isKnown(x, y, direction)) {
    return false;
  }
  return !hasWall(x, y, direction);
}

void Maze::setWall(int x, int y, Heading direction, bool wall) {
  const uint8_t bit = bitFor(direction);
  known_[x][y] |= bit;
  if (wall) {
    walls_[x][y] |= bit;
  } else {
    walls_[x][y] &= static_cast<uint8_t>(~bit);
  }

  const Cell next = step(Cell{x, y}, direction);
  if (!inBounds(next)) {
    return;
  }

  const uint8_t oppositeBit = bitFor(opposite(direction));
  known_[next.x][next.y] |= oppositeBit;
  if (wall) {
    walls_[next.x][next.y] |= oppositeBit;
  } else {
    walls_[next.x][next.y] &= static_cast<uint8_t>(~oppositeBit);
  }
  save();
}

namespace {

double nearer(double a, double b) {
  return a < b ? a : b;
}

bool wallClose(double meters) {
  return meters < kWallThreshold;
}

}  // namespace

void Maze::sense(Robot &robot) {
  const auto &ir = robot.io.irMeters();
  const Heading heading = robot.pose.heading;
  const int x = robot.pose.x;
  const int y = robot.pose.y;

  const double front = nearer(ir[kIrFrontLeft], ir[kIrFrontRight]);
  const double back = nearer(ir[kIrBackLeft], ir[kIrBackRight]);
  setWall(x, y, heading, wallClose(front));
  setWall(x, y, opposite(heading), wallClose(back));
}

void Maze::senseFrontAs(Robot &robot, Heading wallDirection) {
  const auto &ir = robot.io.irMeters();
  const double front = nearer(ir[kIrFrontLeft], ir[kIrFrontRight]);
  setWall(robot.pose.x, robot.pose.y, wallDirection, wallClose(front));
}

bool Maze::senseDisagrees(Robot &robot) const {
  const auto &ir = robot.io.irMeters();
  const Heading heading = robot.pose.heading;
  const int x = robot.pose.x;
  const int y = robot.pose.y;
  const bool frontWall = wallClose(nearer(ir[kIrFrontLeft], ir[kIrFrontRight]));
  const bool backWall = wallClose(nearer(ir[kIrBackLeft], ir[kIrBackRight]));

  if (isKnown(x, y, heading) && hasWall(x, y, heading) != frontWall) {
    return true;
  }
  if (isKnown(x, y, opposite(heading)) &&
      hasWall(x, y, opposite(heading)) != backWall) {
    return true;
  }
  return false;
}
