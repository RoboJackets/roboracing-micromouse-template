#pragma once

#include <cstdint>

struct Robot;

constexpr int kMazeSize = 16;
constexpr double kCellSize = 0.18;
constexpr double kWallThreshold = 0.10;
constexpr int kIrFrontLeft = 0;
constexpr int kIrFrontRight = 1;
constexpr int kIrBackLeft = 2;
constexpr int kIrBackRight = 3;

enum class Heading : uint8_t { North = 0, East = 1, South = 2, West = 3 };

struct Cell {
  int x = 0;
  int y = 0;
};

struct Pose {
  int x = 0;
  int y = 0;
  Heading heading = Heading::North;
};

Heading leftOf(Heading heading);
Heading rightOf(Heading heading);
Heading opposite(Heading heading);
Cell step(Cell cell, Heading heading);
bool inBounds(Cell cell);
bool isCenter(Cell cell);
int turnCount(Heading from, Heading to);
double headingYaw(Heading heading);
double wrapAngle(double radians);

class Maze {
 public:
  void reset();
  bool load();
  void save() const;

  bool hasWall(int x, int y, Heading direction) const;
  bool isKnown(int x, int y, Heading direction) const;

  // Search may cross a wall that has not been seen yet.
  bool searchOpen(int x, int y, Heading direction) const;

  // A speed run may cross only a passage that memory says is open.
  bool knownOpen(int x, int y, Heading direction) const;

  void setWall(int x, int y, Heading direction, bool wall);
  void sense(Robot &robot);
  void senseFrontAs(Robot &robot, Heading wallDirection);
  bool senseDisagrees(Robot &robot) const;

 private:
  uint8_t walls_[kMazeSize][kMazeSize]{};
  uint8_t known_[kMazeSize][kMazeSize]{};
};
