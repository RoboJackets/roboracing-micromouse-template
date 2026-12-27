#pragma once

#include <vector>

#include "maze/Maze.h"

// Next cell for a search that treats an unseen wall as open.
bool nextExploreCell(const Maze &maze, const Pose &pose, Cell &next);

// Best route through known open passages. Cost is cells plus a turn penalty.
// toStart aims at (0, 0). Otherwise the goal is any center cell.
std::vector<Cell> planFastRoute(const Maze &maze, Cell from, Heading heading,
                                bool toStart);
