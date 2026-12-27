#include "planner/CellSearch.h"

namespace {

constexpr int kUnreachable = 1000;
constexpr int kTurnPenalty = 2;

bool isGoal(Cell cell, bool toStart) {
  if (toStart) {
    return cell.x == 0 && cell.y == 0;
  }
  return isCenter(cell);
}

void flood(const Maze &maze, bool toStart, int distance[kMazeSize][kMazeSize]) {
  Cell queue[kMazeSize * kMazeSize];
  int head = 0;
  int tail = 0;

  for (int x = 0; x < kMazeSize; ++x) {
    for (int y = 0; y < kMazeSize; ++y) {
      distance[x][y] = kUnreachable;
    }
  }

  for (int x = 0; x < kMazeSize; ++x) {
    for (int y = 0; y < kMazeSize; ++y) {
      const Cell cell{x, y};
      if (!isGoal(cell, toStart)) {
        continue;
      }
      distance[x][y] = 0;
      queue[tail++] = cell;
    }
  }

  while (head < tail) {
    const Cell cell = queue[head++];
    for (int d = 0; d < 4; ++d) {
      const Heading direction = static_cast<Heading>(d);
      if (!maze.searchOpen(cell.x, cell.y, direction)) {
        continue;
      }
      const Cell next = step(cell, direction);
      if (distance[next.x][next.y] <= distance[cell.x][cell.y] + 1) {
        continue;
      }
      distance[next.x][next.y] = distance[cell.x][cell.y] + 1;
      queue[tail++] = next;
    }
  }
}

struct RouteSearch {
  const Maze &maze;
  bool toStart;
  int bestCost = kUnreachable;
  std::vector<Cell> best;
  std::vector<Cell> path;
  bool onPath[kMazeSize][kMazeSize]{};

  void consider(int cost) {
    if (cost < bestCost) {
      bestCost = cost;
      best = path;
    }
  }

  void dfs(Cell cell, Heading heading, int cost) {
    if (cost >= bestCost) {
      return;
    }
    if (isGoal(cell, toStart)) {
      consider(cost);
      return;
    }

    for (int d = 0; d < 4; ++d) {
      const Heading direction = static_cast<Heading>(d);
      if (!maze.knownOpen(cell.x, cell.y, direction)) {
        continue;
      }
      const Cell next = step(cell, direction);
      if (!inBounds(next) || onPath[next.x][next.y]) {
        continue;
      }

      const int nextCost = cost + 1 + kTurnPenalty * turnCount(heading, direction);
      if (nextCost >= bestCost) {
        continue;
      }

      onPath[next.x][next.y] = true;
      path.push_back(next);
      dfs(next, direction, nextCost);
      path.pop_back();
      onPath[next.x][next.y] = false;
    }
  }
};

}  // namespace

bool nextExploreCell(const Maze &maze, const Pose &pose, Cell &next) {
  int distance[kMazeSize][kMazeSize];
  flood(maze, false, distance);

  const Cell here{pose.x, pose.y};
  if (distance[here.x][here.y] >= kUnreachable) {
    return false;
  }

  bool found = false;
  int bestDistance = kUnreachable;
  int bestTurns = 3;
  for (int d = 0; d < 4; ++d) {
    const Heading direction = static_cast<Heading>(d);
    if (!maze.searchOpen(here.x, here.y, direction)) {
      continue;
    }
    const Cell candidate = step(here, direction);
    const int candidateDistance = distance[candidate.x][candidate.y];
    const int turns = turnCount(pose.heading, direction);
    if (candidateDistance < bestDistance ||
        (candidateDistance == bestDistance && turns < bestTurns)) {
      bestDistance = candidateDistance;
      bestTurns = turns;
      next = candidate;
      found = true;
    }
  }
  return found;
}

std::vector<Cell> planFastRoute(const Maze &maze, Cell from, Heading heading,
                                bool toStart) {
  RouteSearch search{maze, toStart};
  search.path.push_back(from);
  search.onPath[from.x][from.y] = true;
  if (isGoal(from, toStart)) {
    search.consider(0);
    return search.best;
  }
  search.dfs(from, heading, 0);
  return search.best;
}
