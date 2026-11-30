// Prints a small grid with the A* path marked by '*'.
#include <cstdio>
#include <string>
#include <vector>

#include "astar.hpp"

int main() {
  const std::vector<std::string> rows = {
      "S..#....",
      ".#.#.##.",
      ".#...#G.",
      ".####.#.",
      "........",
  };
  ra::Grid grid(static_cast<int>(rows.size()), static_cast<int>(rows[0].size()));
  for (int r = 0; r < grid.rows(); ++r)
    for (int c = 0; c < grid.cols(); ++c) grid.set_blocked({r, c}, rows[r][c] == '#');

  const auto result = ra::astar(grid, {0, 0}, {2, 6});
  std::vector<std::string> out = rows;
  for (const auto& p : result.path)
    if (out[p.r][p.c] == '.') out[p.r][p.c] = '*';
  for (const auto& line : out) std::printf("%s\n", line.c_str());
  std::printf("cost %g, expanded %d cells\n", result.cost, result.expanded);
}
