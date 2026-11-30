// A* search on a 2D occupancy grid. Header-only, C++17.
//
// Moves are 4-connected (cost 1) or 8-connected (adding diagonals, cost
// sqrt(2)). Diagonal moves may not cut between two walls. With an admissible
// heuristic and weight 1 the path is optimal; weight w > 1 gives weighted A*,
// whose path costs at most w times optimal.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <stdexcept>
#include <vector>

#include "grid.hpp"

namespace ra {

enum class Heuristic { Manhattan, Euclidean, Octile, Zero };

inline double heuristic_value(Heuristic h, Cell a, Cell b) {
  const double dr = std::abs(a.r - b.r);
  const double dc = std::abs(a.c - b.c);
  switch (h) {
    case Heuristic::Manhattan: return dr + dc;
    case Heuristic::Euclidean: return std::hypot(dr, dc);
    case Heuristic::Octile: return (dr + dc) + (std::sqrt(2.0) - 2.0) * std::min(dr, dc);
    case Heuristic::Zero: return 0.0;  // A* with no guidance is Dijkstra's algorithm
  }
  return 0.0;
}

struct SearchResult {
  std::vector<Cell> path;  // start to goal inclusive; empty if no path
  double cost = std::numeric_limits<double>::infinity();
  int expanded = 0;  // cells taken off the open set and expanded
};

struct Move {
  Cell to;
  double cost;
};

// Legal moves from a cell.
inline std::vector<Move> neighbors(const Grid& grid, Cell p, int connectivity) {
  static const int kStraight[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
  static const int kDiagonal[4][2] = {{-1, -1}, {-1, 1}, {1, -1}, {1, 1}};
  std::vector<Move> out;
  for (const auto& d : kStraight) {
    Cell q{p.r + d[0], p.c + d[1]};
    if (grid.free(q)) out.push_back({q, 1.0});
  }
  if (connectivity == 8) {
    for (const auto& d : kDiagonal) {
      Cell q{p.r + d[0], p.c + d[1]};
      if (grid.free(q) && grid.free({p.r + d[0], p.c}) && grid.free({p.r, p.c + d[1]})) {
        out.push_back({q, std::sqrt(2.0)});
      }
    }
  }
  return out;
}

// Default heuristic: the tightest admissible one for the connectivity.
inline SearchResult astar(const Grid& grid, Cell start, Cell goal, int connectivity = 4,
                          std::optional<Heuristic> heuristic = std::nullopt, double weight = 1.0) {
  if (connectivity != 4 && connectivity != 8) throw std::invalid_argument("connectivity must be 4 or 8");
  const Heuristic h = heuristic.value_or(connectivity == 4 ? Heuristic::Manhattan : Heuristic::Octile);
  const double kInf = std::numeric_limits<double>::infinity();
  const int n = grid.rows() * grid.cols();

  // [region core]
  struct Entry {
    double f;
    long order;  // insertion order breaks ties, matching the Python version
    Cell cell;
    bool operator>(const Entry& o) const { return f != o.f ? f > o.f : order > o.order; }
  };
  std::vector<double> g(n, kInf);  // best known cost from start
  std::vector<int> parent(n, -1);
  std::vector<bool> closed(n, false);
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  long order = 0;
  SearchResult result;

  g[grid.index(start)] = 0.0;
  open.push({weight * heuristic_value(h, start, goal), order++, start});

  while (!open.empty()) {
    const Cell cell = open.top().cell;
    open.pop();
    const int i = grid.index(cell);
    if (closed[i]) continue;  // a stale entry; this cell was already expanded
    if (cell == goal) {
      result.cost = g[i];
      for (int k = i; k != -1; k = parent[k]) result.path.push_back({k / grid.cols(), k % grid.cols()});
      std::reverse(result.path.begin(), result.path.end());
      return result;
    }
    closed[i] = true;
    ++result.expanded;

    for (const Move& m : neighbors(grid, cell, connectivity)) {
      const int j = grid.index(m.to);
      if (closed[j]) continue;
      const double new_g = g[i] + m.cost;
      if (new_g < g[j]) {
        g[j] = new_g;
        parent[j] = i;
        open.push({new_g + weight * heuristic_value(h, m.to, goal), order++, m.to});
      }
    }
  }
  // [endregion]

  return result;
}

}  // namespace ra
