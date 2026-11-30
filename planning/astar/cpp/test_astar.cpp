// Runs A* against the shared cases in ../cases. No test framework needed:
// each failed check is printed and the exit code is the number of failures.
#include <cmath>
#include <cstdio>
#include <string>

#include "astar.hpp"

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
  if (!ok) {
    ++failures;
    std::printf("FAIL: %s\n", what.c_str());
  }
}

bool near(double a, double b) { return std::abs(a - b) <= 1e-6 * std::max(1.0, std::abs(b)); }

// The path starts and ends right, uses legal moves, and adds up to its cost.
void check_path(const ra::GridCase& tc, const ra::SearchResult& res, const std::string& label) {
  const auto& p = res.path;
  check(!p.empty() && p.front() == tc.start && p.back() == tc.goal, label + ": endpoints");
  double total = 0.0;
  for (size_t k = 1; k < p.size(); ++k) {
    const int dr = std::abs(p[k].r - p[k - 1].r);
    const int dc = std::abs(p[k].c - p[k - 1].c);
    check(tc.grid.free(p[k]), label + ": path enters a wall");
    check(dr <= 1 && dc <= 1 && (dr + dc) > 0, label + ": illegal step");
    if (dr && dc) {
      check(tc.connectivity == 8, label + ": diagonal on a 4-connected grid");
      check(tc.grid.free({p[k - 1].r, p[k].c}) && tc.grid.free({p[k].r, p[k - 1].c}), label + ": cut a corner");
      total += std::sqrt(2.0);
    } else {
      total += 1.0;
    }
  }
  check(near(total, res.cost), label + ": path length does not match cost");
}

}  // namespace

int main() {
  using ra::Heuristic;
  const auto cases = ra::load_cases(CASES_DIR);
  check(!cases.empty(), "no cases found in " CASES_DIR);

  for (const auto& tc : cases) {
    // Manhattan overestimates diagonal steps, so it's only admissible on 4-connected grids.
    std::vector<std::pair<Heuristic, std::string>> admissible = {
        {Heuristic::Euclidean, "euclidean"}, {Heuristic::Octile, "octile"}, {Heuristic::Zero, "zero"}};
    if (tc.connectivity == 4) admissible.push_back({Heuristic::Manhattan, "manhattan"});

    for (const auto& [h, hname] : admissible) {
      const std::string label = tc.name + "/" + hname;
      const auto res = ra::astar(tc.grid, tc.start, tc.goal, tc.connectivity, h);
      if (std::isinf(tc.cost)) {
        check(res.path.empty() && std::isinf(res.cost), label + ": expected no path");
      } else {
        check(near(res.cost, tc.cost), label + ": cost " + std::to_string(res.cost) + " != " + std::to_string(tc.cost));
        check_path(tc, res, label);
      }
    }

    const auto guided = ra::astar(tc.grid, tc.start, tc.goal, tc.connectivity);
    const auto dijkstra = ra::astar(tc.grid, tc.start, tc.goal, tc.connectivity, Heuristic::Zero);
    check(guided.expanded <= dijkstra.expanded, tc.name + ": heuristic expanded more than Dijkstra");

    if (!std::isinf(tc.cost)) {
      for (double w : {1.5, 3.0}) {
        const auto res = ra::astar(tc.grid, tc.start, tc.goal, tc.connectivity, std::nullopt, w);
        const std::string label = tc.name + "/w=" + std::to_string(w);
        check(res.cost >= tc.cost - 1e-9 && res.cost <= w * tc.cost + 1e-9, label + ": outside weighted bound");
        check_path(tc, res, label);
      }
    }
  }

  ra::Grid one(1, 1);
  const auto same = ra::astar(one, {0, 0}, {0, 0});
  check(same.path.size() == 1 && same.cost == 0.0, "start equals goal");

  std::printf("%zu cases, %d failures\n", cases.size(), failures);
  return failures;
}
