# A* search

Lowest-cost path on a 2D occupancy grid, 4- or 8-connected, with a choice of
heuristic and optional weight (weighted A*).

- Write-up and live demo: https://jaeincha.github.io/posts/livelab/planning/astar/
- Python: [`python/astar.py`](python/astar.py)
- C++ (header-only, C++17): [`cpp/astar.hpp`](cpp/astar.hpp)
- Shared test cases: [`cases/`](cases)

## Run

```sh
# Python
python planning/astar/python/astar.py   # prints a small example
pytest planning/astar

# C++ (from the repository root)
cmake -S . -B build && cmake --build build
./build/planning/astar/cpp/astar_example
ctest --test-dir build --output-on-failure
```

## Conventions

- Cells are `(row, col)`; walls are `True` in the grid.
- Straight moves cost 1, diagonal moves cost √2. Diagonal moves may not cut
  between two walls.
- Default heuristic: Manhattan for 4-connected grids, octile for 8-connected
  grids. Both are admissible, so the path is optimal.
- `weight > 1` gives weighted A*: fewer expansions, path cost at most
  `weight` times optimal.
- Ties in f are broken by insertion order in both languages, so they expand
  the same cells in the same order.

## What the tests check

For every case in `cases/`, in both languages:

1. Every admissible heuristic finds the optimal cost (or reports no path).
2. The returned path starts at S, ends at G, uses only legal moves, and its
   length equals the reported cost.
3. The default heuristic never expands more cells than Dijkstra (zero heuristic).
4. Weighted A* stays within its cost bound.
