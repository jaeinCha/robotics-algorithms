# Robotics algorithms

Foundational robotics algorithms and data structures, implemented from scratch
in **Python** and **C++**, each with tests and a write-up with a live demo on
[jaeincha.github.io/livelab](https://jaeincha.github.io/livelab/).

| Area | Algorithm | Python | C++ | Write-up |
|---|---|---|---|---|
| Planning | [A* search](planning/astar) | ✓ | ✓ | [post](https://jaeincha.github.io/posts/livelab/planning/astar/) |

## Layout

```
common/            shared helpers (test case loaders) for each language
data-structures/   heaps, grids, graphs, KD-trees
planning/          graph search and sampling-based planners
estimation/        Kalman and particle filters
control/           PID, LQR
<area>/<algorithm>/
  python/          implementation, tests (test_*.py), runnable example
  cpp/             header-only implementation, tests, example, CMakeLists.txt
  cases/           test cases shared by Python, C++, and the website's demo
  README.md
```

## Run everything

```sh
pip install pytest
pytest                                   # all Python tests

cmake -S . -B build && cmake --build build
ctest --test-dir build --output-on-failure   # all C++ tests
```

Requires Python 3.10+ and a C++17 compiler with CMake 3.16+. GitHub Actions
runs both test suites on every push, with sanitizers on for C++.

## Adding an algorithm

1. Create `<area>/<name>/` with `python/`, `cpp/`, `cases/`, and a README.
2. Write the shared cases first, with expected answers worked out
   independently of the implementation.
3. Implement and test the Python version, then the C++ version against the
   same cases. Match their APIs and tie-breaking so they behave identically.
4. Add `add_subdirectory(<area>/<name>/cpp)` to the root `CMakeLists.txt`.
5. Mark the part of the code worth showing in the write-up with
   `[region core]` and `[endregion]` comments.
6. Add the row to the table above.

## Shared test cases

Grid cases are plain text, readable by every language without dependencies:

```
% Walls force a detour, 4-connected.
% connectivity: 4
% cost: 14
S..#....
.#.#.##.
.#...#G.
```

Comment lines start with `%`. Cells: `.` free, `#` wall, `S` start, `G` goal.
See `common/python/gridcase.py` for details.

## License

MIT. See [LICENSE](LICENSE).
