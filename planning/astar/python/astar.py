"""A* search on a 2D occupancy grid.

Cells are (row, col). A grid is a list of rows, where True marks a wall.
Moves are 4-connected (up, down, left, right; cost 1) or 8-connected (adding
diagonals; cost sqrt(2)). Diagonal moves may not cut between two walls: both
orthogonal neighbors of a diagonal move must be free.

With an admissible heuristic (one that never overestimates the remaining cost)
and weight 1, the returned path is optimal. Weight w > 1 gives weighted A*,
which expands fewer cells but returns a path costing at most w times optimal.
"""
from __future__ import annotations

import heapq
import itertools
import math
from dataclasses import dataclass
from typing import Callable, Sequence

Cell = tuple[int, int]
Grid = Sequence[Sequence[bool]]
Heuristic = Callable[[Cell, Cell], float]

SQRT2 = math.sqrt(2.0)


def manhattan(a: Cell, b: Cell) -> float:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def euclidean(a: Cell, b: Cell) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def octile(a: Cell, b: Cell) -> float:
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def zero(a: Cell, b: Cell) -> float:
    """No guidance: A* with this heuristic is Dijkstra's algorithm."""
    return 0.0


HEURISTICS: dict[str, Heuristic] = {
    "manhattan": manhattan,
    "euclidean": euclidean,
    "octile": octile,
    "zero": zero,
}


@dataclass
class SearchResult:
    path: list[Cell]  # start to goal inclusive; empty if no path
    cost: float  # math.inf if no path
    expanded: int  # cells taken off the open set and expanded


def neighbors(grid: Grid, cell: Cell, connectivity: int):
    """Yield (neighbor, step_cost) for each legal move from cell."""
    rows, cols = len(grid), len(grid[0])

    def free(r: int, c: int) -> bool:
        return 0 <= r < rows and 0 <= c < cols and not grid[r][c]

    r, c = cell
    for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        if free(r + dr, c + dc):
            yield (r + dr, c + dc), 1.0
    if connectivity == 8:
        for dr, dc in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            if free(r + dr, c + dc) and free(r + dr, c) and free(r, c + dc):
                yield (r + dr, c + dc), SQRT2


def reconstruct(parent: dict[Cell, Cell], goal: Cell) -> list[Cell]:
    path = [goal]
    while path[-1] in parent:
        path.append(parent[path[-1]])
    return path[::-1]


def astar(
    grid: Grid,
    start: Cell,
    goal: Cell,
    connectivity: int = 4,
    heuristic: str | Heuristic | None = None,
    weight: float = 1.0,
) -> SearchResult:
    """Find a lowest-cost path from start to goal.

    heuristic: a name from HEURISTICS or a function h(cell, goal). Defaults to
    manhattan for 4-connected grids and octile for 8-connected grids, the
    tightest admissible choice for each.
    """
    if connectivity not in (4, 8):
        raise ValueError("connectivity must be 4 or 8")
    if heuristic is None:
        heuristic = "manhattan" if connectivity == 4 else "octile"
    h = HEURISTICS[heuristic] if isinstance(heuristic, str) else heuristic

    # [region core]
    g = {start: 0.0}  # best known cost from start
    parent: dict[Cell, Cell] = {}
    closed: set[Cell] = set()
    tie = itertools.count()  # breaks ties in f without comparing cells
    open_heap = [(weight * h(start, goal), next(tie), start)]
    expanded = 0

    while open_heap:
        _, _, cell = heapq.heappop(open_heap)
        if cell in closed:
            continue  # a stale entry; this cell was already expanded
        if cell == goal:
            return SearchResult(reconstruct(parent, goal), g[goal], expanded)
        closed.add(cell)
        expanded += 1

        for nxt, step in neighbors(grid, cell, connectivity):
            if nxt in closed:
                continue
            new_g = g[cell] + step
            if new_g < g.get(nxt, math.inf):
                g[nxt] = new_g
                parent[nxt] = cell
                f = new_g + weight * h(nxt, goal)
                heapq.heappush(open_heap, (f, next(tie), nxt))
    # [endregion]

    return SearchResult([], math.inf, expanded)


if __name__ == "__main__":
    rows = [
        "S..#....",
        ".#.#.##.",
        ".#...#G.",
        ".####.#.",
        "........",
    ]
    grid = [[ch == "#" for ch in row] for row in rows]
    result = astar(grid, (0, 0), (2, 6))
    on_path = set(result.path)
    for r, row in enumerate(rows):
        print("".join("*" if (r, c) in on_path and ch == "." else ch for c, ch in enumerate(row)))
    print(f"cost {result.cost:g}, expanded {result.expanded} cells")
