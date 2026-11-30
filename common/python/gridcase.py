"""Loads the shared grid test cases used by grid-search algorithms.

Case file format (plain text, one file per case):

    % Free-text description on the first comment line.
    % connectivity: 4        (4 or 8)
    % cost: 14               (optimal path cost, or "none" if no path exists)
    S..#....
    .#.#.##.
    ...#..G.

Comment lines start with '%' (not '#', which is the wall symbol). Cells: '.'
free, '#' wall, 'S' start, 'G' goal. Rows are top to bottom and cells are
addressed as (row, col).

The same files are read by the Python, C++, and TypeScript tests, so all three
implementations are checked against the same expected answers.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

Cell = tuple[int, int]


@dataclass(frozen=True)
class GridCase:
    name: str
    description: str
    blocked: list[list[bool]]
    start: Cell
    goal: Cell
    connectivity: int
    cost: float  # math.inf when there is no path


def load_case(path: str | Path) -> GridCase:
    path = Path(path)
    description, connectivity, cost = "", 4, math.inf
    rows: list[str] = []
    for line in path.read_text().splitlines():
        if line.startswith("%"):
            text = line[1:].strip()
            key, _, value = text.partition(":")
            if key == "connectivity":
                connectivity = int(value)
            elif key == "cost":
                cost = math.inf if value.strip() == "none" else float(value)
            elif not description:
                description = text
        elif line.strip():
            rows.append(line.strip())

    start = goal = None
    blocked = []
    for r, row in enumerate(rows):
        if len(row) != len(rows[0]):
            raise ValueError(f"{path.name}: row {r} has a different length")
        blocked.append([ch == "#" for ch in row])
        for c, ch in enumerate(row):
            if ch == "S":
                start = (r, c)
            elif ch == "G":
                goal = (r, c)
            elif ch not in ".#":
                raise ValueError(f"{path.name}: unknown cell {ch!r} at ({r}, {c})")
    if start is None or goal is None:
        raise ValueError(f"{path.name}: needs one 'S' and one 'G'")
    return GridCase(path.stem, description, blocked, start, goal, connectivity, cost)


def load_cases(directory: str | Path) -> list[GridCase]:
    return [load_case(p) for p in sorted(Path(directory).glob("*.txt"))]
