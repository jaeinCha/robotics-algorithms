import math
from pathlib import Path

import pytest

from astar import HEURISTICS, SQRT2, astar
from gridcase import load_cases

CASES = load_cases(Path(__file__).parent.parent / "cases")

# Heuristics that never overestimate for each connectivity. Manhattan is left
# out for 8-connected grids: it counts a diagonal step as 2 instead of sqrt(2).
ADMISSIBLE = {4: ["manhattan", "euclidean", "octile", "zero"], 8: ["euclidean", "octile", "zero"]}


def check_path(case, result):
    """The path starts and ends right, uses legal moves, and adds up to its cost."""
    path = result.path
    assert path[0] == case.start and path[-1] == case.goal
    total = 0.0
    for (r0, c0), (r1, c1) in zip(path, path[1:]):
        dr, dc = abs(r1 - r0), abs(c1 - c0)
        assert not case.blocked[r1][c1]
        assert (dr, dc) in ((0, 1), (1, 0), (1, 1))
        if dr and dc:
            assert case.connectivity == 8
            assert not case.blocked[r0][c1] and not case.blocked[r1][c0], "cut a corner"
            total += SQRT2
        else:
            total += 1
    assert total == pytest.approx(result.cost)


@pytest.mark.parametrize("case", CASES, ids=lambda c: c.name)
def test_optimal_cost_with_every_admissible_heuristic(case):
    for name in ADMISSIBLE[case.connectivity]:
        result = astar(case.blocked, case.start, case.goal, case.connectivity, name)
        if math.isinf(case.cost):
            assert result.path == [] and math.isinf(result.cost), name
        else:
            assert result.cost == pytest.approx(case.cost), name
            check_path(case, result)


@pytest.mark.parametrize("case", CASES, ids=lambda c: c.name)
def test_heuristic_never_expands_more_than_dijkstra(case):
    guided = astar(case.blocked, case.start, case.goal, case.connectivity)
    dijkstra = astar(case.blocked, case.start, case.goal, case.connectivity, "zero")
    assert guided.expanded <= dijkstra.expanded


@pytest.mark.parametrize("case", [c for c in CASES if not math.isinf(c.cost)], ids=lambda c: c.name)
@pytest.mark.parametrize("w", [1.5, 3.0])
def test_weighted_astar_is_bounded(case, w):
    result = astar(case.blocked, case.start, case.goal, case.connectivity, weight=w)
    assert case.cost - 1e-9 <= result.cost <= w * case.cost + 1e-9
    check_path(case, result)


def test_start_equals_goal():
    result = astar([[False]], (0, 0), (0, 0))
    assert result.path == [(0, 0)] and result.cost == 0


def test_rejects_bad_connectivity():
    with pytest.raises(ValueError):
        astar([[False]], (0, 0), (0, 0), connectivity=6)
