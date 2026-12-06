"""Tests for the ROS-independent A* core."""

import math

import numpy as np
import pytest

from path_planning.astar_core import (
    astar,
    centre_cost_map,
    inflate,
    occupancy_to_blocked,
    path_is_collision_free,
    stamp_disk,
)


def path_length(path):
    """Return the length of a cell path in cells."""
    return sum(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(path, path[1:]))


def test_astar_straight_line_on_empty_grid():
    """On an empty grid the path is the straight line."""
    blocked = np.zeros((10, 10), dtype=bool)

    path, expanded = astar(blocked, (0, 0), (0, 9))

    assert path[0] == (0, 0)
    assert path[-1] == (0, 9)
    assert len(path) == 10
    assert expanded > 0


def test_astar_goes_around_a_wall():
    """A wall with a gap forces a detour through the gap."""
    blocked = np.zeros((10, 10), dtype=bool)
    blocked[0:8, 5] = True  # wall, gap at rows 8 and 9

    path, _ = astar(blocked, (0, 0), (0, 9))

    assert path is not None
    assert path_is_collision_free(path, blocked)
    assert any(row >= 8 for row, col in path if col == 5)
    assert path_length(path) > 9


def test_astar_returns_none_when_blocked():
    """A closed wall means no path."""
    blocked = np.zeros((10, 10), dtype=bool)
    blocked[:, 5] = True

    path, _ = astar(blocked, (0, 0), (0, 9))

    assert path is None


def test_astar_start_or_goal_in_obstacle():
    """Start or goal on a blocked cell gives no path."""
    blocked = np.zeros((5, 5), dtype=bool)
    blocked[2, 2] = True

    assert astar(blocked, (2, 2), (0, 0)) == (None, 0)
    assert astar(blocked, (0, 0), (2, 2)) == (None, 0)


def test_astar_rejects_points_outside_the_map():
    """Points outside the grid raise a ValueError."""
    blocked = np.zeros((5, 5), dtype=bool)

    with pytest.raises(ValueError):
        astar(blocked, (0, 0), (5, 0))


def test_astar_no_corner_cutting():
    """A diagonal step between two blocked cells is not allowed."""
    blocked = np.zeros((3, 3), dtype=bool)
    blocked[0, 1] = True
    blocked[1, 0] = True

    path, _ = astar(blocked, (0, 0), (2, 2))

    assert path is None


def test_centre_cost_pushes_path_away_from_wall():
    """With centre cost the path keeps more distance to a wall."""
    blocked = np.zeros((11, 30), dtype=bool)
    blocked[0, :] = True  # wall along the top row

    plain, _ = astar(blocked, (1, 0), (1, 29))
    cost = centre_cost_map(blocked, 4, 3.0)
    centred, _ = astar(blocked, (1, 0), (1, 29), cost)

    assert max(r for r, _ in centred) > max(r for r, _ in plain)


def test_centre_cost_map_values():
    """Cost is highest next to a wall, zero far away and on the wall."""
    blocked = np.zeros((1, 10), dtype=bool)
    blocked[0, 0] = True

    cost = centre_cost_map(blocked, 3, 3.0)

    assert cost[0, 0] == 0.0
    assert cost[0, 1] == pytest.approx(3.0)
    assert cost[0, 1] > cost[0, 2] > cost[0, 3] > 0.0
    assert cost[0, 4] == 0.0
    assert not centre_cost_map(blocked, 0, 3.0).any()


def test_inflate_grows_obstacles_as_disk():
    """A single blocked cell grows into a disk."""
    blocked = np.zeros((7, 7), dtype=bool)
    blocked[3, 3] = True

    grown = inflate(blocked, 2)

    assert grown[3, 1] and grown[3, 5] and grown[1, 3] and grown[5, 3]
    assert not grown[1, 1]  # corner is outside the disk
    assert np.array_equal(inflate(blocked, 0), blocked)


def test_occupancy_to_blocked():
    """Occupied and unknown cells are blocked, free cells are not."""
    data = [0, 100, -1, 50]

    blocked = occupancy_to_blocked(data, width=2, height=2)

    assert blocked.tolist() == [[False, True], [True, False]]
    unknown_free = occupancy_to_blocked(data, 2, 2, unknown_is_blocked=False)
    assert unknown_free.tolist() == [[False, True], [False, False]]


def test_stamp_disk_is_clipped_to_the_map():
    """A disk at the map edge is clipped instead of failing."""
    grid = np.zeros((5, 5), dtype=bool)

    stamp_disk(grid, 0, 0, 1.5)
    stamp_disk(grid, 20, 20, 1.0)  # completely outside: no change

    assert grid[0, 0] and grid[1, 1] and grid[0, 1]
    assert not grid[4, 4]
