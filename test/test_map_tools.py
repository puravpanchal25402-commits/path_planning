"""Tests for map loading, map preparation and planning in metres."""

import math
import os

import numpy as np
import pytest
from conftest import TEST_MAP_SETTINGS

from path_planning import map_tools

REAL_MAP = os.path.join(os.path.dirname(__file__), "..", "maps", "mc26.yaml")


@pytest.fixture(scope="module")
def prepared(test_map_yaml):
    """Prepare the small test map once for this module."""
    return map_tools.prepare_map(test_map_yaml, **TEST_MAP_SETTINGS)


def in_block(x, y):
    """Return True if (x, y) lies inside the obstacle block of the test map."""
    return 1.5 <= x <= 3.5 and 1.5 <= y <= 3.5


def test_load_map(test_map_yaml):
    """The map loads with the right size, resolution and obstacle."""
    blocked, res, origin = map_tools.load_map(test_map_yaml)

    assert blocked.shape == (100, 100)
    assert res == pytest.approx(0.05)
    assert origin == [0.0, 0.0, 0.0]
    assert blocked[50, 50]
    assert not blocked[10, 10]


def test_px_m_round_trip():
    """Converting a cell to metres and back gives the same cell."""
    origin = [0.0, -1.1, 0.0]
    x, y = map_tools.px_to_m((120, 340), 0.01, origin)

    assert (x, y) == pytest.approx((3.40, 0.10))
    assert map_tools.m_to_px(x, y, 0.01, origin) == (120, 340)


def test_remove_thin_lines_keeps_thick_walls():
    """A 2 px line is removed, a 20 px wall stays."""
    blocked = np.zeros((40, 40), dtype=bool)
    blocked[5:7, :] = True  # thin painted line
    blocked[20:40, 10:30] = True  # thick wall

    cleaned = map_tools.remove_thin_lines(blocked, px=6)

    assert not cleaned[5:7, :].any()
    assert cleaned[30, 20]


def test_remove_small_blobs():
    """Small spots are removed, big ones stay."""
    blocked = np.zeros((30, 30), dtype=bool)
    blocked[1:3, 1:3] = True  # 4 px spot
    blocked[10:30, 10:30] = True  # 400 px block

    cleaned = map_tools.remove_small_blobs(blocked, max_px=50)

    assert not cleaned[1:3, 1:3].any()
    assert cleaned[20, 20]


def test_largest_free_region():
    """Only the biggest connected free area is kept."""
    free = np.zeros((10, 10), dtype=bool)
    free[0:2, 0:2] = True  # small area
    free[5:10, 0:10] = True  # big area

    main = map_tools.largest_free_region(free)

    assert main[7, 7]
    assert not main[0, 0]
    assert not map_tools.largest_free_region(np.zeros((3, 3), bool)).any()


def test_prepare_map_inflates_walls(prepared):
    """The block and the wall borders are inflated, the middle road is free."""
    # block covers cells 30..69, inflation (0.10 + 0.05) / 0.05 = 3 cells
    assert prepared.blocked[50, 27]
    assert not prepared.blocked[50, 25]
    assert prepared.blocked[50, 0]  # left border is a wall
    assert not prepared.raw[0, 50]  # bottom border is not a wall
    assert prepared.main_free[50, 15]
    assert prepared.cost.max() > 0.0


def test_plan_path_goes_around_the_block(prepared):
    """The path avoids the block and starts exactly at the start position."""
    start, goal = (0.5, 2.5), (4.5, 2.5)

    xy, info = map_tools.plan_path(prepared, start, goal)

    assert xy is not None
    assert xy[0] == start
    assert xy[-1] == pytest.approx(goal, abs=0.05)
    assert not any(in_block(x, y) for x, y in xy)
    assert info["length"] > 4.0  # longer than the straight line
    assert info["moved"] == pytest.approx([0.0, 0.0], abs=0.05)


def test_plan_path_moves_goal_out_of_obstacle(prepared):
    """A goal inside the block is moved to the nearest drivable point."""
    xy, info = map_tools.plan_path(prepared, (0.5, 0.5), (2.5, 2.5))

    assert xy is not None
    assert info["moved"][1] > 1.0
    assert not in_block(*xy[-1])


def test_plan_path_without_drivable_area(prepared):
    """A map with no drivable cell gives no path."""
    empty = prepared._replace(main_free=np.zeros_like(prepared.main_free))

    xy, _ = map_tools.plan_path(empty, (0.5, 0.5), (4.5, 4.5))

    assert xy is None


def test_plan_path_no_route(prepared):
    """If A* finds no route, plan_path returns None."""
    walled = prepared.blocked.copy()
    walled[:, 50] = True  # wall through the whole map
    split = prepared._replace(blocked=walled)

    xy, info = map_tools.plan_path(split, (0.5, 0.5), (4.5, 0.5))

    assert xy is None
    assert info["cells"] is None


def test_straight_start_follows_the_car_heading(prepared):
    """With a heading, the path first goes straight ahead of the car."""
    start, goal = (0.75, 0.75), (4.25, 4.25)  # car faces right

    xy, info = map_tools.plan_path(
        prepared, start, goal, start_yaw=0.0, start_straight=0.5
    )

    assert info["straight_start"]
    assert xy[0] == start
    ahead = [p for p in xy if math.hypot(p[0] - 0.75, p[1] - 0.75) <= 0.5]
    assert all(p[1] == pytest.approx(0.75) for p in ahead)  # straight right
    assert xy[-1] == pytest.approx(goal, abs=0.05)
    assert not any(in_block(x, y) for x, y in xy)


def test_without_heading_path_goes_direct(prepared):
    """Without a heading the path starts towards the goal (old behaviour)."""
    xy, info = map_tools.plan_path(prepared, (0.75, 0.75), (0.75, 4.25))

    assert not info["straight_start"]
    assert xy[5][0] == pytest.approx(0.75, abs=0.06)  # goes up, not right


def test_straight_start_skipped_when_facing_a_wall(prepared):
    """If the road ahead is blocked, the normal path is used."""
    xy, info = map_tools.plan_path(
        prepared, (0.5, 0.75), (0.75, 4.25), start_yaw=math.pi, start_straight=0.5
    )

    assert xy is not None
    assert not info["straight_start"]


def test_straight_start_skipped_for_goal_behind_the_car(prepared):
    """A path that would turn back right after the straight piece is not used."""
    xy, info = map_tools.plan_path(
        prepared,
        (0.75, 0.75),
        (0.75, 4.25),
        start_yaw=-math.pi / 2,  # car faces down, goal is up
        start_straight=0.5,
    )

    assert xy is not None
    assert not info["straight_start"]


def test_heading_change():
    """The turn between a heading and the start of a path is measured."""
    line = [(0.01 * i, 0.0) for i in range(50)]

    assert map_tools.heading_change(line, 0.0) == pytest.approx(0.0)
    assert map_tools.heading_change(line, math.pi) == pytest.approx(math.pi)
    assert map_tools.heading_change(line[:3], 1.0) == 0.0  # too short to tell


def test_real_map_plans_a_route():
    """The shipped mc26 map loads and gives a route between two road points."""
    mc26 = map_tools.prepare_map(REAL_MAP)

    xy, info = map_tools.plan_path(mc26, (1.50, -0.60), (7.00, 6.90))

    assert xy is not None
    assert info["length"] > 7.0
