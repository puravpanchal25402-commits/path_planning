"""Map loading, map preparation and A* planning in metres.

Taken from plan_one_path.py (offline planning tool) and the map preparation in
planned_trajectory_publisher.py. No ROS dependency.

Coordinates: cells are (row, col) with row 0 at the map origin (bottom of the
image), metres are (x, y) in the map frame.
"""

import math
import os
from collections import deque, namedtuple

import numpy as np
import yaml
from PIL import Image

from path_planning.astar_core import astar, centre_cost_map, inflate

# ---------------- default settings ----------------
HALF_WIDTH = 0.20  # m, half of the 40 cm car
MARGIN = 0.05  # m, small hard margin so the narrow (55 cm) roads stay open
CENTRE_DIST = 0.30  # m, distance from the inflated walls where extra cost fades
CENTRE_WEIGHT = 3.0  # strength of the "stay in the road centre" preference
LINE_WIDTH = 6  # px (= cm), painted lines thinner than this are ignored
MIN_BLOB_PX = 2000  # px, black spots smaller than this are removed as noise
WALL_BORDERS = ("left", "top", "right")  # map edges that count as a wall
# Walls inside these rectangles get NO safety margin (pixels: x0, y0, x1, y1).
# Example: the dark area below the bottom road of mc26.
NO_MARGIN_AREAS = ((320, 0, 880, 125),)
# ---------------------------------------------------

PreparedMap = namedtuple(
    "PreparedMap", ["raw", "blocked", "cost", "main_free", "resolution", "origin"]
)


def load_map(yaml_path):
    """Load a map_server map (.yaml + image) as a boolean grid.

    Return (blocked, resolution, origin). Row 0 is the map origin.
    Occupied and unknown pixels are blocked.
    """
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), meta["image"])
    img = np.array(Image.open(img_path).convert("L"), dtype=np.float32) / 255.0
    occ_prob = img if meta.get("negate", 0) else (1.0 - img)
    blocked = occ_prob >= meta.get("free_thresh", 0.25)
    return np.flipud(blocked), meta["resolution"], meta["origin"]


def remove_thin_lines(blocked, px=LINE_WIDTH):
    """Erase painted lines thinner than about px pixels. Thick walls stay."""
    r = max(1, px // 2)
    eroded = ~inflate(~blocked, r)
    return inflate(eroded, r) & blocked


def label_regions(mask):
    """Label 4-connected regions of True cells. Return (labels, sizes)."""
    height, width = mask.shape
    label = np.zeros((height, width), dtype=np.int32)
    sizes, cur = [], 0
    for r0, c0 in np.argwhere(mask):
        if label[r0, c0]:
            continue
        cur += 1
        label[r0, c0] = cur
        queue, n = deque([(r0, c0)]), 0
        while queue:
            r, c = queue.popleft()
            n += 1
            for nr, nc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if (
                    0 <= nr < height
                    and 0 <= nc < width
                    and mask[nr, nc]
                    and not label[nr, nc]
                ):
                    label[nr, nc] = cur
                    queue.append((nr, nc))
        sizes.append(n)
    return label, sizes


def remove_small_blobs(blocked, max_px=MIN_BLOB_PX):
    """Remove small isolated black spots. Big walls and islands stay."""
    label, sizes = label_regions(blocked)
    small = [i + 1 for i, n in enumerate(sizes) if n < max_px]
    out = blocked.copy()
    if small:
        out[np.isin(label, small)] = False
    return out


def largest_free_region(free):
    """Return the mask of the biggest connected drivable area."""
    label, sizes = label_regions(free)
    if not sizes:
        return free
    return label == (int(np.argmax(sizes)) + 1)


def nearest_drivable(cell, drivable_cells):
    """Return the nearest drivable cell and its distance in cells."""
    d = np.hypot(drivable_cells[:, 0] - cell[0], drivable_cells[:, 1] - cell[1])
    i = int(np.argmin(d))
    return tuple(int(v) for v in drivable_cells[i]), float(d[i])


def px_to_m(cell, res, origin):
    """Convert a cell (row, col) to (x, y) metres in the map frame."""
    return origin[0] + cell[1] * res, origin[1] + cell[0] * res


def m_to_px(x, y, res, origin):
    """Convert (x, y) metres in the map frame to a cell (row, col)."""
    return int(round((y - origin[1]) / res)), int(round((x - origin[0]) / res))


def prepare_map(
    yaml_path,
    half_width=HALF_WIDTH,
    margin=MARGIN,
    centre_dist=CENTRE_DIST,
    centre_weight=CENTRE_WEIGHT,
    line_width=LINE_WIDTH,
    min_blob_px=MIN_BLOB_PX,
    wall_borders=WALL_BORDERS,
    no_margin_areas=NO_MARGIN_AREAS,
):
    """Load a map and prepare it for A*.

    Steps: remove painted lines and noise, add the chosen map edges as walls,
    inflate the walls by the car half-width + margin (except inside
    no_margin_areas), build the centre cost and find the main drivable area.
    """
    raw, res, origin = load_map(yaml_path)
    raw = remove_thin_lines(raw, line_width)
    raw = remove_small_blobs(raw, min_blob_px)
    if "left" in wall_borders:
        raw[:, 0] = True
    if "right" in wall_borders:
        raw[:, -1] = True
    if "bottom" in wall_borders:
        raw[0, :] = True
    if "top" in wall_borders:
        raw[-1, :] = True
    source = raw.copy()
    for x0, y0, x1, y1 in no_margin_areas:
        source[y0:y1, x0:x1] = False
    blocked = inflate(source, (half_width + margin) / res) | raw
    cost = centre_cost_map(blocked, centre_dist / res, centre_weight)
    main_free = largest_free_region(~blocked)
    return PreparedMap(raw, blocked, cost, main_free, res, origin)


def straight_start(prepared, start_xy, yaw, length):
    """Return points on a straight line from start_xy along yaw, or None.

    The points are one map cell apart and end `length` metres ahead of the
    car. None is returned if any point after the first cell is not on the
    main drivable area (for example when the car faces a wall).
    """
    res, origin = prepared.resolution, prepared.origin
    height, width = prepared.main_free.shape
    n = max(1, int(round(length / res)))
    dx, dy = math.cos(yaw), math.sin(yaw)
    points = []
    for i in range(n + 1):
        x = start_xy[0] + dx * i * res
        y = start_xy[1] + dy * i * res
        if i > 0:
            row, col = m_to_px(x, y, res, origin)
            if not (0 <= row < height and 0 <= col < width):
                return None
            if not prepared.main_free[row, col]:
                return None
        points.append((float(x), float(y)))
    return points


def heading_change(points, yaw, look=0.3):
    """Return how much (rad) the first `look` metres of points turn away from yaw."""
    x0, y0 = points[0]
    for x, y in points[1:]:
        if math.hypot(x - x0, y - y0) >= look:
            diff = math.atan2(y - y0, x - x0) - yaw
            return abs(math.atan2(math.sin(diff), math.cos(diff)))
    return 0.0


def plan_path(
    prepared, start_xy, goal_xy, start_yaw=None, start_straight=0.0, max_turn=2.0
):
    """Plan an A* path from start_xy to goal_xy (metres, map frame).

    A start or goal that is not drivable is moved to the nearest drivable
    cell first. The first point of the path is the exact start position.

    If start_yaw (rad) and start_straight (m) are given, the path first goes
    start_straight metres straight ahead in the direction the car faces and
    A* plans from there. This is skipped (normal planning) when the straight
    piece leaves the road, or when the path after it would turn back by more
    than max_turn rad (about 115 deg), for example a goal behind the car.

    Return (list of (x, y) or None, info). info["moved"] holds how far start
    and goal were moved in metres, info["length"] the path length in metres,
    info["straight_start"] whether the straight start piece was used.
    """
    if start_yaw is not None and start_straight > 0.0:
        straight = straight_start(prepared, start_xy, start_yaw, start_straight)
        if straight is not None:
            rest, info = _plan(prepared, straight[-1], goal_xy)
            if rest is not None and heading_change(rest, start_yaw) <= max_turn:
                xy = straight + rest[1:]
                info["moved"][0] = 0.0
                info["length"] = _length(xy)
                info["straight_start"] = True
                return xy, info

    xy, info = _plan(prepared, start_xy, goal_xy)
    info["straight_start"] = False
    return xy, info


def _length(xy):
    """Return the length of a polyline in metres."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(xy, xy[1:]))


def _plan(prepared, start_xy, goal_xy):
    """Run A* from start_xy to goal_xy in metres (see plan_path)."""
    res, origin = prepared.resolution, prepared.origin
    drivable = np.argwhere(prepared.main_free)
    info = {"moved": [0.0, 0.0], "length": 0.0, "cells": None}
    if drivable.size == 0:
        return None, info

    height, width = prepared.blocked.shape
    cells = []
    for i, (x, y) in enumerate((start_xy, goal_xy)):
        row, col = m_to_px(x, y, res, origin)
        cell = (min(max(row, 0), height - 1), min(max(col, 0), width - 1))
        if not prepared.main_free[cell]:
            cell, _ = nearest_drivable(cell, drivable)
        cx, cy = px_to_m(cell, res, origin)
        info["moved"][i] = math.hypot(cx - x, cy - y)
        cells.append(cell)

    path, info["expanded"] = astar(prepared.blocked, cells[0], cells[1], prepared.cost)
    info["cells"] = path
    if path is None:
        return None, info

    xy = [px_to_m(cell, res, origin) for cell in path]
    xy[0] = (float(start_xy[0]), float(start_xy[1]))  # start exactly at the car
    info["length"] = _length(xy)
    return xy, info
