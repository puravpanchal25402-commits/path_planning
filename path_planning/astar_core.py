"""Grid A* search and grid helpers for path planning.

This module has no ROS dependency, so it can be used by the ROS 2 node as well
as by offline tools and tests.
"""

import heapq
import math

import numpy as np

SQRT2 = math.sqrt(2.0)

# (d_row, d_col, step_cost) for an 8-connected grid
NEIGHBORS = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, SQRT2),
    (1, -1, SQRT2),
    (-1, 1, SQRT2),
    (-1, -1, SQRT2),
]


def occupancy_to_blocked(
    data, width, height, occ_threshold=65, unknown_is_blocked=True
):
    """Convert OccupancyGrid data (-1..100) to a boolean array [row=y, col=x]."""
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    blocked = grid >= occ_threshold
    if unknown_is_blocked:
        blocked |= grid < 0
    return blocked


def inflate(blocked, radius_cells):
    """Grow obstacles by a disk of radius_cells (car half-width + margin)."""
    r = int(math.ceil(radius_cells))
    if r <= 0:
        return blocked.copy()
    height, width = blocked.shape
    padded = np.pad(blocked, r, constant_values=False)
    out = np.zeros_like(blocked)
    for dy in range(-r, r + 1):
        y0 = r + dy
        y1 = y0 + height
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                x0 = r + dx
                x1 = x0 + width
                out |= padded[y0:y1, x0:x1]
    return out


def centre_cost_map(blocked, pref_dist_cells, weight):
    """Return extra cost for cells close to walls, so A* prefers the road centre.

    A free cell at distance d (in cells) from the nearest blocked cell gets
    weight * (P - d + 1) / P if d <= P (P = pref_dist_cells), else 0.
    Cells next to a wall cost (1 + weight) per step, cells far away cost 1.
    Narrow roads stay drivable (only more expensive), so nothing is cut off.
    """
    p = int(math.ceil(pref_dist_cells))
    cost = np.zeros(blocked.shape, dtype=np.float32)
    if p <= 0 or weight <= 0:
        return cost
    grown = blocked.copy()
    for d in range(1, p + 1):
        # one-cell dilation (4-neighbourhood): 'g' covers all cells within d
        g = grown.copy()
        g[1:, :] |= grown[:-1, :]
        g[:-1, :] |= grown[1:, :]
        g[:, 1:] |= grown[:, :-1]
        g[:, :-1] |= grown[:, 1:]
        ring = g & ~grown  # cells at distance exactly d
        cost[ring] = weight * (p - d + 1) / p
        grown = g
    cost[blocked] = 0.0
    return cost


def astar(blocked, start, goal, cost_map=None):
    """Run A* on a boolean grid. start and goal are (row, col).

    cost_map (optional) is an extra cost per cell (e.g. from centre_cost_map).
    A step into cell n costs step_length * (1 + cost_map[n]), so the
    heuristic stays admissible.

    Return (path as a list of (row, col) or None, number of expanded cells).

    The grid is stored as flat Python lists (index = row * width + col),
    which is several times faster in pure Python than NumPy item access.
    """
    height, width = blocked.shape
    for name, (r, c) in (("start", start), ("goal", goal)):
        if not (0 <= r < height and 0 <= c < width):
            raise ValueError(f"{name} {r, c} is outside the map")
    if blocked[start] or blocked[goal]:
        return None, 0

    blk = blocked.ravel().tolist()
    extra = (cost_map.ravel() + 1.0).tolist() if cost_map is not None else None
    gr, gc = goal
    s_idx, g_idx = start[0] * width + start[1], gr * width + gc

    inf = math.inf
    g_cost = {s_idx: 0.0}  # only touched cells are stored
    parent = {s_idx: -1}
    closed = bytearray(height * width)
    hypot = math.hypot
    push, pop = heapq.heappush, heapq.heappop
    open_heap = [(hypot(start[0] - gr, start[1] - gc), 0.0, s_idx)]
    expanded = 0

    while open_heap:
        _, g, cur = pop(open_heap)
        if closed[cur]:
            continue  # outdated heap entry
        if cur == g_idx:  # goal reached: follow the parents back
            path = []
            while cur != -1:
                path.append(divmod(cur, width))
                cur = parent[cur]
            return path[::-1], expanded
        closed[cur] = 1
        expanded += 1

        r, c = divmod(cur, width)
        for dr, dc, step in NEIGHBORS:
            nr, nc = r + dr, c + dc
            if nr < 0 or nr >= height or nc < 0 or nc >= width:
                continue
            nxt = nr * width + nc
            if blk[nxt] or closed[nxt]:
                continue
            # no corner cutting through obstacles on diagonal moves
            if dr and dc and (blk[(r + dr) * width + c] or blk[r * width + c + dc]):
                continue
            ng = g + (step * extra[nxt] if extra is not None else step)
            if ng < g_cost.get(nxt, inf):
                g_cost[nxt] = ng
                parent[nxt] = cur
                push(open_heap, (ng + hypot(nr - gr, nc - gc), ng, nxt))
    return None, expanded


def path_is_collision_free(path, blocked_inflated):
    """Return True if no cell of the path is blocked."""
    return all(not blocked_inflated[r, c] for r, c in path)


def stamp_disk(grid, row, col, radius_cells):
    """Mark a filled disk as blocked (for dynamic obstacles), clipped to the map."""
    height, width = grid.shape
    r = int(math.ceil(radius_cells))
    r0, r1 = max(row - r, 0), min(row + r + 1, height)
    c0, c1 = max(col - r, 0), min(col + r + 1, width)
    if r0 >= r1 or c0 >= c1:
        return
    yy, xx = np.ogrid[r0:r1, c0:c1]
    grid[r0:r1, c0:c1] |= (yy - row) ** 2 + (xx - col) ** 2 <= radius_cells**2
