'''Frontier selection for exploration: utility = cluster size / (path distance + bias).'''
import math
from heapq import heappop, heappush

import numpy as np
from scipy.ndimage import binary_dilation, label

from astar import get_neighbors

EIGHT = np.ones((3, 3), dtype=bool)


def distance_field(grid_map, start):
    '''Dijkstra path distance in cells from start over free cells (grid_map == 0); inf if unreachable.'''
    rows, cols = grid_map.shape
    dist = np.full((rows, cols), np.inf)
    row, col = int(start[0]), int(start[1])
    if not (0 <= row < rows and 0 <= col < cols) or grid_map[row, col] != 0:
        return dist
    dist[row, col] = 0.0
    pending = [(0.0, (row, col))]
    while pending:
        cost, current = heappop(pending)
        if cost > dist[current]:
            continue
        neighbors, distances = get_neighbors(current, grid_map, rows, cols)
        for neighbor, step in zip(neighbors, distances):
            candidate = cost + step
            if candidate < dist[neighbor]:
                dist[neighbor] = candidate
                heappush(pending, (candidate, neighbor))
    return dist


def frontier_mask(data):
    '''Free cells with at least one unknown 8-neighbour; cells outside the grid count as unknown.

    slam_toolbox sizes the map from obstacle hits only, so with a short LIDAR open space beyond
    the grid edge is unexplored even though the edge cells themselves are free.
    '''
    unknown = np.pad(data == -1, 1, constant_values=True)
    return (data == 0) & binary_dilation(unknown, structure=EIGHT)[1:-1, 1:-1]


def frontier_clusters(data, reachable, min_size):
    '''Connected (8) groups of reachable frontier cells; groups smaller than min_size are dropped.'''
    labels, count = label(frontier_mask(data) & reachable, structure=EIGHT)
    clusters = []
    for i in range(1, count + 1):
        cells = np.argwhere(labels == i)
        if len(cells) >= min_size:
            clusters.append(cells)
    return clusters


def select_frontier(clusters, dist, resolution, bias, blacklist, blacklist_radius, min_dist=0.0):
    '''Best cluster by size / (path distance [m] + bias). Returns (index, nearest cell) or None.

    Cells closer than min_dist [m] are skipped: the robot already sees them, and frontier cells
    right next to it are usually sensor shadows that only close once it moves. If nothing is
    left beyond min_dist, the close cells are used after all.
    '''
    choice = _select(clusters, dist, resolution, bias, blacklist, blacklist_radius, min_dist)
    if choice is None and min_dist > 0.0:
        choice = _select(clusters, dist, resolution, bias, blacklist, blacklist_radius, 0.0)
    return choice


def _select(clusters, dist, resolution, bias, blacklist, blacklist_radius, min_dist):
    best = None
    for i, cells in enumerate(clusters):
        cell_dists = dist[cells[:, 0], cells[:, 1]].copy()
        cell_dists[cell_dists * resolution < min_dist] = np.inf
        for r, c in blacklist:  # only cells around a blacklisted spot are skipped, not the cluster
            near = np.hypot(cells[:, 0] - r, cells[:, 1] - c) * resolution <= blacklist_radius
            cell_dists[near] = np.inf
        j = int(np.argmin(cell_dists))
        if not math.isfinite(cell_dists[j]):
            continue
        nearest = (int(cells[j, 0]), int(cells[j, 1]))
        score = len(cells) / (cell_dists[j] * resolution + bias)
        if best is None or score > best[0]:
            best = (score, i, nearest)
    return None if best is None else (best[1], best[2])


MIN_DRIVE = 0.3  # [m] paths up to standoff + MIN_DRIVE are driven to the end


def standoff_path(path, standoff, min_drive=MIN_DRIVE):
    '''Cut the path so the robot stops `standoff` metres (along the path) before its end.'''
    if len(path) < 2:
        return path, False
    steps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])]
    if sum(steps) <= standoff + min_drive:
        return path, False
    remaining = 0.0
    end = len(path) - 1
    while end > 0 and remaining + steps[end - 1] <= standoff + 1e-9:
        remaining += steps[end - 1]
        end -= 1
    if remaining < standoff - 1e-9 and end > 0:
        end -= 1  # keep at least `standoff` between the stop point and the frontier
    return path[:end + 1], True


def frontier_remaining(data, cells):
    '''How many of `cells` are still frontier cells in `data`; cells outside the grid do not count.'''
    if cells is None or len(cells) == 0:
        return 0
    rows, cols = data.shape
    inside = (cells[:, 0] >= 0) & (cells[:, 0] < rows) & (cells[:, 1] >= 0) & (cells[:, 1] < cols)
    cells = cells[inside]
    if len(cells) == 0:
        return 0
    return int(np.count_nonzero(frontier_mask(data)[cells[:, 0], cells[:, 1]]))


def frontier_target_cells(cells, target, radius_cells):
    '''Cluster cells within radius_cells of the target cell: the area the robot is actually sent to.'''
    near = np.hypot(cells[:, 0] - target[0], cells[:, 1] - target[1]) <= radius_cells
    return cells[near]


def frontier_closed(data, cells, fraction=0.3):
    '''True when less than `fraction` of `cells` are still frontier (or nothing is left to check).'''
    if cells is None or len(cells) == 0:
        return True
    return frontier_remaining(data, cells) < fraction * len(cells)
