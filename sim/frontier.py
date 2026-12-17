'''Frontier selection using cluster utility or shortest path distance.'''
import math

import numpy as np
from scipy.ndimage import binary_dilation, label
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

EIGHT = np.ones((3, 3), dtype=bool)


def distance_field(grid_map, start, *, return_predecessors=False):
    '''Shortest path lengths in cells, with an optional grid of flat predecessor indices.'''
    rows, cols = grid_map.shape
    row, col = int(start[0]), int(start[1])
    if not (0 <= row < rows and 0 <= col < cols) or grid_map[row, col] != 0:
        distances = np.full(grid_map.shape, np.inf)
        return (distances, np.full(grid_map.shape, -1)) if return_predecessors else distances

    free = grid_map == 0
    cells = np.arange(grid_map.size, dtype=np.int32).reshape(grid_map.shape)
    vertical = free[:-1] & free[1:]
    horizontal = free[:, :-1] & free[:, 1:]
    diagonal = vertical[:, :-1] & vertical[:, 1:]  # all four cells must be free
    starts = np.concatenate((cells[:-1][vertical], cells[:, :-1][horizontal],
                             cells[:-1, :-1][diagonal], cells[:-1, 1:][diagonal]))
    ends = np.concatenate((cells[1:][vertical], cells[:, 1:][horizontal],
                           cells[1:, 1:][diagonal], cells[1:, :-1][diagonal]))
    weights = np.ones(len(starts))
    weights[np.count_nonzero(vertical) + np.count_nonzero(horizontal):] = math.sqrt(2)
    graph = csr_matrix((weights, (starts, ends)), shape=(grid_map.size, grid_map.size))
    result = dijkstra(graph, directed=False, indices=row * cols + col,
                      return_predecessors=return_predecessors)
    if return_predecessors:
        distances, predecessors = result
        return distances.reshape(grid_map.shape), predecessors.reshape(grid_map.shape)
    return result.reshape(grid_map.shape)


def path_from_predecessors(predecessors, start, target):
    path = [target]
    while target != start:
        previous = int(predecessors[target])
        if previous < 0:
            return []
        target = divmod(previous, predecessors.shape[1])
        path.append(target)
    return path[::-1]


def initial_turn(path, heading, resolution, map_yaw):
    '''Angle to the first 0.3 m of a grid path in the map frame.'''
    if len(path) < 2:
        return 0.0
    start_row, start_col = path[0]
    distance = 0.0
    for previous, point in zip(path, path[1:]):
        distance += math.dist(previous, point) * resolution
        if distance >= 0.3:
            break
    row, col = point
    direction = math.atan2(row - start_row, col - start_col) + map_yaw
    return abs(math.remainder(direction - heading, math.tau))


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


def select_frontier(clusters, dist, resolution, bias, blacklist, blacklist_radius, min_dist=0.0,
                    *, prefer_nearest=False, turn_cost=None):
    choice = _select(clusters, dist, resolution, bias, blacklist, blacklist_radius,
                     min_dist, prefer_nearest, turn_cost)
    if choice is None and min_dist > 0.0:
        choice = _select(clusters, dist, resolution, bias, blacklist, blacklist_radius,
                         0.0, prefer_nearest, turn_cost)
    return choice


def _select(clusters, dist, resolution, bias, blacklist, blacklist_radius, min_dist,
            prefer_nearest, turn_cost):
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
        distance = cell_dists[j] * resolution
        if prefer_nearest:
            cost = distance + (turn_cost(nearest) if turn_cost is not None else 0.0)
            rank = (-cost, len(cells))
        else:
            rank = (len(cells) / (distance + bias),)
        if best is None or rank > best[0]:
            best = (rank, i, nearest)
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
