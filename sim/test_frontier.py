import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from frontier import (distance_field, frontier_closed, frontier_clusters, frontier_remaining,
                      frontier_target_cells, initial_turn, path_from_predecessors, select_frontier,
                      standoff_path)


def test_distance_field_straight_and_wall():
    grid = np.zeros((5, 5), dtype=np.uint8)
    dist = distance_field(grid, (0, 0))
    assert dist[0, 4] == pytest.approx(4.0)
    assert dist[4, 4] == pytest.approx(4 * 2 ** 0.5)

    grid[:, 2] = 1
    dist = distance_field(grid, (0, 0))
    assert np.isinf(dist[0, 4])


def test_distance_field_path_respects_blocked_corner():
    grid = np.zeros((3, 3), dtype=np.uint8)
    grid[0, 1] = 1
    dist, predecessors = distance_field(grid, (0, 0), return_predecessors=True)

    assert dist[1, 1] == pytest.approx(2.0)
    assert path_from_predecessors(predecessors, (0, 0), (1, 1)) == [(0, 0), (1, 0), (1, 1)]
    assert path_from_predecessors(predecessors, (0, 0), (0, 1)) == []


def test_clusters_drop_small():
    data = np.zeros((20, 20), dtype=int)
    data[:, 0] = data[:, 19] = data[19, :] = 100  # walls: grid edges are not frontier
    data[0, :] = -1
    data[10, 19] = -1
    reachable = np.ones_like(data, dtype=bool)

    clusters = frontier_clusters(data, reachable, min_size=10)

    assert len(clusters) == 1
    assert np.all(clusters[0][:, 0] == 1)


def _cluster(row, n):
    return np.array([(row, c) for c in range(n)])


def test_select_prefers_big_close():
    a, b = _cluster(0, 20), _cluster(5, 12)
    dist = np.full((10, 30), np.inf)
    dist[0, :20] = 10.0
    dist[5, :12] = 2.0

    idx, cell = select_frontier([a, b], dist, 0.05, 1.0, [], 0.5)
    assert idx == 0  # 20/1.5 > 12/1.1
    assert dist[cell] == 10.0

    dist[0, :20] = 100.0
    idx, _ = select_frontier([a, b], dist, 0.05, 1.0, [], 0.5)
    assert idx == 1


def test_select_nearest_prefers_shorter_path_over_cluster_size():
    far, near = _cluster(0, 40), _cluster(1, 10)
    dist = np.full((2, 40), np.inf)
    dist[0, :40] = 80.0  # 4 m
    dist[1, :10] = 45.0
    dist[1, 3] = 44.0   # 2.2 m

    assert select_frontier([far, near], dist, 0.05, 1.0, [], 0.5, min_dist=2.0) == (0, (0, 0))
    assert select_frontier([far, near], dist, 0.05, 1.0, [], 0.5, min_dist=2.0,
                           prefer_nearest=True) == (1, (1, 3))


def test_select_nearest_prefers_larger_cluster_at_equal_distance():
    small, large = _cluster(0, 10), _cluster(1, 20)
    dist = np.full((2, 20), 50.0)

    assert select_frontier([small, large], dist, 0.05, 1.0, [], 0.5,
                           prefer_nearest=True) == (1, (1, 0))


def test_select_nearest_avoids_turning_back_for_slightly_shorter_route():
    grid = np.zeros((1, 10), dtype=np.uint8)
    start = (0, 4)
    behind, ahead = (0, 0), (0, 9)
    clusters = [np.array([behind]), np.array([ahead])]
    resolution = 0.5
    dist, predecessors = distance_field(grid, start, return_predecessors=True)

    def turn_cost(cell):
        path = path_from_predecessors(predecessors, start, cell)
        return (0.08 / 0.3) * initial_turn(path, 0.0, resolution, 0.0)

    assert select_frontier(clusters, dist, resolution, 1.0, [], 0.5,
                           prefer_nearest=True) == (0, behind)
    assert select_frontier(clusters, dist, resolution, 1.0, [], 0.5,
                           prefer_nearest=True, turn_cost=turn_cost) == (1, ahead)


@pytest.mark.parametrize('prefer_nearest', [False, True])
def test_select_skips_blacklist_and_inf(prefer_nearest):
    a = _cluster(0, 12)
    dist = np.full((10, 30), np.inf)
    dist[0, :12] = 5.0
    dist[0, 0] = 1.0  # nearest cell of the cluster
    assert select_frontier([a], dist, 0.05, 1.0, [(0, 5)], 0.5,
                           prefer_nearest=prefer_nearest) is None  # 0.25 m away

    dist_inf = np.full((10, 30), np.inf)
    assert select_frontier([a], dist_inf, 0.05, 1.0, [], 0.5,
                           prefer_nearest=prefer_nearest) is None


@pytest.mark.parametrize('prefer_nearest', [False, True])
def test_select_ignores_cells_closer_than_min_dist(prefer_nearest):
    # one big cluster whose nearest cell touches the robot (sensor shadow), farther part at 1.5 m
    a = _cluster(0, 30)
    dist = np.full((10, 30), np.inf)
    dist[0, :] = 30.0       # 1.5 m
    dist[0, 0] = 1.0        # 0.05 m — right next to the robot
    idx, cell = select_frontier([a], dist, 0.05, 1.0, [], 0.5, min_dist=1.0,
                                prefer_nearest=prefer_nearest)
    assert idx == 0
    assert dist[cell] == 30.0


@pytest.mark.parametrize('prefer_nearest', [False, True])
def test_select_falls_back_when_all_cells_close(prefer_nearest):
    far, near = _cluster(0, 30), _cluster(1, 10)
    dist = np.full((10, 30), np.inf)
    dist[0, :30] = 12.0     # 0.6 m
    dist[1, :10] = 4.0      # 0.2 m
    choice = select_frontier([far, near], dist, 0.05, 1.0, [], 0.5, min_dist=1.0,
                             prefer_nearest=prefer_nearest)
    assert choice == ((1, (1, 0)) if prefer_nearest else (0, (0, 0)))


def test_standoff_path():
    path = [(i * 0.05, 0.0) for i in range(61)]  # 0..3 m
    cut, truncated = standoff_path(path, 1.0)
    assert truncated is True
    assert cut[-1][0] == pytest.approx(2.0, abs=0.05)

    short = [(i * 0.05, 0.0) for i in range(25)]  # 1.2 m
    same, truncated = standoff_path(short, 1.0)
    assert truncated is False
    assert same == short


def test_frontier_remaining_out_of_bounds():
    data = np.zeros((5, 5), dtype=int)
    data[0, :] = -1
    cells = np.array([(1, 1), (1, 2), (50, 50), (-1, 0)])
    assert frontier_remaining(data, cells) == 2


def test_select_blacklist_skips_only_nearby_cells():
    # long cluster blacklisted at its near end: the far part must still be chosen
    a = _cluster(0, 40)
    dist = np.full((10, 40), np.inf)
    dist[0, :] = np.arange(40) + 1.0
    idx, cell = select_frontier([a], dist, 0.05, 1.0, [(0, 0)], 0.5)
    assert idx == 0
    assert cell[1] > 10  # more than 0.5 m (10 cells) from the blacklisted spot


def test_frontier_target_cells_keeps_area_around_target():
    cells = _cluster(0, 100)
    near = frontier_target_cells(cells, (0, 50), radius_cells=5)
    assert len(near) == 11
    assert near[:, 1].min() == 45 and near[:, 1].max() == 55


def test_frontier_closed_uses_fraction_of_target_cells():
    data = np.zeros((5, 12), dtype=int)
    data[:, 0] = data[:, 11] = data[4, :] = 100           # walls: grid edges are not frontier
    data[0, 1:11] = -1
    cells = np.array([(1, c) for c in range(1, 11)])
    assert frontier_closed(data, cells) is False          # 10/10 still frontier
    data[0, 1:10] = 0                                      # 2 of 10 left (< 30%)
    assert frontier_closed(data, cells) is True
    assert frontier_closed(data, np.empty((0, 2), dtype=int)) is True


def test_free_cells_on_map_border_are_frontier():
    # SLAM map bounds come only from obstacle hits: beyond the grid edge is unexplored
    data = np.zeros((10, 10), dtype=int)
    reachable = np.ones_like(data, dtype=bool)
    clusters = frontier_clusters(data, reachable, min_size=10)
    assert len(clusters) == 1
    assert len(clusters[0]) == 36  # whole border ring of a 10x10 grid
    data[0, :] = 100               # a wall along the top edge is not a frontier
    cells = frontier_clusters(data, reachable, min_size=1)[0]
    assert not np.any(cells[:, 0] == 0)
