import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from free_space_map import FreeCanvas, merge_maps

RES = 0.05


def test_no_return_ray_marks_free_up_to_free_range():
    canvas = FreeCanvas(size_m=10.0, resolution=RES)   # centred on (0, 0)
    canvas.trace(0.0, 0.0, 0.0, [math.inf], angle_min=0.0, angle_inc=0.1,
                 range_min=0.12, free_range=1.0)
    assert canvas.is_free(0.5, 0.0)
    assert canvas.is_free(0.95, 0.0)
    assert not canvas.is_free(1.2, 0.0)                 # beyond free_range
    assert not canvas.is_free(0.5, 0.5)                 # off the ray


def test_hit_ray_stops_before_obstacle():
    canvas = FreeCanvas(size_m=10.0, resolution=RES)
    canvas.trace(0.0, 0.0, math.pi / 2, [0.825], angle_min=0.0, angle_inc=0.1,
                 range_min=0.12, free_range=1.9)     # robot faces +y, ray along +y
    assert canvas.is_free(0.0, 0.6)
    assert not canvas.is_free(0.0, 0.825)               # the obstacle cell itself (cell centre)
    assert not canvas.is_free(0.0, 1.0)                 # behind the obstacle


def test_merge_extends_slam_map_with_free_cells():
    slam = np.full((4, 4), -1, dtype=np.int8)            # 0.2 m map at origin (0, 0)
    slam[1, 1] = 100
    slam[2, 2] = 0
    canvas = FreeCanvas(size_m=10.0, resolution=RES)
    canvas.free[canvas.index(-0.5, 0.075)] = True        # free cell left of the SLAM map
    canvas.free[canvas.index(0.075, 0.075)] = True       # free mark on the SLAM obstacle

    data, origin = merge_maps(slam, (0.0, 0.0), RES, canvas)

    def at(x, y):
        c = int(math.floor((x - origin[0]) / RES))
        r = int(math.floor((y - origin[1]) / RES))
        return data[r, c]

    assert origin[0] <= -0.5 and origin[1] <= 0.0
    assert at(-0.475, 0.075) == 0                         # extended free space
    assert at(0.075, 0.075) == 100                        # SLAM obstacle wins over free mark
    assert at(0.125, 0.125) == 0                          # SLAM free kept
    assert at(0.175, 0.025) == -1                         # unknown stays unknown


def test_merge_without_free_cells_returns_slam_map():
    slam = np.zeros((3, 5), dtype=np.int8)
    canvas = FreeCanvas(size_m=10.0, resolution=RES)
    data, origin = merge_maps(slam, (1.0, -2.0), RES, canvas)
    assert data.shape == (3, 5)
    assert origin == (1.0, -2.0)
