import math

import numpy as np
from scipy.interpolate import RBFInterpolator
from scipy.spatial import cKDTree


def select_target(scan_ids, ssids, bssids, rssis, target_ssid='', target_bssid=''):
    scan_ids = np.asarray(scan_ids)
    rssis = np.asarray(rssis, dtype=float)
    if target_bssid:
        match = np.array([b.lower() == target_bssid.lower() for b in bssids], dtype=bool)
    elif target_ssid:
        match = np.array([s == target_ssid for s in ssids], dtype=bool)
    else:
        return np.zeros(len(rssis), dtype=bool)
    keep = np.zeros(len(rssis), dtype=bool)
    best = {}
    for i in np.flatnonzero(match):
        sid = scan_ids[i]
        if sid not in best or rssis[i] > rssis[best[sid]]:
            best[sid] = i
    keep[list(best.values())] = True
    return keep

def bin_points(xs, ys, rs, cell):
    xs, ys, rs = (np.asarray(a, dtype=float) for a in (xs, ys, rs))
    if xs.size == 0:
        return xs, ys, rs
    keys = np.stack([np.floor(xs / cell), np.floor(ys / cell)], axis=1)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    n = np.bincount(inv)
    return (np.bincount(inv, xs) / n, np.bincount(inv, ys) / n, np.bincount(inv, rs) / n)

def limit_points(xs, ys, rs, cell, max_points):
    bx, by, br = bin_points(xs, ys, rs, cell)
    while max_points > 0 and len(bx) > max_points:
        cell *= 1.25
        bx, by, br = bin_points(xs, ys, rs, cell)
    return bx, by, br, cell

def grid_geometry(xs, ys, res, mask_radius, map_info=None):
    if res <= 0:
        res = map_info['res'] if map_info is not None else 0.2
    xmin, xmax = xs.min() - mask_radius, xs.max() + mask_radius
    ymin, ymax = ys.min() - mask_radius, ys.max() + mask_radius
    if map_info is not None:
        ox, oy = map_info['ox'], map_info['oy']
        xmin = min(xmin, ox)
        ymin = min(ymin, oy)
        xmax = max(xmax, ox + map_info['width'] * map_info['res'] - 1e-6)
        ymax = max(ymax, oy + map_info['height'] * map_info['res'] - 1e-6)
    c0, c1 = math.floor(xmin / res), math.floor(xmax / res)
    r0, r1 = math.floor(ymin / res), math.floor(ymax / res)
    return c0 * res, r0 * res, res, c1 - c0 + 1, r1 - r0 + 1

def map_unknown_mask(cx, cy, map_info, map_grid):
    ix = np.floor((cx - map_info['ox']) / map_info['res']).astype(int)
    iy = np.floor((cy - map_info['oy']) / map_info['res']).astype(int)
    inside = (ix >= 0) & (ix < map_info['width']) & (iy >= 0) & (iy < map_info['height'])
    unknown = np.ones(cx.shape, dtype=bool)
    unknown[inside] = map_grid[iy[inside], ix[inside]] < 0
    return unknown

def compute_heatmap(xs, ys, rs, *, resolution, min_rssi, max_rssi, mask_radius, map_info=None, map_grid=None, mask_unknown_map=True, rbf_function='linear', rbf_smooth=0.5, clip_to_measured=True):
    x0, y0, res, width, height = grid_geometry(xs, ys, resolution, mask_radius, map_info)
    cx = x0 + (np.arange(width) + 0.5) * res
    cy = y0 + (np.arange(height) + 0.5) * res
    gx, gy = np.meshgrid(cx, cy)
    qx_all, qy_all = gx.ravel(), gy.ravel()

    dist, _ = cKDTree(np.column_stack([xs, ys])).query(
        np.column_stack([qx_all, qy_all]), distance_upper_bound=mask_radius)
    valid = np.isfinite(dist)
    if mask_unknown_map and map_info is not None and map_grid is not None:
        valid &= ~map_unknown_mask(qx_all, qy_all, map_info, map_grid)

    data = np.zeros(width * height, dtype=np.int8)
    dbm = np.full(width * height, np.nan)
    if valid.any():
        # Globalna interpolacja RBF; liczbę punktów ogranicza wcześniej limit_points().
        rbf = RBFInterpolator(np.column_stack([xs, ys]), rs, kernel=rbf_function, smoothing=rbf_smooth)
        q = np.column_stack([qx_all[valid], qy_all[valid]])
        vals = np.concatenate([rbf(q[i:i + 20000]) for i in range(0, len(q), 20000)])
        if clip_to_measured:
            vals = np.clip(vals, rs.min(), rs.max())
        data[valid] = rssi_to_cell(vals, min_rssi, max_rssi)
        dbm[valid] = vals
    return data, (x0, y0, res, width, height), int(valid.sum()), dbm

# paleta kolorów
_HEAT = np.array([
    [0.20, 0.30, 0.95],   # niebieski
    [0.10, 0.75, 0.95],   # cyjan
    [0.15, 0.85, 0.35],   # zielony
    [0.98, 0.90, 0.15],   # żółty
    [1.00, 0.55, 0.10],   # pomarańczowy
    [0.95, 0.15, 0.10]])  # czerwony

def heat_colors(t):
    t = np.clip(np.asarray(t, dtype=float), 0.0, 1.0) * (len(_HEAT) - 1)
    i = np.minimum(np.floor(t).astype(int), len(_HEAT) - 2)
    f = (t - i)[..., None]
    return _HEAT[i] * (1 - f) + _HEAT[i + 1] * f

def color_range(rs, mode, min_rssi, max_rssi, min_span=6.0):
    if mode != 'auto' or len(rs) == 0:
        return min_rssi, max_rssi
    lo, hi = float(np.min(rs)), float(np.max(rs))
    if hi - lo < min_span:
        mid = (lo + hi) / 2
        lo, hi = mid - min_span / 2, mid + min_span / 2
    return lo, hi

def rssi_to_cell(rssi, min_rssi, max_rssi):
    level = (np.clip(rssi, min_rssi, max_rssi) - min_rssi) / max(max_rssi - min_rssi, 1e-6)
    return (1 + np.rint(97 * level)).astype(np.int8)
