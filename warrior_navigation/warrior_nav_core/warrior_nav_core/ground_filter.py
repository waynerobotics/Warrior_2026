"""Ground rejection from robot-frame lidar returns, independent of simulator truth.

A bounded RANSAC fit estimates the nearby road plane. Low-return radial
profiles then follow gentle curvature with bounded grade changes, preventing
the far side of a depression from becoming a solid costmap obstacle ring.
This is not a traversability classifier for steep terrain or overhangs.

Both stages are vectorized: every ``np.linalg`` call is batched, and the
per-sector radial statistics come from one sort instead of a full-cloud mask
per (sector, range bin). Small LAPACK calls are expensive with the
OpenMP-threaded BLAS on the Jetson (~1 ms per 3x3 det/solve), so the RANSAC
makes two batched calls instead of up to 144 single ones.
"""
import math

import numpy as np

RANSAC_ITERATIONS = 72
SECTORS = 36
RADIAL_BIN_M = .5
GROUND_QUANTILE = .15
# Upper quantile of a cell; its spread above GROUND_QUANTILE measures flatness.
SPREAD_QUANTILE = .85
# Steepest grade a radial profile may follow as road (18% ~ 10 deg). The IGVC
# start/finish ramp is ~14%; drum and wall faces are near vertical.
MAX_GRADE = .18
# Largest 15th-85th percentile height spread a 0.5 m cell may have and still be
# a road surface (0.5 m at MAX_GRADE is 9 cm, plus lidar noise).
MAX_CELL_SPREAD = .12


def _solve_planes(triples):
    """
    Fit z=a*x+b*y+c through each (K,3,3) point triple in closed form.

    Returns (determinant of [x y 1], planes (K,3)); planes are NaN where the
    triple is degenerate. Cramer's rule avoids per-matrix LAPACK calls.
    """
    x, y, z = triples[..., 0], triples[..., 1], triples[..., 2]
    # Cofactors of the [x y 1] matrix's third column, reused by all three solves.
    c0 = x[:, 1]*y[:, 2] - x[:, 2]*y[:, 1]
    c1 = x[:, 2]*y[:, 0] - x[:, 0]*y[:, 2]
    c2 = x[:, 0]*y[:, 1] - x[:, 1]*y[:, 0]
    determinant = c0 + c1 + c2
    a = z[:, 0]*(y[:, 1] - y[:, 2]) + z[:, 1]*(y[:, 2] - y[:, 0]) + z[:, 2]*(y[:, 0] - y[:, 1])
    b = z[:, 0]*(x[:, 2] - x[:, 1]) + z[:, 1]*(x[:, 0] - x[:, 2]) + z[:, 2]*(x[:, 1] - x[:, 0])
    c = z[:, 0]*c0 + z[:, 1]*c1 + z[:, 2]*c2
    with np.errstate(divide='ignore', invalid='ignore'):
        planes = np.column_stack((a, b, c)) / determinant[:, np.newaxis]
    planes[determinant == 0] = np.nan
    return determinant, planes


def estimate_ground_plane(points, *, ground_height=0.0, fit_radius=6.0):
    """Return (a,b,c) for z=a*x+b*y+c in an upright robot frame.

``ground_height`` is the nominal road z in this frame (0 for base_footprint).
The fit never uses an elevation map or simulated robot pose. Insufficient or
implausible returns fall back to the nominal horizontal ground plane.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    radius = np.linalg.norm(points[:, :2], axis=1)
    candidate = points[np.isfinite(points).all(axis=1) & (radius > .8) & (radius < fit_radius)
                       & (points[:, 2] > ground_height - .7)
                       & (points[:, 2] < ground_height + .45)]
    fallback = np.array([0., 0., float(ground_height)])
    if len(candidate) < 18:
        return fallback
    if len(candidate) > 480:
        candidate = candidate[np.linspace(0, len(candidate) - 1, 480, dtype=int)]
    design = np.column_stack((candidate[:, :2], np.ones(len(candidate))))
    maximum_grade = math.tan(math.radians(15))
    # Same seeded draws, in the same order, as one-sample-at-a-time RANSAC.
    rng = np.random.default_rng(2027)
    samples = np.array([rng.choice(len(candidate), size=3, replace=False)
                        for _ in range(RANSAC_ITERATIONS)])
    determinant, planes = _solve_planes(candidate[samples])
    usable = np.abs(determinant) >= .03
    plausible = (usable & (np.hypot(planes[:, 0], planes[:, 1]) <= maximum_grade)
                 & (np.abs(planes[:, 2] - ground_height) <= .22))
    if not plausible.any():
        return fallback
    fitted = planes[plausible]
    road = (design[:, 0, np.newaxis] * fitted[:, 0] + design[:, 1, np.newaxis] * fitted[:, 1]
            + fitted[:, 2])
    inliers = np.abs(candidate[:, 2, np.newaxis] - road) < .055
    counts = inliers.sum(axis=0)
    # argmax keeps the first maximum, matching a sequential strict '>' search.
    winner = int(np.argmax(counts))
    best_count = int(counts[winner])
    if best_count == 0 or best_count < max(18, len(candidate) * .2):
        return fallback
    best = inliers[:, winner]
    plane = np.linalg.lstsq(design[best], candidate[best, 2], rcond=None)[0]
    if np.linalg.norm(plane[:2]) > maximum_grade or abs(plane[2] - ground_height) > .22:
        return fallback
    return plane


def _grouped_quantile(sorted_values, starts, counts, quantile):
    """Per-group linear quantile, bit-identical to numpy.quantile's default method."""
    virtual = (counts - 1) * quantile
    previous = np.floor(virtual)
    gamma = virtual - previous
    previous = previous.astype(int)
    following = np.minimum(previous + 1, counts - 1)
    below = sorted_values[starts + previous]
    above = sorted_values[starts + following]
    difference = above - below
    return np.where(gamma >= .5, above - difference * (1 - gamma), below + difference * gamma)


def _grouped_median(sorted_values, starts, counts):
    """Per-group median (mean of the two middle values for even counts)."""
    upper = sorted_values[starts + counts // 2]
    lower = sorted_values[starts + (counts - 1) // 2]
    return np.where(counts % 2 == 1, upper, (lower + upper) / 2)


def _radial_profile(bin_distances, bin_lows, bin_highs, contact):
    """Accept range bins outward from the robot as drivable road anchors.

    The profile starts at the robot's own contact point (``contact``, a
    residual), which is ground wherever the robot stands. A bin is accepted
    when it is flat (``high - low``) and reachable from the last anchor at a
    drivable grade.
    """
    anchors_r, anchors_h = [0.0], [contact]
    broken = False   # a rejected cell lies between the last anchor and here
    for distance, low, high in zip(bin_distances, bin_lows, bin_highs):
        # A drivable surface is flat within one 0.5 m cell; vertical faces are not.
        if high - low > MAX_CELL_SPREAD:
            broken = True
            continue
        # Sparse far returns may bridge empty cells at a drivable grade, but
        # never across a rejected cell: a flat box top behind its own face
        # must not reconnect to the road as if it were a ramp.
        run = .5 if broken else min(distance - anchors_r[-1], 2.5)
        if abs(low - anchors_h[-1]) > .055 + MAX_GRADE * run:
            broken = True
            continue
        broken = False
        anchors_r.append(distance)
        anchors_h.append(low)
    return anchors_r, anchors_h


def obstacle_mask(points, *, ground_height=0.0, min_height=.15,
                  max_height=1.5, max_range=15.0):
    """Return an Nx3 cloud's boolean obstacle mask using only measured returns.

    The near-field threshold is ``min_height`` above the measured road profile. Beyond 5 m,
2.5 cm per additional meter accommodates gentle curvature and fit uncertainty.
That uncertainty allowance is capped at 25 cm. Upper returns are limited by
``max_height`` above the same plane. Invalid and out-of-range returns are ignored.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    plane = estimate_ground_plane(points, ground_height=ground_height)
    radius = np.linalg.norm(points[:, :2], axis=1)
    road = points[:, 0]*plane[0] + points[:, 1]*plane[1] + plane[2]
    residual = points[:, 2] - road
    # Trace low measured returns outward from the local plane. A single plane
    # cannot describe the far side of a shallow parking-lot depression. Each
    # narrow angular sector follows gradual changes without accepting a sudden
    # barrel-height rise as ground. No map or simulated position is consulted.
    #
    # Ground vs obstacle is decided by grade, not by absolute height: a lane-wide
    # raised ramp sits ~0.27 m above the surrounding road that wins the RANSAC
    # fit, so an absolute "within 10 cm of the plane" test turns its surface into
    # a wall. Instead each profile starts at the robot's own contact point (which
    # is ground by definition, wherever the robot stands) and accepts a cell only
    # if it is reachable at a drivable grade and is itself a flat surface. Drum
    # and wall faces fail the flatness test because their returns stack
    # vertically within one cell.
    finite = np.isfinite(points).all(axis=1)
    contact = float(ground_height - plane[2])   # residual of the road under the robot
    valid = finite & (radius > .8) & (radius < max_range)
    index = np.flatnonzero(valid)
    if index.size:
        angle = np.arctan2(points[index, 1], points[index, 0])
        sector = (np.floor((angle + math.pi) / (2 * math.pi / SECTORS)).astype(int)
                  % SECTORS)
        radial_bin = np.floor(radius[index] / RADIAL_BIN_M).astype(int)
        key = sector * (int(radial_bin.max()) + 1) + radial_bin
        by_height = np.lexsort((residual[index], key))
        by_radius = np.lexsort((radius[index], key))
        sorted_key = key[by_height]
        starts = np.flatnonzero(np.r_[True, sorted_key[1:] != sorted_key[:-1]])
        counts = np.diff(np.r_[starts, len(sorted_key)])
        group_sector = sector[by_height][starts]
        # Cells with fewer than three returns are too sparse to anchor the road.
        dense = counts >= 3
        lows = np.full(len(starts), np.nan)
        highs = np.full(len(starts), np.nan)
        distances = np.full(len(starts), np.nan)
        sorted_residual = residual[index][by_height]
        lows[dense] = _grouped_quantile(
            sorted_residual, starts[dense], counts[dense], GROUND_QUANTILE)
        highs[dense] = _grouped_quantile(
            sorted_residual, starts[dense], counts[dense], SPREAD_QUANTILE)
        distances[dense] = _grouped_median(radius[index][by_radius], starts[dense], counts[dense])
        sector_order = np.argsort(sector, kind='stable')
        sector_starts = np.searchsorted(sector[sector_order], np.arange(SECTORS + 1))
        for current in np.unique(group_sector):
            cells = (group_sector == current) & dense
            anchors_r, anchors_h = _radial_profile(
                distances[cells].tolist(), lows[cells].tolist(), highs[cells].tolist(),
                contact)
            if len(anchors_r) < 3:
                continue
            members = index[sector_order[sector_starts[current]:sector_starts[current + 1]]]
            road[members] += np.interp(radius[members], anchors_r, anchors_h)
    height = points[:, 2] - road
    tolerance = np.minimum(.25, np.maximum(0., radius - 5.) * .025)
    return (finite & (radius > .8) & (radius < max_range)
            & (height > min_height + tolerance) & (height < max_height))
