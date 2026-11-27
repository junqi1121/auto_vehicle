"""Conservative, bounded-memory road geometry for the offline map pipeline.

The trajectory supplies a local height prior and a corridor for visual seeds,
never a road label. Road labels require repeated visual evidence and may spread
only a short distance across continuous ground. No GPU, OpenCV, whole-map point
tree, or ROS interaction is used. Arrays may be memory maps; coordinates and
intensity are never modified.
"""

import logging
import math
import os
from dataclasses import asdict, dataclass

import numpy as np
from scipy.spatial import cKDTree


LOG = logging.getLogger(__name__)


@dataclass(frozen=True)
class GeometryConfig:
    grid_resolution: float = 0.20
    trajectory_to_ground: float = 2.05
    prior_height_band: float = 0.65
    height_bin_size: float = 0.05
    ground_tolerance: float = 0.15
    max_trajectory_distance: float = 25.0
    seed_trajectory_distance: float = 1.25
    surface_start_index: int = 1240640
    min_ground_points: int = 3
    min_planar_fraction: float = 0.45
    max_ground_roughness: float = 0.08
    min_ground_neighbors: int = 2
    max_neighbor_step: float = 0.08
    max_propagation_distance: float = 3.0
    road_probability: float = 0.80
    sidewalk_probability: float = 0.65
    terrain_probability: float = 0.65
    removable_probability: float = 0.85
    min_visual_support: int = 2
    min_road_seed_points: int = 2
    min_corner_curb_points: int = 3
    chunk_size: int = 131072
    max_working_bytes: int = 1200000000
    lower_process_priority: bool = True

    def __post_init__(self):
        for name in ("grid_resolution", "prior_height_band", "height_bin_size",
                     "ground_tolerance", "max_trajectory_distance",
                     "seed_trajectory_distance", "max_ground_roughness", "max_neighbor_step"):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(name + " must be positive and finite")
        if not math.isfinite(self.trajectory_to_ground):
            raise ValueError("trajectory_to_ground must be finite")
        if self.max_propagation_distance < 0:
            raise ValueError("max_propagation_distance cannot be negative")
        for name in ("min_planar_fraction", "road_probability",
                     "sidewalk_probability", "terrain_probability", "removable_probability"):
            if not 0 <= getattr(self, name) <= 1:
                raise ValueError(name + " must be in [0, 1]")
        for name in ("min_ground_points", "min_visual_support",
                     "min_road_seed_points", "min_corner_curb_points",
                     "chunk_size", "max_working_bytes"):
            if getattr(self, name) < 1:
                raise ValueError(name + " must be positive")
        if self.min_ground_neighbors < 0 or self.min_ground_neighbors > 4:
            raise ValueError("min_ground_neighbors must be between zero and four")


def _checkpoint(guard):
    if guard is not None:
        guard()


def _blocks(n, size, guard, start=0):
    for first in range(start, n, size):
        _checkpoint(guard)
        yield first, min(first + size, n)


def _inside_polygons(xy, polygons):
    """Even/odd polygon test, including the boundary; XY coordinates in map frame."""
    result = np.zeros(len(xy), dtype=bool)
    for polygon in polygons or ():
        if isinstance(polygon, dict):
            polygon = polygon.get("points", polygon.get("vertices", ()))
        vertices = np.asarray(polygon, dtype=np.float64)
        if vertices.ndim != 2 or vertices.shape[1] != 2 or len(vertices) < 3:
            raise ValueError("Each exclusion polygon needs at least three XY vertices")
        if not np.all(np.isfinite(vertices)):
            raise ValueError("Exclusion polygon coordinates must be finite")
        inside = np.zeros(len(xy), dtype=bool)
        boundary = np.zeros(len(xy), dtype=bool)
        x, y = xy[:, 0], xy[:, 1]
        x0, y0 = vertices[-1]
        for x1, y1 in vertices:
            dx, dy = x1 - x0, y1 - y0
            if dy != 0:
                inside ^= ((y0 > y) != (y1 > y)) & (
                    x < dx * (y - y0) / dy + x0)
            cross = (x - x0) * dy - (y - y0) * dx
            boundary |= ((np.abs(cross) <= 1e-7 * max(1., abs(dx) + abs(dy))) &
                         (x >= min(x0, x1) - 1e-7) &
                         (x <= max(x0, x1) + 1e-7) &
                         (y >= min(y0, y1) - 1e-7) &
                         (y <= max(y0, y1) + 1e-7))
            x0, y0 = x1, y1
        result |= inside | boundary
    return result


def _keys(xyz, origin, resolution, width):
    ij = np.floor((xyz[:, :2] - origin) / resolution).astype(np.int64)
    return ij[:, 1] * width + ij[:, 0]


def _lookup(keys, queries):
    """Return matching query positions and their positions in sorted keys."""
    if len(keys) == 0 or len(queries) == 0:
        return np.empty(0, dtype=np.int64), np.empty(0, dtype=np.int64)
    positions = np.searchsorted(keys, queries)
    hit = positions < len(keys)
    idx = np.flatnonzero(hit)
    idx = idx[keys[positions[idx]] == queries[idx]]
    return idx, positions[idx]


def _matched_points(points, first, last, keys, origin, config, width):
    xyz = np.asarray(points[first:last, :3])
    local = np.flatnonzero(np.all(np.isfinite(xyz), axis=1))
    hit, cell = _lookup(keys, _keys(xyz[local], origin,
                                  config.grid_resolution, width))
    local = local[hit]
    return local, cell, xyz[local, 2]


def _neighbors(keys, indices, width, height):
    """Four-connected neighbor indices, without row wraparound."""
    key = keys[indices]
    x, y = key % width, key // width
    for delta, allowed in ((-1, x > 0), (1, x + 1 < width),
                           (-width, y > 0), (width, y + 1 < height)):
        source = indices[allowed]
        hit, target = _lookup(keys, keys[source] + delta)
        yield source[hit], target


def _visual_array(visual, name, n):
    value = visual.get(name)
    if value is None:
        return None
    value = np.asarray(value)
    if value.ndim != 1 or len(value) != n:
        raise ValueError("visual[%r] must have shape (%d,)" % (name, n))
    return value


def _probability(array, indices):
    if array is None:
        return np.zeros(len(indices), dtype=np.float32)
    value = np.asarray(array[indices], dtype=np.float32)
    value[~np.isfinite(value)] = 0.
    return np.clip(value, 0., 1.)


def segment_road(points, poses, visual=None, config=None,
                 exclusion_polygons=None, guard=None):
    """Return road/ground masks and confidence aligned to the original points.

    ``points`` is an N x >=3 array (typically XYZ/intensity). ``poses`` supplies
    M x >=3 lidar positions in the same map frame. The configured surface start
    index selects SurfMap in the concatenated CornerMap + SurfMap input.

    ``visual`` optionally contains N-element probability arrays ``road``,
    ``sidewalk``, ``terrain``, ``removable``, with ``observations`` and optional
    ``road_support`` counts. NaN probabilities and missing observations do not
    provide evidence. Without repeated visual road evidence no point is road.
    Seeds also need to be within ``seed_trajectory_distance`` of a recorded
    trajectory position in XY. Ground outside this corridor can only become
    road by bounded, curb-respecting propagation from such a visual seed;
    distant road sides and branches may therefore remain unknown.
    ``excluded`` may additionally contain an N-element explicit exclusion mask.

    ``guard`` is a zero-argument cooperative resource/stop callback. It is called
    at every chunk and propagation step. The caller should use ResourceGuard to
    enforce shared-host load limits; this routine only lowers its own priority.

    ``ground_mask`` deliberately includes flat sidewalks and does not use image
    semantics, so it can protect observed ground from temporal removal. This is
    a local geometric candidate, not a guarantee about unobserved ground.
    Diagnostics arrays are aligned to sorted sparse ``cell_keys``; keys encode
    ``iy * grid_shape[1] + ix`` from ``grid_origin`` at ``grid_resolution``.
    """
    if config is None:
        config = GeometryConfig()
    elif not isinstance(config, GeometryConfig):
        config = GeometryConfig(**dict(config))
    if config.lower_process_priority:
        try:
            current = os.getpriority(os.PRIO_PROCESS, 0)
            if current < 19:
                os.nice(19 - current)
        except (AttributeError, OSError):
            LOG.warning("Could not lower offline geometry process priority")
    _checkpoint(guard)
    if not hasattr(points, "shape") or len(points.shape) != 2 or points.shape[1] < 3:
        raise ValueError("points must be an N x >=3 array")
    n = len(points)
    poses = np.asarray(poses)
    if poses.ndim != 2 or poses.shape[1] < 3:
        raise ValueError("poses must be an M x >=3 array")
    poses = np.asarray(poses[np.all(np.isfinite(poses[:, :3]), axis=1), :3],
                       dtype=np.float64)
    if len(poses) == 0:
        raise ValueError("At least one finite trajectory position is required")
    if config.surface_start_index < 0 or config.surface_start_index > n:
        raise ValueError("surface_start_index must lie between zero and point count")
    visual = {} if visual is None else visual
    values = {name: _visual_array(visual, name, n) for name in
              ("road", "sidewalk", "terrain", "removable", "observations", "road_support",
               "excluded")}
    road_mask = np.zeros(n, dtype=bool)
    ground_mask = np.zeros(n, dtype=bool)
    confidence = np.zeros(n, dtype=np.float32)
    minimum = np.array([np.inf, np.inf], dtype=np.float64)
    maximum = -minimum
    for first, last in _blocks(n, config.chunk_size, guard):
        xyz = np.asarray(points[first:last, :3])
        good = xyz[np.all(np.isfinite(xyz), axis=1), :2]
        if len(good):
            minimum = np.minimum(minimum, good.min(axis=0))
            maximum = np.maximum(maximum, good.max(axis=0))
    if not np.all(np.isfinite(minimum)):
        return {"road_mask": road_mask, "ground_mask": ground_mask,
                "confidence": confidence, "diagnostics": {
                    "empty_map": True,
                    "cell_keys": np.empty(0, dtype=np.int64),
                    "ground_z": np.empty(0, dtype=np.float32),
                    "trajectory_distance": np.empty(0, dtype=np.float32),
                    "ground_cells": np.empty(0, dtype=bool),
                    "road_cells": np.empty(0, dtype=bool),
                    "seed_cells": np.empty(0, dtype=bool),
                    "blocked_cells": np.empty(0, dtype=bool),
                    "sidewalk_cells": np.empty(0, dtype=bool),
                    "terrain_cells": np.empty(0, dtype=bool),
                    "corner_curb_cells": np.empty(0, dtype=bool),
                    "excluded_cells": np.empty(0, dtype=bool),
                    "ground_roughness": np.empty(0, dtype=np.float32),
                    "planar_fraction": np.empty(0, dtype=np.float32),
                    "ground_support": np.empty(0, dtype=np.uint32),
                    "visual_road_probability": np.empty(0, dtype=np.float32),
                    "visual_seed_points": np.empty(0, dtype=np.uint32),
                    "propagation_steps": np.empty(0, dtype=np.int16),
                    "grid_origin": np.zeros(2, dtype=np.float64),
                    "grid_shape": np.zeros(2, dtype=np.int64),
                    "grid_resolution": config.grid_resolution,
                    "config": asdict(config), "road_point_count": 0,
                    "ground_point_count": 0, "seed_cell_count": 0,
                    "seed_distance_rejected_count": 0,
                    "estimated_working_bytes": int(n * 6),
                }}
    origin = np.floor(minimum / config.grid_resolution) * config.grid_resolution
    size = np.floor((maximum - origin) / config.grid_resolution).astype(np.int64) + 1
    width, height = int(size[0]), int(size[1])
    if width <= 0 or height <= 0 or width * height > np.iinfo(np.int64).max:
        raise ValueError("Map extent cannot be represented by 64-bit grid keys")

    # Per-chunk unique keys avoid an N-element permanent point-to-cell table.
    # Each native sorting operation is limited to one small input chunk.
    key_chunks = []
    for first, last in _blocks(n, config.chunk_size, guard):
        xyz = np.asarray(points[first:last, :3])
        xyz = xyz[np.all(np.isfinite(xyz), axis=1)]
        key_chunks.append(np.unique(_keys(xyz, origin, config.grid_resolution, width)))
    estimated_key_bytes = sum(part.nbytes for part in key_chunks)
    if estimated_key_bytes * 4 + n * 6 > config.max_working_bytes:
        raise MemoryError("Sparse key construction exceeds geometry memory budget")
    keys = np.unique(np.concatenate(key_chunks))
    del key_chunks
    tree = cKDTree(poses[:, :2])
    prior = np.empty(len(keys), dtype=np.float32)
    trajectory_distance = np.empty(len(keys), dtype=np.float32)
    keep = np.empty(len(keys), dtype=bool)
    for first, last in _blocks(len(keys), config.chunk_size, guard):
        selected = keys[first:last]
        centers = np.column_stack((selected % width, selected // width))
        centers = origin + (centers + 0.5) * config.grid_resolution
        distance, nearest = tree.query(centers, k=1)
        prior[first:last] = poses[nearest, 2] - config.trajectory_to_ground
        trajectory_distance[first:last] = distance
        keep[first:last] = distance <= config.max_trajectory_distance
    keys, prior = keys[keep], prior[keep]
    trajectory_distance = trajectory_distance[keep]
    del keep, tree
    cells = len(keys)
    bins = int(math.ceil(2 * config.prior_height_band / config.height_bin_size))
    estimated_bytes = n * 6 + cells * (bins * 4 + 165)
    if estimated_bytes > config.max_working_bytes:
        raise MemoryError("Geometry needs approximately %.2f GiB; reduce trajectory "
                          "distance or increase grid resolution" %
                          (estimated_bytes / float(1024 ** 3)))
    LOG.info("Geometry: %d points, %d sparse local cells; estimated %.2f GiB",
             n, cells, estimated_bytes / float(1024 ** 3))
    histogram = np.zeros((cells, bins), dtype=np.uint32)
    for first, last in _blocks(n, config.chunk_size, guard,
                              start=config.surface_start_index):
        _, cell, z = _matched_points(points, first, last, keys, origin, config, width)
        residual = z - prior[cell]
        good = np.abs(residual) < config.prior_height_band
        slot = np.floor((residual[good] + config.prior_height_band) /
                        config.height_bin_size).astype(np.int64)
        np.add.at(histogram, (cell[good], np.minimum(slot, bins - 1)), 1)
    total = histogram.sum(axis=1, dtype=np.uint32)
    mode = np.zeros(cells, dtype=np.int16)
    peak = np.zeros(cells, dtype=np.uint32)
    # Visiting the center first breaks equal-count ties toward the trajectory
    # height prior, rather than toward a lower underpass or underground surface.
    offsets = -config.prior_height_band + (np.arange(bins) + 0.5) * config.height_bin_size
    for b in np.argsort(np.abs(offsets)):
        _checkpoint(guard)
        count = histogram[:, max(0, b - 1):min(bins, b + 2)].sum(axis=1,
                                                               dtype=np.uint32)
        better = count > peak
        mode[better] = b
        peak[better] = count[better]
    del histogram
    sum_z = np.zeros(cells, dtype=np.float64)
    sum_z2 = np.zeros(cells, dtype=np.float64)
    fitted = np.zeros(cells, dtype=np.uint32)
    for first, last in _blocks(n, config.chunk_size, guard,
                              start=config.surface_start_index):
        _, cell, z = _matched_points(points, first, last, keys, origin, config, width)
        residual = z - prior[cell]
        slot = np.floor((residual + config.prior_height_band) /
                        config.height_bin_size).astype(np.int64)
        good = ((np.abs(residual) < config.prior_height_band) &
                (np.abs(slot - mode[cell]) <= 1))
        selected, heights = cell[good], np.asarray(z[good], dtype=np.float64)
        np.add.at(sum_z, selected, heights)
        np.add.at(sum_z2, selected, heights * heights)
        np.add.at(fitted, selected, 1)
    denominator = np.maximum(fitted, 1)
    ground_z = (sum_z / denominator).astype(np.float32)
    roughness = np.sqrt(np.maximum(0., sum_z2 / denominator -
                                  (sum_z / denominator) ** 2)).astype(np.float32)
    planar_fraction = fitted.astype(np.float32) / np.maximum(total, 1)
    candidate = ((fitted >= config.min_ground_points) &
                 (planar_fraction >= config.min_planar_fraction) &
                 (roughness <= config.max_ground_roughness))
    ground_z[fitted == 0] = np.nan
    del sum_z, sum_z2, denominator, peak, mode, total, prior
    if config.min_ground_neighbors:
        neighbors = np.zeros(cells, dtype=np.uint8)
        all_indices = np.arange(cells)
        for first, last in _blocks(cells, config.chunk_size, guard):
            for source, target in _neighbors(keys, all_indices[first:last], width, height):
                good = candidate[target] & (
                    np.abs(ground_z[source] - ground_z[target]) <= config.ground_tolerance)
                neighbors[source[good]] += 1
        candidate &= neighbors >= config.min_ground_neighbors
        del neighbors, all_indices

    cell_road_sum = np.zeros(cells, dtype=np.float64)
    cell_road_weight = np.zeros(cells, dtype=np.float64)
    seed_points = np.zeros(cells, dtype=np.uint32)
    sidewalk_block = np.zeros(cells, dtype=bool)
    terrain_block = np.zeros(cells, dtype=bool)
    explicit_block = np.zeros(cells, dtype=bool)
    corner_high = np.zeros(cells, dtype=np.uint32)
    corner_low = np.zeros(cells, dtype=np.uint32)
    for first, last in _blocks(n, config.chunk_size, guard):
        local, cell, z = _matched_points(points, first, last, keys, origin, config, width)
        indices = first + local
        residual = z - ground_z[cell]
        grounded = candidate[cell] & (np.abs(residual) <= config.ground_tolerance)
        ground_mask[indices[grounded]] = True
        corners = indices < config.surface_start_index
        high = corners & candidate[cell] & (residual >= config.max_neighbor_step) & (residual <= .35)
        low = corners & candidate[cell] & (np.abs(residual) < .06)
        np.add.at(corner_high, cell[high], 1)
        np.add.at(corner_low, cell[low], 1)
        if values["excluded"] is not None:
            excluded = np.asarray(values["excluded"][indices], dtype=bool)
            explicit_block[cell[grounded & excluded]] = True
        if values["observations"] is None:
            continue
        obs = np.asarray(values["observations"][indices], dtype=np.float32)
        obs[~np.isfinite(obs)] = 0.
        observed = grounded & (obs > 0)
        road = _probability(values["road"], indices)
        sidewalk = _probability(values["sidewalk"], indices)
        terrain = _probability(values["terrain"], indices)
        removable = _probability(values["removable"], indices)
        repeated = obs >= config.min_visual_support
        sidewalk_block[cell[grounded & repeated &
                            (sidewalk >= config.sidewalk_probability)]] = True
        terrain_block[cell[grounded & repeated &
                           (terrain >= config.terrain_probability)]] = True
        acceptable = observed & (removable < config.removable_probability)
        weights = np.minimum(obs[acceptable], 10.)
        np.add.at(cell_road_sum, cell[acceptable], road[acceptable] * weights)
        np.add.at(cell_road_weight, cell[acceptable], weights)
        strong = (acceptable & repeated & (road >= config.road_probability) &
                  (sidewalk < config.sidewalk_probability) &
                  (terrain < config.terrain_probability))
        if values["road_support"] is not None:
            support = np.asarray(values["road_support"][indices])
            strong &= np.isfinite(support) & (support >= config.min_visual_support)
        np.add.at(seed_points, cell[strong], 1)
    corner_block = ((corner_high >= config.min_corner_curb_points) &
                    (corner_low >= config.min_corner_curb_points))
    del corner_high, corner_low
    for first, last in _blocks(cells, config.chunk_size, guard):
        selected = keys[first:last]
        centers = np.column_stack((selected % width, selected // width))
        centers = origin + (centers + .5) * config.grid_resolution
        explicit_block[first:last] |= _inside_polygons(centers, exclusion_polygons)
    blocked = sidewalk_block | terrain_block | explicit_block | corner_block
    mean_road = (cell_road_sum / np.maximum(cell_road_weight, 1.)).astype(np.float32)
    seed = (candidate & ~blocked & (seed_points >= config.min_road_seed_points) &
            (mean_road >= config.road_probability))
    seed_distance_rejected_count = int(np.count_nonzero(
        seed & (trajectory_distance > config.seed_trajectory_distance)))
    seed &= trajectory_distance <= config.seed_trajectory_distance
    del cell_road_sum, cell_road_weight
    steps = np.full(cells, -1, dtype=np.int16)
    strength = np.zeros(cells, dtype=np.float32)
    steps[seed] = 0
    strength[seed] = mean_road[seed]
    frontier = np.flatnonzero(seed)
    max_steps = min(32766, int(math.floor(config.max_propagation_distance /
                                        config.grid_resolution + 1e-6)))
    for step in range(1, max_steps + 1):
        _checkpoint(guard)
        if not len(frontier):
            break
        next_parts = []
        for first, last in _blocks(len(frontier), config.chunk_size, guard):
            for source, target in _neighbors(keys, frontier[first:last], width, height):
                good = (candidate[target] & ~blocked[target] & (steps[target] < 0) &
                        (np.abs(ground_z[source] - ground_z[target]) <=
                         config.max_neighbor_step))
                source, target = source[good], target[good]
                if len(target):
                    np.maximum.at(strength, target, strength[source] * .98)
                    next_parts.append(target)
        if not next_parts:
            break
        frontier = np.unique(np.concatenate(next_parts))
        steps[frontier] = step
    road_cells = steps >= 0
    for first, last in _blocks(n, config.chunk_size, guard):
        local, cell, z = _matched_points(points, first, last, keys, origin, config, width)
        indices = first + local
        residual = np.abs(z - ground_z[cell])
        good = ground_mask[indices] & road_cells[cell]
        if values["observations"] is not None:
            obs = values["observations"][indices]
            good &= ~((obs > 0) &
                      (_probability(values["sidewalk"], indices) >= config.sidewalk_probability))
            good &= ~((obs > 0) &
                      (_probability(values["terrain"], indices) >= config.terrain_probability))
            good &= ~((obs >= config.min_visual_support) &
                      (_probability(values["removable"], indices) >= config.removable_probability))
        if values["excluded"] is not None:
            good &= ~np.asarray(values["excluded"][indices], dtype=bool)
        if exclusion_polygons:
            good &= ~_inside_polygons(np.asarray(points[indices, :2]), exclusion_polygons)
        road_mask[indices[good]] = True
        confidence[indices[good]] = strength[cell[good]] * (
            1. - residual[good] / (2. * config.ground_tolerance))
    diagnostics = {
        "cell_keys": keys, "ground_z": ground_z, "ground_cells": candidate,
        "trajectory_distance": trajectory_distance,
        "road_cells": road_cells, "seed_cells": seed, "blocked_cells": blocked,
        "sidewalk_cells": sidewalk_block, "corner_curb_cells": corner_block,
        "terrain_cells": terrain_block,
        "excluded_cells": explicit_block, "ground_roughness": roughness,
        "planar_fraction": planar_fraction, "ground_support": fitted,
        "visual_road_probability": mean_road, "visual_seed_points": seed_points,
        "propagation_steps": steps, "grid_origin": origin,
        "grid_shape": np.array([height, width], dtype=np.int64),
        "grid_resolution": config.grid_resolution, "config": asdict(config),
        "road_point_count": int(road_mask.sum()),
        "ground_point_count": int(ground_mask.sum()),
        "seed_cell_count": int(seed.sum()),
        "seed_distance_rejected_count": seed_distance_rejected_count,
        "estimated_working_bytes": int(estimated_bytes),
        "height_prior_note": "Nearest trajectory XY height minus lidar height; "
                             "overlapping stacked roads require separate treatment.",
    }
    return {"road_mask": road_mask, "ground_mask": ground_mask,
            "confidence": confidence, "diagnostics": diagnostics}
