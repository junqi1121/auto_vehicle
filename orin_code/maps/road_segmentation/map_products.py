"""Export local metric road evidence, exact cell boundaries, and review plots."""

from workspace_runtime import activate
_WORKSPACE = activate()

import json
import time
from pathlib import Path

import numpy as np


def _checkpoint(guard, began):
    if guard is None:
        return
    if hasattr(guard, "checkpoint"):
        guard.checkpoint(max(0., time.monotonic() - began))
    else:
        guard()


def _atomic(path, writer):
    partial = path.with_name(path.name + ".partial")
    try:
        with partial.open("wb") as stream:
            writer(stream)
        partial.replace(path)
    except BaseException:
        partial.unlink(missing_ok=True)
        raise


def _xy(points):
    if points.dtype.names:
        return np.column_stack((points["x"], points["y"]))
    return points[:, :2]


def _sample_xy(points, mask=None, limit=100000, guard=None):
    """Sample incrementally without allocating all selected point indices."""
    parts = []
    count = len(points) if mask is None else int(np.count_nonzero(mask))
    stride = max(1, int(np.ceil(count / float(limit))))
    seen = 0
    for first in range(0, len(points), 100000):
        began = time.monotonic()
        chunk = _xy(points[first:first + 100000])
        if mask is not None:
            chunk = chunk[mask[first:first + 100000]]
        take = (-seen) % stride
        parts.append(np.asarray(chunk[take::stride], dtype=np.float64))
        seen += len(chunk)
        _checkpoint(guard, began)
    result = np.concatenate(parts) if parts else np.empty((0, 2))
    return result[np.all(np.isfinite(result), axis=1)]


def _blue_point_support(points, road_mask, removed_mask, keys, shape, origin,
                        resolution, guard):
    """Match final retained blue points to the geometry's sorted sparse keys."""
    supported = np.zeros(len(keys), dtype=bool)
    if not len(keys):
        return supported
    height, width = int(shape[0]), int(shape[1])
    for first in range(0, len(points), 100000):
        began = time.monotonic()
        last = min(first + 100000, len(points))
        selected = road_mask[first:last] & ~removed_mask[first:last]
        xy = _xy(points[first:last])[selected]
        xy = xy[np.all(np.isfinite(xy), axis=1)]
        ij = np.floor((xy - origin) / resolution).astype(np.int64)
        inside = ((ij[:, 0] >= 0) & (ij[:, 0] < width) &
                  (ij[:, 1] >= 0) & (ij[:, 1] < height))
        ij = ij[inside]
        query = ij[:, 1] * width + ij[:, 0]
        positions = np.searchsorted(keys, query)
        valid = positions < len(keys)
        positions, query = positions[valid], query[valid]
        positions = positions[keys[positions] == query]
        supported[positions] = True
        _checkpoint(guard, began)
    return supported


def _boundaries(keys, width, height, origin, resolution, guard):
    """Trace exact cell-union edges, preserving holes and diagonal separation."""
    if not len(keys):
        return []
    began = time.monotonic()
    keys = np.sort(keys)
    x, y = keys % width, keys // width
    outgoing = {}

    def append_edges(delta, valid, sx, sy, ex, ey, direction):
        query = keys + delta
        position = np.searchsorted(keys, query)
        present = valid & (position < len(keys))
        indices = np.flatnonzero(present)
        present[indices] = keys[position[indices]] == query[indices]
        edge = np.flatnonzero(~present)
        batch_began = time.monotonic()
        for edge_number, i in enumerate(edge):
            start = int(sy[i]) * (width + 1) + int(sx[i])
            end = int(ey[i]) * (width + 1) + int(ex[i])
            outgoing.setdefault(start, []).append((end, direction))
            if edge_number and edge_number % 10000 == 0:
                _checkpoint(guard, batch_began)
                batch_began = time.monotonic()

    append_edges(-width, y > 0, x, y, x + 1, y, 0)
    _checkpoint(guard, began); began = time.monotonic()
    append_edges(1, x + 1 < width, x + 1, y, x + 1, y + 1, 1)
    _checkpoint(guard, began); began = time.monotonic()
    append_edges(width, y + 1 < height, x + 1, y + 1, x, y + 1, 2)
    _checkpoint(guard, began); began = time.monotonic()
    append_edges(-1, x > 0, x, y + 1, x, y, 3)
    _checkpoint(guard, began)
    rings = []
    processed = 0
    turn_rank = {1: 3, 0: 2, 3: 1, 2: 0}
    pending_starts = iter(tuple(outgoing))
    while outgoing:
        began = time.monotonic()
        start = next(vertex for vertex in pending_starts if vertex in outgoing)
        current = start
        direction = None
        vertices = [start]
        while True:
            choices = outgoing.get(current)
            if not choices:
                raise ValueError("road cell boundary is unexpectedly open")
            best = 0 if direction is None else max(
                range(len(choices)),
                key=lambda i: turn_rank[(choices[i][1] - direction) % 4])
            current_next, direction = choices.pop(best)
            if not choices:
                del outgoing[current]
            current = current_next
            vertices.append(current)
            processed += 1
            if processed % 10000 == 0:
                _checkpoint(guard, began); began = time.monotonic()
            if current == start:
                break
        indices = np.asarray(vertices[:-1], dtype=np.int64)
        xy = np.column_stack((indices % (width + 1), indices // (width + 1)))
        previous, following = xy - np.roll(xy, 1, axis=0), np.roll(xy, -1, axis=0) - xy
        corners = previous[:, 0] * following[:, 1] - previous[:, 1] * following[:, 0] != 0
        xy = xy[corners]
        signed = float(np.sum(xy[:, 0] * np.roll(xy[:, 1], -1) -
                              xy[:, 1] * np.roll(xy[:, 0], -1))) * .5
        coordinates = origin + xy.astype(np.float64) * resolution
        coordinates = np.vstack((coordinates, coordinates[0]))
        rings.append({"id": len(rings), "role": "outer" if signed > 0 else "hole",
                      "closed": True, "area_m2": abs(signed) * resolution ** 2,
                      "coordinates": coordinates.tolist()})
        _checkpoint(guard, began)
    return rings


def _overview(path, background, road, removed, poses, extent, guard):
    # activate() ran before importing matplotlib, so its font/config caches are
    # confined to this workspace. No pyplot, GUI, OpenCV, or GPU is involved.
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    began = time.monotonic()
    fig = Figure(figsize=(12, 8), dpi=150, facecolor="white")
    FigureCanvasAgg(fig)
    ax = fig.add_subplot(111)
    if len(background):
        ax.scatter(background[:, 0], background[:, 1], s=.25, c="#c7cbd1",
                   linewidths=0, rasterized=True, label="Original map (sample)")
    if len(road):
        ax.scatter(road[:, 0], road[:, 1], s=1.2, c="#0000ff",
                   linewidths=0, rasterized=True, label="Confirmed road")
    if len(removed):
        ax.scatter(removed[:, 0], removed[:, 1], s=1.5, c="#df3535",
                   linewidths=0, rasterized=True, label="Removed objects")
    if len(poses):
        ax.plot(poses[:, 0], poses[:, 1], color="#ed8a14", linewidth=.8,
                alpha=.85, label="Mapping trajectory")
    ax.set_xlim(extent[0], extent[1]); ax.set_ylim(extent[2], extent[3])
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("Original map X (m)"); ax.set_ylabel("Original map Y (m)")
    ax.set_title("Offline road map draft — original local map coordinates")
    ax.grid(alpha=.15)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc="best", markerscale=3, fontsize=8)
    fig.tight_layout()
    _atomic(path, lambda stream: fig.savefig(stream, format="png", dpi=150))
    fig.clear()
    _checkpoint(guard, began)


def create_products(points, poses_xyz, road_mask, removed_mask, geometry, output, guard=None):
    """Write draft map products in original_map local metres; return JSON stats.

    ``geometry`` may be the entire segment_road result or its diagnostics dict.
    Sparse diagnostics encode key=iy*width+ix and shape=(height,width). Unknown
    cells stay unknown; only explicit blocked evidence becomes prohibited.
    These files are review artifacts and are not automatically installed in ROS.
    """
    output = Path(output).resolve()
    if output != _WORKSPACE and _WORKSPACE not in output.parents:
        raise ValueError("map product output must stay inside the task workspace")
    output.mkdir(parents=True, exist_ok=True)
    if guard is not None and hasattr(guard, "wait_if_busy"):
        guard.wait_if_busy()
    points = np.asarray(points)
    road_mask = np.asarray(road_mask)
    removed_mask = np.asarray(removed_mask)
    if road_mask.dtype != np.bool_ or road_mask.shape != (len(points),):
        raise ValueError("road_mask must be bool aligned to original points")
    if removed_mask.dtype != np.bool_ or removed_mask.shape != (len(points),):
        raise ValueError("removed_mask must be bool aligned to original points")
    diagnostics = geometry.get("diagnostics", geometry)
    keys = np.asarray(diagnostics["cell_keys"], dtype=np.int64)
    shape = np.asarray(diagnostics["grid_shape"], dtype=np.int64)
    origin = np.asarray(diagnostics["grid_origin"], dtype=np.float64)
    resolution = float(diagnostics["grid_resolution"])
    if shape.shape != (2,) or origin.shape != (2,) or np.any(shape < 0):
        raise ValueError("invalid geometry grid shape/origin")
    if not np.all(np.isfinite(origin)) or not np.isfinite(resolution) or resolution <= 0:
        raise ValueError("invalid geometry grid origin/resolution")
    source_shape = shape.copy()
    if not np.all(shape):
        if len(keys):
            raise ValueError("nonempty cell keys with empty grid shape")
        shape = np.array([1, 1], dtype=np.int64)
    height, width = int(shape[0]), int(shape[1])
    if height * width > 100000000:
        raise MemoryError("dense map product exceeds 100 million cells; crop the offline map first")
    if keys.ndim != 1 or np.any(keys < 0) or np.any(keys >= height * width):
        raise ValueError("cell keys are outside the geometry grid")
    road_cells = np.asarray(diagnostics["road_cells"], dtype=bool)
    blocked = np.asarray(diagnostics["blocked_cells"], dtype=bool)
    if road_cells.shape != keys.shape or blocked.shape != keys.shape:
        raise ValueError("road/blocked cells must align with sparse keys")
    # Geometry propagation precedes per-point semantic/exclusion filtering.
    # A cell with no retained blue point must not remain free in the raster.
    geometry_road_cells = road_cells
    blue_point_support = _blue_point_support(
        points, road_mask, removed_mask, keys, shape, origin, resolution, guard)
    road_cells = geometry_road_cells & blue_point_support & ~blocked
    began = time.monotonic()
    occupancy = np.full((height, width), -1, dtype=np.int8)
    occupancy.flat[keys[road_cells]] = 0
    occupancy.flat[keys[blocked]] = 100
    # Store numeric arrays only, so loading never requires allow_pickle=True.
    arrays = {name: value for name, value in diagnostics.items()
              if isinstance(value, np.ndarray) and value.dtype.kind != "O"}
    arrays.update(occupancy=occupancy, grid_shape=shape, source_grid_shape=source_shape,
                  grid_origin=origin, grid_resolution=np.asarray(resolution),
                  frame_id=np.asarray("original_map"), units=np.asarray("metres"),
                  road_cells=road_cells,
                  geometry_road_cells=geometry_road_cells,
                  blue_point_support_cells=blue_point_support,
                  occupancy_labels=np.asarray("-1 unknown; 0 confirmed road; 100 evidenced prohibited"))
    _atomic(output / "road_grid.npz", lambda stream: np.savez(stream, **arrays))
    _checkpoint(guard, began)
    began = time.monotonic()
    raster = np.full((height, width), 205, dtype=np.uint8)
    raster[occupancy == 0] = 254
    raster[occupancy == 100] = 0

    def write_pgm(stream):
        stream.write(("P5\n%d %d\n255\n" % (width, height)).encode("ascii"))
        # Image row zero is the top, while the map origin is the lower-left.
        for end in range(height, 0, -256):
            raster[max(0, end - 256):end][::-1].tofile(stream)

    _atomic(output / "drivable_area.pgm", write_pgm)
    yaml_text = ("image: drivable_area.pgm\nresolution: %.12g\norigin: [%.12g, %.12g, 0.0]\n"
                 "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n"
                 "# Local original-map metres; online TF alignment is unverified.\n"
                 "# 254=confirmed road, 0=evidenced prohibited, 205=unknown.\n"
                 "frame_id: original_map\n") % (resolution, origin[0], origin[1])
    _atomic(output / "drivable_area.yaml", lambda stream: stream.write(yaml_text.encode("utf-8")))
    _checkpoint(guard, began)
    del raster
    rings = _boundaries(keys[road_cells], width, height, origin, resolution, guard)
    boundary_doc = {"type": "LocalRoadBoundaries", "frame_id": "original_map", "units": "metres",
                    "geodetic_crs": None, "resolution_m": resolution,
                    "interpretation": "Exact boundaries of confirmed road grid cells; not surveyed lane lines",
                    "coordinate_order": "x,y", "boundaries": rings}
    began = time.monotonic()
    _atomic(output / "road_boundaries.json", lambda stream: stream.write(
        json.dumps(boundary_doc, ensure_ascii=False, indent=2).encode("utf-8")))
    _checkpoint(guard, began)
    background = _sample_xy(points, limit=180000, guard=guard)
    roads = _sample_xy(points, road_mask & ~removed_mask, limit=120000, guard=guard)
    removed = _sample_xy(points, removed_mask, limit=30000, guard=guard)
    poses = np.asarray(poses_xyz)
    poses = poses[np.all(np.isfinite(poses[:, :2]), axis=1), :2]
    extent = [origin[0], origin[0] + width * resolution,
              origin[1], origin[1] + height * resolution]
    _overview(output / "map_overview.png", background, roads, removed, poses, extent, guard)
    return {"frame_id": "original_map", "resolution_m": resolution,
            "grid_shape_yx": [height, width], "grid_origin_xy": origin.tolist(),
            "road_cells": int(road_cells.sum()), "blocked_cells": int(blocked.sum()),
            "geometry_road_cells": int(geometry_road_cells.sum()),
            "geometry_road_cells_without_blue_points": int(np.count_nonzero(
                geometry_road_cells & ~blocked & ~blue_point_support)),
            "unknown_cells": int(np.count_nonzero(occupancy == -1)),
            "road_area_m2": float(road_cells.sum() * resolution ** 2),
            "boundary_rings": len(rings),
            "boundary_holes": sum(r["role"] == "hole" for r in rings),
            "preview_size_pixels": [1800, 1200],
            "files": ["road_grid.npz", "drivable_area.pgm", "drivable_area.yaml",
                      "road_boundaries.json", "map_overview.png"],
            "usage": "Offline review draft; no live ROS map or navigation configuration changed"}
