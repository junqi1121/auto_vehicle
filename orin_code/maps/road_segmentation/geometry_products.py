"""Strict XYZRGB products for conservative road geometry, in local map metres."""

from workspace_runtime import activate
ROOT = activate()

import datetime
import json
import os
from pathlib import Path
import textwrap
import time

for _variable in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                  "NUMEXPR_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[_variable] = "2"

import numpy as np
from pcd_io import read_pcd


CHUNK_SIZE = 100000
RED = np.uint32(0xff0000)
BLUE = np.uint32(0x0000ff)
XYZRGB = np.dtype([(name, "<f4") for name in ("x", "y", "z", "rgb")])


def _require(value, message):
    if not value:
        raise ValueError(message)


def _float_or_nan(value):
    """JSON caches represent an unknown numeric value as null."""
    try:
        return float(value) if value is not None else float("nan")
    except (TypeError, ValueError):
        return float("nan")


def _checkpoint(guard, began):
    if guard is not None:
        guard.checkpoint(max(0., time.monotonic() - began))


def _source_files(array):
    paths, seen = set(), set()
    while array is not None and id(array) not in seen:
        seen.add(id(array))
        filename = getattr(array, "filename", None)
        if filename is not None:
            paths.add(Path(filename).resolve())
        array = getattr(array, "base", None)
    return paths


def _column(points, index):
    return points[("x", "y", "z")[index]] if points.dtype.names else points[:, index]


def _xy(points):
    return np.column_stack((_column(points, 0), _column(points, 1)))


def _check_map_inputs(points, labels):
    if points.dtype.names:
        _require(points.ndim == 1, "structured points must be one-dimensional")
        for name in ("x", "y", "z"):
            _require(name in points.dtype.names, "point field is missing: " + name)
            dtype = points.dtype[name]
            _require(dtype.kind == "f" and dtype.itemsize == 4 and dtype.subdtype is None,
                     "original XYZ must be scalar float32 for exact bit preservation")
    else:
        _require(points.ndim == 2 and points.shape[1] >= 3 and
                 points.dtype.kind == "f" and points.dtype.itemsize == 4,
                 "points must be float32 Nx3/Nx4 or structured float32 XYZ")
    _require(labels.dtype == np.uint8 and labels.shape == (len(points),),
             "labels must be uint8, one per original point")


def _check_inputs(points, labels, confidence):
    _check_map_inputs(points, labels)
    _require(confidence.dtype == np.float32 and confidence.shape == (len(points),),
             "confidence must be float32, one per original point")


def _atomic(path, writer):
    partial = path.with_name(path.name + ".partial")
    _require(not partial.is_symlink(), "refusing a symlink temporary output: " + str(partial))
    try:
        with partial.open("wb") as stream:
            writer(stream)
        partial.replace(path)
    except BaseException:
        if not partial.is_symlink():
            partial.unlink(missing_ok=True)
        raise


def _header(count):
    return ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
            "FIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            "WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\n"
            "DATA binary\n" % (count, count)).encode("ascii")


def _payload_offset(path):
    with path.open("rb") as stream:
        while stream.tell() < 65536:
            line = stream.readline()
            _require(bool(line), "PCD DATA declaration is absent")
            if line.strip().startswith(b"DATA "):
                _require(line.strip() == b"DATA binary", "XYZRGB output must use DATA binary")
                return stream.tell()
    raise ValueError("PCD header exceeds expected size")


def verify_xyzrgb(path, points, labels, guard=None):
    """Check every XYZ bit pattern and every RGB against original-index labels."""
    path = Path(path)
    actual = read_pcd(path)
    _require(actual.dtype.names == ("x", "y", "z", "rgb"),
             "PCD must contain exactly x y z rgb, with no intensity field")
    for name in actual.dtype.names:
        _require(actual.dtype[name] == np.dtype("<f4"), "PCD fields must all be float32")
    _require(len(actual) == len(points), "output count differs from original point count")
    _require(path.stat().st_size == _payload_offset(path) + len(points) * 16,
             "PCD payload length differs from its exact point count")
    blue_count = 0
    for first in range(0, len(points), CHUNK_SIZE):
        if guard is not None:
            guard.check_stop()
        began = time.monotonic()
        last = min(first + CHUNK_SIZE, len(points))
        source, result = points[first:last], actual[first:last]
        lab = labels[first:last]
        _require(np.all(lab <= 2), "labels must use only 0 unknown, 1 non-road, 2 road")
        for index, name in enumerate(("x", "y", "z")):
            _require(np.array_equal(result[name].view("<u4"),
                                    _column(source, index).view("<u4")),
                     "%s bit mismatch in source rows %d:%d" % (name, first, last))
        packed = result["rgb"].view("<u4")
        road = lab == 2
        _require(np.all(packed[road] == BLUE), "a label-2 point is not pure blue")
        _require(np.all(packed[~road] == RED), "a label-0/1 point is not pure red")
        blue_count += int(np.count_nonzero(road))
        _checkpoint(guard, began)
    return {"status": "passed", "file": path.name, "input_points": len(points),
            "output_points": len(actual), "xyz_points_checked": len(points),
            "rgb_points_checked": len(points), "blue_points": blue_count,
            "red_points": len(points) - blue_count,
            "fields": ["x", "y", "z", "rgb"], "data": "binary",
            "xyz_comparison": "all original float32 bit patterns, in original order",
            "rgb_rule": "label 2 -> (0,0,255); label 0 or 1 -> (255,0,0)",
            "sampling": "none", "scope": "file consistency; not segmentation accuracy"}


def _write_and_verify(path, points, labels, confidence, guard):
    partial = path.with_name(path.name + ".partial")
    _require(not partial.is_symlink(), "refusing a symlink temporary PCD")
    counts = np.zeros(3, dtype=np.int64)
    confidence_sum = np.zeros(3, dtype=np.float64)
    confidence_count = np.zeros(3, dtype=np.int64)
    lower, upper = np.full(2, np.inf), np.full(2, -np.inf)
    try:
        with partial.open("wb") as stream:
            stream.write(_header(len(points)))
            for first in range(0, len(points), CHUNK_SIZE):
                if guard is not None:
                    guard.check_stop()
                began = time.monotonic()
                last = min(first + CHUNK_SIZE, len(points))
                source, lab = points[first:last], labels[first:last]
                _require(np.all(lab <= 2), "labels must be 0 unknown, 1 non-road, 2 road")
                buffer = np.empty(len(source), dtype=XYZRGB)
                for index, name in enumerate(("x", "y", "z")):
                    buffer[name] = _column(source, index)
                packed = np.full(len(source), RED, dtype="<u4")
                packed[lab == 2] = BLUE
                buffer["rgb"] = packed.view("<f4")
                buffer.tofile(stream)
                counts += np.bincount(lab, minlength=3)
                values = confidence[first:last]
                for code in range(3):
                    valid = (lab == code) & np.isfinite(values)
                    confidence_sum[code] += np.sum(values[valid], dtype=np.float64)
                    confidence_count[code] += int(np.count_nonzero(valid))
                xy = _xy(source)
                xy = xy[np.all(np.isfinite(xy), axis=1)]
                if len(xy):
                    lower = np.minimum(lower, np.min(xy, axis=0))
                    upper = np.maximum(upper, np.max(xy, axis=0))
                _checkpoint(guard, began)
        verification = verify_xyzrgb(partial, points, labels, guard)
        if guard is not None:
            guard.check_stop()
        partial.replace(path)
        verification["file"] = path.name
    except BaseException:
        if not partial.is_symlink():
            partial.unlink(missing_ok=True)
        raise
    extent = _map_extent(lower, upper)
    means = [float(confidence_sum[i] / confidence_count[i]) if confidence_count[i] else None
             for i in range(3)]
    return verification, counts, means, extent


def _map_extent(lower, upper):
    if not np.all(np.isfinite(lower)):
        lower, upper = np.array([0., 0.]), np.array([1., 1.])
    margin = .02 * np.maximum(upper - lower, 1.)
    return [float(lower[0] - margin[0]), float(upper[0] + margin[0]),
            float(lower[1] - margin[1]), float(upper[1] + margin[1])]


def _summarize_map(points, labels, guard):
    """Gather plot counts and common limits using bounded temporary arrays."""
    counts = np.zeros(3, dtype=np.int64)
    lower, upper = np.full(2, np.inf), np.full(2, -np.inf)
    for first in range(0, len(points), CHUNK_SIZE):
        if guard is not None:
            guard.check_stop()
        began = time.monotonic()
        last = min(first + CHUNK_SIZE, len(points))
        lab = labels[first:last]
        _require(np.all(lab <= 2), "labels must be 0 unknown, 1 non-road, 2 road")
        counts += np.bincount(lab, minlength=3)
        xy = _xy(points[first:last])
        xy = xy[np.all(np.isfinite(xy), axis=1)]
        if len(xy):
            lower = np.minimum(lower, np.min(xy, axis=0))
            upper = np.maximum(upper, np.max(xy, axis=0))
        _checkpoint(guard, began)
    return counts, _map_extent(lower, upper)


def _sample_red(points, labels, limit=140000):
    stride = max(1, int(np.ceil(len(points) / float(limit))))
    indices = np.arange(0, len(points), stride, dtype=np.int64)
    indices = indices[labels[indices] != 2]
    xy = _xy(points[indices])
    return xy[np.all(np.isfinite(xy), axis=1)]


def _sample_blue(points, labels, count, guard, limit=140000):
    stride = max(1, int(np.ceil(count / float(limit))))
    seen, parts = 0, []
    for first in range(0, len(points), CHUNK_SIZE):
        began = time.monotonic()
        last = min(first + CHUNK_SIZE, len(points))
        indices = np.flatnonzero(labels[first:last] == 2)
        take = indices[(-seen) % stride::stride]
        seen += len(indices)
        parts.append(_xy(points[first + take]).astype(np.float64))
        _checkpoint(guard, began)
    xy = np.concatenate(parts) if parts else np.empty((0, 2))
    return xy[np.all(np.isfinite(xy), axis=1)]


def _station_lines(stations):
    lines = []
    by_chain = {}
    for station in stations:
        by_chain.setdefault(str(station.get("chain_id", 0)), []).append(station)
    for chain, records in by_chain.items():
        trajectory, left, right = [], [], []
        for station in records:
            center = np.asarray(station.get("center", [np.nan] * 3), dtype=float)
            lateral = np.asarray(station.get("lateral", [np.nan] * 2), dtype=float)
            xy = center[:2] if len(center) >= 2 else np.full(2, np.nan)
            trajectory.append(xy)
            if station.get("valid", False) and len(lateral) >= 2:
                l, r = _float_or_nan(station.get("road_left")), _float_or_nan(station.get("road_right"))
                valid = np.all(np.isfinite(xy)) and np.all(np.isfinite(lateral[:2])) and np.isfinite(l + r) and l > r
                left.append(xy + lateral[:2] * l if valid else np.full(2, np.nan))
                right.append(xy + lateral[:2] * r if valid else np.full(2, np.nan))
            else:
                left.append(np.full(2, np.nan)); right.append(np.full(2, np.nan))
        lines.append((chain, np.asarray(trajectory), np.asarray(left), np.asarray(right)))
    return lines


def _map_axis(ax, red, blue, stations, extent, title, boundaries=True):
    if len(red):
        ax.scatter(red[:, 0], red[:, 1], s=.2, c="#ff0000", alpha=.35,
                   linewidths=0, rasterized=True, label="Non-road / unknown (sample)")
    if len(blue):
        ax.scatter(blue[:, 0], blue[:, 1], s=.45, c="#0000ff", alpha=.85,
                   linewidths=0, rasterized=True, label="Road (sample)")
    for number, (_, trajectory, left, right) in enumerate(_station_lines(stations)):
        if len(trajectory):
            ax.plot(trajectory[:, 0], trajectory[:, 1], color="#ee9a16", linewidth=.8,
                    label="Trajectory" if number == 0 else None)
        if boundaries and len(left):
            ax.plot(left[:, 0], left[:, 1], color="#00a990", linewidth=.65,
                    label="Left road boundary" if number == 0 else None)
            ax.plot(right[:, 0], right[:, 1], color="#a43dcc", linewidth=.65,
                    label="Right road boundary" if number == 0 else None)
    ax.set_xlim(extent[:2]); ax.set_ylim(extent[2:])
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("Original map X (m)"); ax.set_ylabel("Original map Y (m)")
    ax.set_title(title, fontsize=10); ax.grid(alpha=.15)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc="best", fontsize=7, markerscale=4)


def _new_figure(width, height, title=None):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    figure = Figure(figsize=(width, height), dpi=150, facecolor="white")
    FigureCanvasAgg(figure)
    if title is not None:
        figure.suptitle(title, fontsize=12, y=.98)
    return figure


def _save_figure(path, figure, guard, began, top=None):
    if top is None and getattr(figure, "_suptitle", None) is not None:
        # Reserve a fixed band rather than relying on tight_layout's automatic
        # suptitle handling, which overlaps equal-aspect map axes on this host.
        top = .90
    if top is None:
        figure.tight_layout()
    else:
        figure.tight_layout(rect=(.01, .01, .99, top), h_pad=3.0, w_pad=1.4)
    _atomic(path, lambda stream: figure.savefig(stream, format="png", dpi=150))
    figure.clear()
    _checkpoint(guard, began)


def _section_indices(stations):
    selected = []
    positions = np.array([_float_or_nan(row.get("pose_index", row.get("index", i)))
                          for i, row in enumerate(stations)], dtype=float)
    finite = np.flatnonzero(np.isfinite(positions))
    for desired in (25, 120, 249, 360, 501, 600, 700):
        if len(finite):
            match = int(finite[np.argmin(np.abs(positions[finite] - desired))])
            if match not in selected:
                selected.append(match)
    for predicate in (lambda r: not r.get("valid", False),
                      lambda r: r.get("valid", False) and r.get("interpolated", False)):
        match = next((i for i, row in enumerate(stations) if predicate(row)), None)
        if match is not None and match not in selected:
            selected.append(match)
    widths = []
    for i, row in enumerate(stations):
        if row.get("valid", False):
            width = _float_or_nan(row.get("road_left")) - _float_or_nan(row.get("road_right"))
            if np.isfinite(width) and width > 0:
                widths.append((width, i))
    if widths:
        widest = max(widths)[1]
        if widest not in selected:
            selected.append(widest)
    for index in np.linspace(0, max(0, len(stations) - 1), min(12, len(stations))).astype(int):
        if int(index) not in selected and len(selected) < 12:
            selected.append(int(index))
    return sorted(selected[:12])


def _cross_sections(path, stations, guard):
    began = time.monotonic()
    figure = _new_figure(16, 10)
    selected = _section_indices(stations)
    if not selected:
        figure.add_subplot(111).text(.5, .5, "No station profiles available",
                                    ha="center", va="center", transform=figure.transFigure)
    for panel, index in enumerate(selected):
        station = stations[index]
        ax = figure.add_subplot(3, 4, panel + 1)
        u = np.asarray(station.get("profile_u", []), dtype=float)
        z = np.asarray(station.get("profile_z", []), dtype=float)
        plane = np.asarray(station.get("plane", [0., 0., 0.]), dtype=float)
        reference_z = float(plane[2]) if len(plane) >= 3 and np.isfinite(plane[2]) else 0.
        if u.ndim == 1 and z.shape == u.shape and len(u):
            z = z - reference_z
            # NaNs deliberately break profile lines; no missing ground is filled.
            ax.plot(u, z, ".-", color="#707070", linewidth=.7, markersize=2, label="Ground profile")
            for side, color in (("left", "#00a990"), ("right", "#a43dcc")):
                for candidate_index, candidate in enumerate(station.get(side + "_candidates", [])):
                    position = _float_or_nan(candidate.get("u"))
                    if not np.isfinite(position):
                        continue
                    ax.axvline(position, color=color, linestyle=":", linewidth=.6, alpha=.65,
                               label=side.capitalize() + " candidates" if candidate_index == 0 else None)
                    road_z = _float_or_nan(candidate.get("road_z")) - reference_z
                    outside_z = _float_or_nan(candidate.get("outside_z")) - reference_z
                    if np.isfinite(road_z + outside_z):
                        ax.plot([position, position], [road_z, outside_z], ".-",
                                color=color, linewidth=1., markersize=3, alpha=.8)
            if station.get("valid", False):
                left = _float_or_nan(station.get("road_left"))
                right = _float_or_nan(station.get("road_right"))
                if np.isfinite(left + right) and left > right:
                    ax.axvspan(right, left, color="#0000ff", alpha=.07)
                    ax.plot(u, np.where((u >= right) & (u <= left), z, np.nan),
                            color="#0000ff", linewidth=1., label="Road interval")
                    ax.axvline(left, color="#00a990", linewidth=1.3, label="Final left")
                    ax.axvline(right, color="#a43dcc", linewidth=1.3, label="Final right")
        else:
            ax.text(.5, .5, "No profile", transform=ax.transAxes, ha="center")
        state = ("INTERPOLATED" if station.get("interpolated", False) else "VALID") if (
            station.get("valid", False)) else "UNKNOWN"
        reason = str(station.get("reason", "")).encode("ascii", "replace").decode("ascii")
        left, right = _float_or_nan(station.get("road_left")), _float_or_nan(station.get("road_right"))
        boundary_note = ("L=%.2f R=%.2f W=%.2f m" % (left, right, left - right)) if (
            station.get("valid", False) and np.isfinite(left + right)) else "No confirmed boundaries"
        reason_lines = textwrap.wrap(reason, width=42) or [""]
        if len(reason_lines) > 2:
            reason_lines = reason_lines[:2]
            reason_lines[-1] = reason_lines[-1][:39] + "..."
        ax.set_title("St %s | pose %s | %s\n%s\n%s" % (
            station.get("index", index), station.get("pose_index", "unknown"), state,
            boundary_note, "\n".join(reason_lines)), fontsize=7, pad=6)
        ax.set_xlabel("Lateral u (m); left positive", fontsize=8)
        ax.set_ylabel("Z - plane origin (m)", fontsize=8)
        ax.grid(alpha=.2); ax.tick_params(labelsize=7)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="best", fontsize=5)
    figure.suptitle("Road cross-sections: longitudinal slope removed; gaps remain unknown",
                   fontsize=12, y=.98)
    _save_figure(path, figure, guard, began, top=.88)
    return [int(i) for i in selected]


def write_section_previews(stations, output, guard=None):
    """Write only sample cross-sections; never read/write a full point map."""
    output = Path(output).resolve()
    _require(output == ROOT or ROOT in output.parents, "section previews must stay inside this workspace")
    output.mkdir(parents=True, exist_ok=True)
    stations = list(stations)
    if guard is not None:
        guard.wait_if_busy()
    selected = _cross_sections(output / "cross_sections.png", stations, guard)
    return {"files": ["cross_sections.png"], "size_pixels": [2400, 1500],
            "station_list_indices": selected,
            "stations": [{"station_index": int(stations[i]["index"]) if stations[i].get("index") is not None else i,
                          "pose_index": int(stations[i]["pose_index"]) if stations[i].get("pose_index") is not None else None,
                          "valid": bool(stations[i].get("valid", False)),
                          "interpolated": bool(stations[i].get("interpolated", False))}
                         for i in selected],
            "selection": "nearest pose indices 25,120,249,360,501,600,700 plus invalid/interpolated/widest"}


def _render_map_previews(points, labels, stations, output, guard, baseline_labels_path,
                         counts, extent):
    """Share rendering with full export without rescanning its known extent."""
    began = time.monotonic()
    red = _sample_red(points, labels)
    _checkpoint(guard, began)
    blue = _sample_blue(points, labels, int(counts[2]), guard)
    began = time.monotonic()
    figure = _new_figure(12, 8)
    _map_axis(figure.add_subplot(111), red, blue, stations, extent,
              "Geometry road draft: %d blue / %d total; all original points retained" % (counts[2], len(points)))
    _save_figure(output / "map_overview.png", figure, guard, began)
    comparison = None
    if baseline_labels_path is not None:
        baseline_path = Path(baseline_labels_path).resolve()
        loaded = np.load(baseline_path, allow_pickle=False, mmap_mode="r")
        if isinstance(loaded, np.lib.npyio.NpzFile):
            try:
                baseline_labels = loaded["label"]
            finally:
                loaded.close()
        else:
            baseline_labels = loaded
        _require(baseline_labels.shape == labels.shape, "baseline labels do not align with original map rows")
        baseline_blue_count = 0
        for first in range(0, len(labels), CHUNK_SIZE):
            began = time.monotonic()
            baseline_blue_count += int(np.count_nonzero(baseline_labels[first:first + CHUNK_SIZE] == 2))
            _checkpoint(guard, began)
        began = time.monotonic()
        baseline_red = _sample_red(points, baseline_labels)
        _checkpoint(guard, began)
        baseline_blue = _sample_blue(points, baseline_labels, baseline_blue_count, guard)
        began = time.monotonic()
        figure = _new_figure(16, 8,
            title="Same original map, coordinates and scale - point counts are not accuracy scores")
        _map_axis(figure.add_subplot(121), baseline_red, baseline_blue, stations, extent,
                  "Previous labels: %d blue points" % baseline_blue_count, boundaries=False)
        _map_axis(figure.add_subplot(122), red, blue, stations, extent,
                  "Geometry labels: %d blue points" % counts[2])
        _save_figure(output / "map_comparison.png", figure, guard, began)
        comparison = {"baseline_labels": str(baseline_path), "baseline_blue_points": baseline_blue_count,
                      "new_blue_points": int(counts[2]), "same_coordinate_limits": extent,
                      "interpretation": "classification extent comparison, not an accuracy measurement"}
    return {"files": ["map_overview.png"] + (["map_comparison.png"] if comparison is not None else []),
            "size_pixels": {"map_overview.png": [1800, 1200],
                            **({"map_comparison.png": [2400, 1200]} if comparison is not None else {})},
            "input_points": len(points), "unknown_points": int(counts[0]),
            "nonroad_points": int(counts[1]), "road_points": int(counts[2]),
            "red_points": int(counts[0] + counts[1]),
            "sampled_red_points": len(red), "sampled_blue_points": len(blue),
            "frame_id": "original_map", "coordinate_units": "metres",
            "coordinate_limits": extent, "comparison": comparison,
            "scope": "sampled visual inspection; not segmentation accuracy"}


def write_map_previews(points, labels, stations, output, guard=None,
                       baseline_labels_path=None):
    """Render only overview/comparison PNGs; leave point maps and reports alone.

    Original points and labels are read in bounded chunks to determine counts
    and common XY limits. Only a bounded sample is passed to the renderer.
    """
    output = Path(output).resolve()
    _require(output == ROOT or ROOT in output.parents, "map previews must stay inside this workspace")
    _require(not (output / "GlobalMap_road_blue.pcd").exists() and not (output / "road_grid.npz").exists(),
             "use a dedicated geometry output directory to preserve older semantic products")
    source_files = _source_files(points) | _source_files(labels)
    if baseline_labels_path is not None:
        source_files.add(Path(baseline_labels_path).resolve())
    names = ["map_overview.png"] + (["map_comparison.png"] if baseline_labels_path is not None else [])
    for name in names:
        target = output / name
        _require(target.resolve() not in source_files and
                 target.with_name(name + ".partial").resolve() not in source_files,
                 "refusing to overwrite a preview input")
    points, labels = np.asarray(points), np.asarray(labels)
    _check_map_inputs(points, labels)
    stations = list(stations)
    if guard is not None:
        guard.wait_if_busy()
    counts, extent = _summarize_map(points, labels, guard)
    output.mkdir(parents=True, exist_ok=True)
    return _render_map_previews(points, labels, stations, output, guard,
                                baseline_labels_path, counts, extent)


def create_geometry_products(points, labels, confidence, stations, output, guard=None,
                             baseline_labels_path=None):
    """Keep every original point; labels 0/1 are red and label 2 is blue.

    Stations use lateral=[-forward_y,forward_x], left-positive offsets, and
    profile_z in absolute local-map Z after removing longitudinal slope.
    Only valid station boundaries are plotted. Inputs and older products are
    read-only; use a dedicated output directory for this geometry version.
    """
    source_files = _source_files(points)
    output = Path(output).resolve()
    _require(output == ROOT or ROOT in output.parents, "all outputs must remain inside this workspace")
    _require(not (output / "GlobalMap_road_blue.pcd").exists() and not (output / "road_grid.npz").exists(),
             "use a dedicated geometry output directory to preserve older semantic products")
    output.mkdir(parents=True, exist_ok=True)
    target = output / "GlobalMap_XYZRGB.pcd"
    _require(target.resolve() not in source_files, "refusing to overwrite a source point map")
    _require(target.with_name(target.name + ".partial").resolve() not in source_files,
             "refusing to overwrite a source point map through a temporary file")
    points, labels, confidence = np.asarray(points), np.asarray(labels), np.asarray(confidence)
    _check_inputs(points, labels, confidence)
    stations = list(stations)
    if guard is not None:
        guard.wait_if_busy()
    verification, counts, means, extent = _write_and_verify(target, points, labels, confidence, guard)
    map_preview = _render_map_previews(points, labels, stations, output, guard,
                                       baseline_labels_path, counts, extent)
    comparison = map_preview["comparison"]
    section_preview = write_section_previews(stations, output, guard)
    verification["checked_at_utc"] = datetime.datetime.now(datetime.timezone.utc).isoformat()
    verification["frame_id"] = "original_map"
    verification["units"] = "metres"
    verification["input_points_removed"] = 0
    _atomic(output / "verification.json", lambda stream: stream.write(
        json.dumps(verification, ensure_ascii=False, indent=2, allow_nan=False).encode("utf-8")))
    return {"input_points": len(points), "output_points": len(points),
            "unknown_points": int(counts[0]), "nonroad_points": int(counts[1]),
            "road_points": int(counts[2]), "red_points": int(counts[0] + counts[1]),
            "mean_confidence_by_label_0_1_2": means,
            "frame_id": "original_map", "coordinate_units": "metres",
            "stations": len(stations),
            "valid_stations": sum(bool(s.get("valid", False)) for s in stations),
            "interpolated_stations": sum(bool(s.get("valid", False) and s.get("interpolated", False))
                                         for s in stations),
            "cross_section_station_list_indices": section_preview["station_list_indices"],
            "section_preview": section_preview,
            "map_preview": map_preview,
            "comparison": comparison, "verification": verification,
            "files": ["GlobalMap_XYZRGB.pcd", "verification.json", "map_overview.png",
                      "cross_sections.png"] + (["map_comparison.png"] if comparison is not None else []),
            "limitations": "geometry draft; no accuracy claim follows from more blue points"}
