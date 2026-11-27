"""Check every exported point/grid cell; write verification.json only on success.

Run after export finishes: python3 -B verify_outputs.py
"""
from workspace_runtime import activate
ROOT = activate()

import argparse
import datetime
import json
import logging
import os
from pathlib import Path
import sys
import tempfile
import time
for _thread_variable in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                         "NUMEXPR_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[_thread_variable] = "2"
import numpy as np
from pcd_io import read_pcd
from resource_guard import GuardStopped, ResourceGuard

CHUNK_SIZE = 100000
XYZI = ("x", "y", "z", "intensity")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_fields(points, name, colored=False):
    require(points.dtype.names is not None, name + ": structured PCD required")
    for field in XYZI + (("rgb",) if colored else ()):
        require(field in points.dtype.names, name + ": missing " + field)
        dtype = points.dtype[field]
        require(dtype.kind == "f" and dtype.itemsize == 4 and dtype.subdtype is None,
                name + ": expected scalar float32 " + field)


def check_xyzi(actual, expected, context):
    require(len(actual) == len(expected), context + ": point count mismatch")
    for field in XYZI:
        # Integer views check NaN payloads and signed zeros without float equality.
        require(np.array_equal(actual[field].view("<u4"), expected[field].view("<u4")),
                context + ": " + field + " differs from the original")


def verify_points(maps, output, guard):
    original = read_pcd(maps / "GlobalMap.pcd")
    corner = read_pcd(maps / "CornerMap.pcd")
    surface = read_pcd(maps / "SurfMap.pcd")
    colored = read_pcd(output / "GlobalMap_road_blue.pcd")
    roads = read_pcd(output / "road_only.pcd")
    removed = read_pcd(output / "removed_objects.pcd")
    clean_corner = read_pcd(output / "CornerMap_clean.pcd")
    clean_surface = read_pcd(output / "SurfMap_clean.pcd")
    for name, cloud in (("original", original), ("CornerMap", corner), ("SurfMap", surface),
                        ("CornerMap_clean", clean_corner), ("SurfMap_clean", clean_surface)):
        check_fields(cloud, name)
    for name, cloud in (("colored", colored), ("road_only", roads), ("removed", removed)):
        check_fields(cloud, name, colored=True)
    require(len(corner) + len(surface) == len(original),
            "CornerMap + SurfMap point counts differ from GlobalMap")
    with np.load(output / "labels.npz", allow_pickle=False) as archive:
        labels = archive["label"]
    require(labels.shape == (len(original),) and labels.dtype.kind in "iu",
            "labels must be integer values aligned to original GlobalMap rows")
    cursor = {"kept": 0, "road": 0, "removed": 0, "corner": 0, "surface": 0}
    label_counts = np.zeros(4, dtype=np.int64)
    segments = ((0, len(corner), corner, clean_corner, "corner"),
                (len(corner), len(original), surface, clean_surface, "surface"))
    last_log = time.monotonic()
    for first in range(0, len(original), CHUNK_SIZE):
        guard.check_stop()
        began = time.monotonic()
        last = min(first + CHUNK_SIZE, len(original))
        block, lab = original[first:last], labels[first:last]
        require(np.all((lab >= 0) & (lab <= 3)), "unknown label at source row %d" % first)
        label_counts += np.bincount(lab.astype(np.int64), minlength=4)
        keep_mask, road_mask, remove_mask = lab != 3, lab == 2, lab == 3
        expected = block[keep_mask]
        actual = colored[cursor["kept"]:cursor["kept"] + len(expected)]
        context = "full colored PCD, source rows %d:%d" % (first, last)
        check_xyzi(actual, expected, context)
        rgb = actual["rgb"].view("<u4")
        kept_road = road_mask[keep_mask]
        require(np.all(rgb[kept_road] == 255), context + ": road label is not pure blue")
        gray = rgb[~kept_road]
        channel = gray & 255
        require(np.all((channel >= 40) & (channel <= 200) &
                       (gray == ((channel << 16) | (channel << 8) | channel))),
                context + ": non-road point is not gray in [40,200]")
        cursor["kept"] += len(expected)
        for mask, cloud, name, color in ((road_mask, roads, "road", 255),
                                         (remove_mask, removed, "removed", 0xff0000)):
            expected = block[mask]
            actual = cloud[cursor[name]:cursor[name] + len(expected)]
            check_xyzi(actual, expected, name + ", source row %d" % first)
            require(np.all(actual["rgb"].view("<u4") == color), name + ": incorrect RGB")
            cursor[name] += len(expected)
        for segment_first, segment_last, source, cleaned, name in segments:
            lo, hi = max(first, segment_first), min(last, segment_last)
            if lo >= hi:
                continue
            source_block = source[lo - segment_first:hi - segment_first]
            global_block = block[lo - first:hi - first]
            check_xyzi(source_block, global_block, name + ": original GlobalMap partition")
            expected = global_block[labels[lo:hi] != 3]
            actual = cleaned[cursor[name]:cursor[name] + len(expected)]
            check_xyzi(actual, expected, name + "_clean, source row %d" % lo)
            cursor[name] += len(expected)
        guard.checkpoint(time.monotonic() - began)
        if time.monotonic() - last_log >= 30:
            print("VERIFY points %d/%d" % (last, len(original)), flush=True)
            last_log = time.monotonic()
    for name, cloud in (("kept", colored), ("road", roads), ("removed", removed),
                        ("corner", clean_corner), ("surface", clean_surface)):
        require(cursor[name] == len(cloud), name + ": extra/trailing output points")
    require(cursor["kept"] + cursor["removed"] == len(original), "retained/removed partition is incomplete")
    require(cursor["corner"] + cursor["surface"] == cursor["kept"], "clean feature/global counts differ")
    require(cursor["road"] == int(label_counts[2]) and cursor["removed"] == int(label_counts[3]),
            "road/removed counts differ from original-index labels")
    return {"input_points": len(original), "kept_points": cursor["kept"],
            "road_points": cursor["road"], "removed_points": cursor["removed"],
            "original_corner_points": len(corner), "original_surface_points": len(surface),
            "clean_corner_points": cursor["corner"], "clean_surface_points": cursor["surface"],
            "label_counts_0_1_2_3": label_counts.tolist(),
            "xyz_intensity_comparison": "all points, exact float32 bit patterns; original order"}


def pgm_header(path):
    tokens = []
    with path.open("rb") as stream:
        while len(tokens) < 4:
            require(stream.tell() < 65536, "PGM header is too large")
            char = stream.read(1)
            require(bool(char), "incomplete PGM header")
            if char == b"#":
                stream.readline()
                continue
            if char.isspace():
                continue
            token = bytearray(char)
            while True:
                char = stream.read(1)
                require(bool(char), "incomplete PGM header token")
                if char.isspace():
                    break
                token.extend(char)
                require(len(token) < 64, "PGM header token is too large")
            tokens.append(bytes(token))
        if char == b"\r" and stream.read(1) != b"\n":
            stream.seek(-1, 1)
        offset = stream.tell()
    require(tokens[0] == b"P5", "drivable_area.pgm must be binary P5")
    width, height, maximum = map(int, tokens[1:])
    require(width > 0 and height > 0 and maximum == 255, "invalid PGM dimensions/maximum")
    require(path.stat().st_size == offset + width * height, "PGM payload length mismatch")
    return height, width, offset


def sparse_positions(keys, queries, context):
    positions = np.searchsorted(keys, queries)
    require(np.all(positions < len(keys)), context + ": cell absent from sparse diagnostics")
    require(np.array_equal(keys[positions], queries), context + ": cell keys mismatch")
    return positions


def verify_grid(output, guard):
    with np.load(output / "road_grid.npz", allow_pickle=False) as archive:
        occupancy, keys = archive["occupancy"], archive["cell_keys"]
        support, blocked, road = archive["blue_point_support_cells"], archive["blocked_cells"], archive["road_cells"]
        shape, origin = archive["grid_shape"], archive["grid_origin"]
        resolution, frame = float(archive["grid_resolution"]), str(archive["frame_id"].item())
    require(occupancy.ndim == 2 and occupancy.shape == tuple(shape), "occupancy/grid_shape mismatch")
    require(origin.shape == (2,) and np.all(np.isfinite(origin)) and
            np.isfinite(resolution) and resolution > 0, "invalid local metric origin/resolution")
    require(frame == "original_map", "unexpected grid frame; original_map local coordinates required")
    require(keys.ndim == 1 and keys.dtype.kind in "iu", "sparse cell keys must be integer 1D")
    for name, values in (("blue support", support), ("blocked", blocked), ("road", road)):
        require(values.shape == keys.shape and values.dtype == np.bool_, name + ": sparse alignment/type mismatch")
    flat = occupancy.ravel()
    counts = {"free": 0, "blocked": 0, "unknown": 0}
    for first in range(0, len(keys), CHUNK_SIZE):
        guard.check_stop()
        began = time.monotonic()
        last = min(first + CHUNK_SIZE, len(keys))
        block_keys = keys[first:last]
        require(np.all((block_keys >= 0) & (block_keys < len(flat))), "sparse cell key outside grid")
        require(np.all(block_keys[1:] > block_keys[:-1]) and
                (first == 0 or keys[first] > keys[first - 1]), "sparse keys are not sorted and unique")
        values = flat[block_keys]
        require(np.all((values == 0) == road[first:last]), "road_cells disagree with occupancy")
        require(np.all((values == 100) == blocked[first:last]), "blocked_cells disagree with occupancy")
        guard.checkpoint(time.monotonic() - began)
    pgm = output / "drivable_area.pgm"
    height, width, offset = pgm_header(pgm)
    require((height, width) == occupancy.shape, "PGM/grid dimensions differ")
    image = np.memmap(pgm, mode="r", dtype=np.uint8, offset=offset, shape=(width * height,))
    for first in range(0, len(flat), CHUNK_SIZE):
        guard.check_stop()
        began = time.monotonic()
        last = min(first + CHUNK_SIZE, len(flat))
        values = flat[first:last]
        require(np.all((values == -1) | (values == 0) | (values == 100)), "invalid occupancy value")
        free_ids = first + np.flatnonzero(values == 0)
        free_positions = sparse_positions(keys, free_ids, "free grid")
        require(np.all(support[free_positions] & ~blocked[free_positions] & road[free_positions]),
                "free cell lacks final blue-point support or is explicitly blocked")
        occupied_ids = first + np.flatnonzero(values == 100)
        occupied_positions = sparse_positions(keys, occupied_ids, "blocked grid")
        require(np.all(blocked[occupied_positions]), "blocked cell lacks explicit evidence")
        counts["free"] += len(free_ids)
        counts["blocked"] += len(occupied_ids)
        counts["unknown"] += int(np.count_nonzero(values == -1))
        # PGM row zero is the north/top of the grid; no transpose is allowed.
        image_indices = np.arange(first, last, dtype=np.int64)
        grid_values = occupancy[height - 1 - image_indices // width, image_indices % width]
        expected = np.full(last - first, 205, dtype=np.uint8)
        expected[grid_values == 0] = 254
        expected[grid_values == 100] = 0
        require(np.array_equal(image[first:last], expected), "PGM pixel values/vertical orientation differ")
        guard.checkpoint(time.monotonic() - began)
    return {"frame_id": frame, "units": "metres", "grid_shape_yx": [height, width],
            "grid_origin_xy": origin.tolist(), "resolution_m": resolution,
            "free_cells": counts["free"], "blocked_cells": counts["blocked"],
            "unknown_cells": counts["unknown"], "pgm_pixels_checked": len(flat),
            "free_cell_policy": "every free cell has final blue-point support and is not blocked"}


def write_report(path, report):
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=str(path.parent),
                                         prefix="verification.", suffix=".partial", delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(report, stream, ensure_ascii=False, indent=2)
            stream.write("\n")
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--maps", type=Path, default=ROOT / "pcd2")
    parser.add_argument("--output", type=Path, default=ROOT / "outputs")
    args = parser.parse_args()
    maps, output = args.maps.resolve(), args.output.resolve()
    require(output == ROOT or ROOT in output.parents, "verification output must stay inside this workspace")
    require(output.is_dir(), "export output directory does not exist")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    began = time.monotonic()
    with ResourceGuard() as guard:
        guard.wait_if_busy()
        point_stats = verify_points(maps, output, guard)
        grid_stats = verify_grid(output, guard)
        guard.check_stop()
        report = {"status": "passed", "checked_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
                  "elapsed_seconds": time.monotonic() - began, "chunk_size": CHUNK_SIZE,
                  "sampling": "none; all output points and all grid/PGM cells were checked",
                  "input_maps": str(maps), "output_directory": str(output),
                  "points": point_stats, "grid": grid_stats,
                  "scope": "file consistency only; segmentation accuracy and live navigation latency are not certified"}
        write_report(output / "verification.json", report)
    print("VERIFY PASSED " + json.dumps({"points": point_stats, "grid": grid_stats}), flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except GuardStopped as exc:
        print("Verification stopped: %s; verification.json was not updated" % exc, file=sys.stderr)
        sys.exit(128 + exc.signum if exc.signum else 130)
    except Exception as exc:
        print("Verification FAILED: %s; verification.json was not updated" % exc, file=sys.stderr)
        sys.exit(1)
