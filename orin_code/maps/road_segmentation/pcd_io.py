"""Small, bounded-memory readers and writers for binary PCD point maps."""

from __future__ import annotations

import os
import time
from pathlib import Path
from typing import Optional, Sequence, Union

import numpy as np


PathLike = Union[str, os.PathLike]
_XYZI = ("x", "y", "z", "intensity")
_TYPES = {("F", 4): "<f4", ("F", 8): "<f8",
          ("I", 1): "i1", ("I", 2): "<i2", ("I", 4): "<i4", ("I", 8): "<i8",
          ("U", 1): "u1", ("U", 2): "<u2", ("U", 4): "<u4", ("U", 8): "<u8"}


def read_pcd(path: PathLike, mmap: bool = True) -> np.ndarray:
    """Read PCD into a structured array, retaining field names and precision.

    Binary data is read-only memory mapped by default. ASCII is supported for
    small auxiliary files; binary_compressed is deliberately unsupported.
    Numeric scalar and COUNT>1 fields are accepted, including pose/time fields.
    """
    path = Path(path)
    header = {}
    with path.open("rb") as stream:
        while True:
            line = stream.readline(65537)
            if not line or len(line) > 65536 or stream.tell() > 65536:
                raise ValueError(f"invalid or incomplete PCD header: {path}")
            try:
                fields = line.decode("ascii").strip().split()
            except UnicodeDecodeError as exc:
                raise ValueError(f"non-ASCII PCD header: {path}") from exc
            if not fields or fields[0].startswith("#"):
                continue
            key = fields[0].upper()
            header[key] = fields[1:]
            if key == "DATA":
                offset = stream.tell()
                break
    try:
        names = header["FIELDS"]
        sizes = [int(x) for x in header["SIZE"]]
        kinds = [x.upper() for x in header["TYPE"]]
        counts = [int(x) for x in header.get("COUNT", ["1"] * len(names))]
        width = int(header.get("WIDTH", header.get("POINTS", ["0"]))[0])
        height = int(header.get("HEIGHT", ["1"])[0])
        npoints = int(header.get("POINTS", [str(width * height)])[0])
        encoding = header["DATA"][0].lower()
    except (KeyError, IndexError, ValueError) as exc:
        raise ValueError(f"invalid PCD metadata: {path}") from exc
    if not names or not len(names) == len(sizes) == len(kinds) == len(counts):
        raise ValueError("PCD FIELDS/SIZE/TYPE/COUNT lengths differ")
    if len(set(names)) != len(names):
        raise ValueError("duplicate PCD field names are unsupported")
    if npoints < 0 or width < 0 or height < 1 or width * height != npoints:
        raise ValueError("PCD WIDTH/HEIGHT/POINTS are inconsistent")
    descriptors = []
    for name, size, kind, count in zip(names, sizes, kinds, counts):
        if count < 1 or (kind, size) not in _TYPES:
            raise ValueError(f"unsupported PCD field {name}: {kind}/{size}/{count}")
        scalar = _TYPES[(kind, size)]
        descriptors.append((name, scalar) if count == 1 else (name, scalar, (count,)))
    dtype = np.dtype(descriptors)
    if encoding == "binary":
        expected = offset + npoints * dtype.itemsize
        if path.stat().st_size < expected:
            raise ValueError(f"truncated binary PCD: {path}")
        if not npoints:
            return np.empty(0, dtype=dtype)
        if mmap:
            return np.memmap(path, mode="r", dtype=dtype, offset=offset, shape=(npoints,))
        with path.open("rb") as stream:
            stream.seek(offset)
            return np.fromfile(stream, dtype=dtype, count=npoints)
    if encoding == "ascii":
        if not npoints:
            return np.empty(0, dtype=dtype)
        with path.open("rb") as stream:
            stream.seek(offset)
            result = np.loadtxt(stream, dtype=dtype, ndmin=1)
        if len(result) != npoints:
            raise ValueError(f"ASCII PCD point count differs from header: {path}")
        return result
    raise ValueError(f"unsupported PCD DATA encoding: {encoding}")


def xyz_array(points: np.ndarray) -> np.ndarray:
    """Return Nx3 coordinates; call on slices to keep memory bounded."""
    points = np.asarray(points)
    if points.dtype.names:
        return np.column_stack([points[name] for name in ("x", "y", "z")])
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError("points must have x/y/z fields or shape Nx3/Nx4")
    return points[:, :3]


def _mask(mask: Optional[np.ndarray], count: int, name: str) -> Optional[np.ndarray]:
    if mask is None:
        return None
    mask = np.asarray(mask)
    if mask.dtype != np.bool_ or mask.shape != (count,):
        raise ValueError(f"{name} must be a boolean array of shape ({count},)")
    return mask


def _validate_points(points: np.ndarray) -> None:
    if points.dtype.names:
        if points.ndim != 1 or not all(name in points.dtype.names for name in _XYZI):
            raise ValueError("structured points must be 1D with x/y/z/intensity fields")
        for name in _XYZI:
            if points.dtype[name].subdtype is not None or points.dtype[name].kind not in "fiu":
                raise ValueError(f"{name} must be a scalar real numeric field")
    elif points.ndim != 2 or points.shape[1] != 4 or points.dtype.kind not in "fiu":
        raise ValueError("points must be a real numeric Nx4 array or structured XYZI")


def _header(count: int, colored: bool) -> bytes:
    fields = "x y z intensity" + (" rgb" if colored else "")
    nfields = 5 if colored else 4
    return ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
            f"FIELDS {fields}\nSIZE {' '.join(['4'] * nfields)}\n"
            f"TYPE {' '.join(['F'] * nfields)}\nCOUNT {' '.join(['1'] * nfields)}\n"
            f"WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {count}\nDATA binary\n").encode("ascii")


def _write(
    path: PathLike, points: np.ndarray, keep_mask: Optional[np.ndarray],
    road_mask: Optional[np.ndarray], chunk_size: int, guard: object,
    color: Optional[Sequence[int]], colored: bool,
) -> int:
    source_path = getattr(points, "filename", None)
    points = np.asarray(points)
    _validate_points(points)
    if isinstance(chunk_size, bool) or not isinstance(chunk_size, int) or chunk_size < 1:
        raise ValueError("chunk_size must be a positive integer")
    keep_mask = _mask(keep_mask, len(points), "keep_mask")
    road_mask = _mask(road_mask, len(points), "road_mask")
    constant = None
    if color is not None:
        if len(color) != 3 or any(isinstance(c, bool) or not isinstance(c, (int, np.integer))
                                  or c < 0 or c > 255 for c in color):
            raise ValueError("color must contain three integers in [0, 255]")
        constant = np.uint32((int(color[0]) << 16) | (int(color[1]) << 8) | int(color[2]))
    count = len(points) if keep_mask is None else int(np.count_nonzero(keep_mask))
    target = Path(path)
    partial = target.with_name(target.name + ".partial")
    if source_path is not None and Path(source_path).resolve() == target.resolve():
        raise ValueError("output must differ from the memory-mapped source PCD")
    dtype = np.dtype([(name, "<f4") for name in _XYZI] +
                     ([("rgb", "<f4")] if colored else []))
    target.parent.mkdir(parents=True, exist_ok=True)
    if guard is not None:
        guard.wait_if_busy()
    try:
        with partial.open("wb") as stream:
            stream.write(_header(count, colored))
            for start in range(0, len(points), chunk_size):
                if guard is not None:
                    guard.check_stop()
                began = time.monotonic()
                stop = min(start + chunk_size, len(points))
                selection = slice(None) if keep_mask is None else keep_mask[start:stop]
                chunk = points[start:stop][selection]
                output = np.empty(len(chunk), dtype=dtype)
                for index, name in enumerate(_XYZI):
                    source = chunk[name] if points.dtype.names else chunk[:, index]
                    with np.errstate(over="ignore", invalid="ignore"):
                        output[name] = source
                    # Original float32 fields copy directly, including their bit
                    # patterns. Reject silently rounded high-precision inputs.
                    if source.dtype.kind != "f" or source.dtype.itemsize > 4:
                        if source.dtype.kind in "iu":
                            with np.errstate(over="ignore", invalid="ignore"):
                                equal = output[name].astype(source.dtype) == source
                        else:
                            equal = output[name] == source
                        if source.dtype.kind == "f":
                            equal |= np.isnan(output[name]) & np.isnan(source)
                        if not np.all(equal):
                            raise ValueError(f"{name} cannot be preserved exactly as float32")
                if colored:
                    if constant is not None:
                        packed = np.full(len(chunk), constant, dtype="<u4")
                    else:
                        intensity = output["intensity"].astype(np.float64)
                        gray = 40 + (np.clip(intensity, 1, 255) - 1) * (160.0 / 254.0)
                        gray = np.rint(np.nan_to_num(gray, nan=40, posinf=200, neginf=40)).astype("<u4")
                        packed = (gray << 16) | (gray << 8) | gray
                    if road_mask is not None:
                        packed[road_mask[start:stop][selection]] = 255
                    output["rgb"] = packed.view("<f4")
                output.tofile(stream)
                if guard is not None:
                    guard.checkpoint(time.monotonic() - began)
        if guard is not None:
            guard.check_stop()
        os.replace(partial, target)
    except BaseException:
        partial.unlink(missing_ok=True)
        raise
    return count


def write_colored_pcd(
    path: PathLike, points: np.ndarray, keep_mask: Optional[np.ndarray],
    road_mask: Optional[np.ndarray] = None, chunk_size: int = 100000,
    guard: object = None, color: Optional[Sequence[int]] = None,
) -> int:
    """Write retained XYZI with packed RGB; road=True always uses pure blue.

    Non-road points use gray 40..200 mapped from intensity 1..255, or an explicit
    RGB ``color`` (e.g. (255, 0, 0) for removed points). Masks index the original
    input, and all retained points preserve input order and XYZI values.
    A .partial sibling is atomically renamed only after a complete write.
    """
    return _write(path, points, keep_mask, road_mask, chunk_size, guard, color, True)


def write_plain_pcd(
    path: PathLike, points: np.ndarray, keep_mask: Optional[np.ndarray] = None,
    chunk_size: int = 100000, guard: object = None,
) -> int:
    """Write original XYZI feature points selected by keep_mask, without RGB."""
    return _write(path, points, keep_mask, None, chunk_size, guard, None, False)
