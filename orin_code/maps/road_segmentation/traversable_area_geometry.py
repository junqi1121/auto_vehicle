"""Raster geometry for complete semantic road limits, independent of ROS.

The outline is a mapped-traversable-area limit, not an assertion that every
edge is a physical kerb. All input blue cells remain part of the area.
"""


def reconstruct(seed, barrier, ground_nonroad, radius_cells=3):
    import numpy as np
    from scipy import ndimage
    yy, xx = np.mgrid[-radius_cells:radius_cells + 1,
                       -radius_cells:radius_cells + 1]
    disk = xx * xx + yy * yy <= radius_cells * radius_cells
    closed = ndimage.binary_closing(seed, structure=disk)
    # Never invent surface farther than the bounded support radius, cross a
    # reviewed physical edge, or overwrite same-height nonroad observations.
    distance = ndimage.distance_transform_edt(~seed)
    fill = closed & ~seed & (distance <= radius_cells)
    fill &= ~barrier & ~ground_nonroad
    result = seed | fill
    # Old partial-kerb raster samples can leave one-cell "obstacles" fully
    # surrounded by current road, with no red-ground evidence. They are
    # conflicting historical guide samples, not new nonroad islands. Fill
    # only tiny fully enclosed barrier-only holes; red-supported holes remain.
    holes, count = ndimage.label(~result)
    sizes = np.bincount(holes.ravel())
    for label in np.where((sizes > 0) & (sizes <= 3))[0]:
        if label == 0:
            continue
        yy, xx = np.nonzero(holes == label)
        touches_edge = ((yy == 0) | (yy == result.shape[0] - 1) |
                        (xx == 0) | (xx == result.shape[1] - 1)).any()
        if (not touches_edge and barrier[yy, xx].all() and
                not ground_nonroad[yy, xx].any() and
                (distance[yy, xx] <= radius_cells).all()):
            result[yy, xx] = True; fill[yy, xx] = True
    return result, fill


def trace_rings(mask):
    """Trace every exact cell edge, with traversable area always to the left.

    Diagonal-touch ambiguities turn left so four-connected components retain
    separate loops. Returns integer grid-corner vertices, including closure.
    """
    import numpy as np
    from collections import defaultdict
    height, width = mask.shape
    below = np.zeros_like(mask); below[1:] = mask[:-1]
    above = np.zeros_like(mask); above[:-1] = mask[1:]
    left = np.zeros_like(mask); left[:, 1:] = mask[:, :-1]
    right = np.zeros_like(mask); right[:, :-1] = mask[:, 1:]
    edges = []
    for neighbor, dx1, dy1, dx2, dy2, direction in (
            (below, 0, 0, 1, 0, 0), (right, 1, 0, 1, 1, 1),
            (above, 1, 1, 0, 1, 2), (left, 0, 1, 0, 0, 3)):
        yy, xx = np.nonzero(mask & ~neighbor)
        edges.extend(((int(x + dx1), int(y + dy1)),
                      (int(x + dx2), int(y + dy2)), direction)
                     for x, y in zip(xx, yy))
    outgoing = defaultdict(dict)
    for start, stop, direction in edges:
        outgoing[start][direction] = stop
    rings = []
    while outgoing:
        start = next(iter(outgoing))
        direction = next(iter(outgoing[start]))
        current = start
        vertices = [start]
        while True:
            following = outgoing[current].pop(direction)
            if not outgoing[current]:
                del outgoing[current]
            vertices.append(following)
            if following == start:
                break
            options = outgoing[following]
            direction = next(d for d in ((direction + 1) % 4, direction,
                                         (direction + 3) % 4, (direction + 2) % 4)
                             if d in options)
            current = following
        rings.append(np.asarray(vertices, np.int32))
    return rings


def signed_area(xy):
    import numpy as np
    return float(.5 * np.sum(xy[:-1, 0] * xy[1:, 1] -
                            xy[1:, 0] * xy[:-1, 1]))


def densify(xy, resolution, max_spacing=.10):
    import numpy as np
    # Integer-grid edges all have exactly the same physical length. Fixed
    # subdivisions avoid floating-point ceil artifacts and preserve corners.
    subdivisions = max(1, int(np.ceil(resolution / max_spacing)))
    fraction = np.arange(subdivisions, dtype=float) / subdivisions
    points = (xy[:-1, None, :] + fraction[None, :, None] *
              (xy[1:] - xy[:-1])[:, None, :]).reshape(-1, 2)
    return np.concatenate((points, xy[-1:]))


def cell_indices(xy, origin, resolution):
    import numpy as np
    # PCD coordinates are float32, but grid arithmetic must use float64:
    # rounding before floor can otherwise move exact near-gridline returns.
    return np.floor((np.asarray(xy, dtype=np.float64) -
                     np.asarray(origin, dtype=np.float64)) / resolution).astype(np.int32)


def write_xyzrgb(path, xyz, packed_color=0x00ff00):
    import numpy as np
    import os
    records = np.empty(len(xyz), dtype=[(n, '<f4') for n in ('x', 'y', 'z', 'rgb')])
    for axis, name in enumerate(('x', 'y', 'z')):
        records[name] = xyz[:, axis]
    records['rgb'] = np.full(len(xyz), packed_color, '<u4').view('<f4')
    header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\n'
              'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\n'
              'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n') % (len(xyz), len(xyz))
    temporary = path.with_suffix('.pcd.partial')
    with temporary.open('wb') as stream:
        stream.write(header.encode('ascii')); records.tofile(stream)
    os.replace(temporary, path)
