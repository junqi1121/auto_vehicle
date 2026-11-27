"""ROS-independent, conservative curb-to-OccupancyGrid rasterization.

No road fill or obstacle clearing occurs here. A cell is occupied when its
closed XY rectangle intersects a supported boundary, including corner touches.
The optional uncertainty margin expands that rectangle in both XY directions;
it is not robot-footprint inflation. Grid coordinates include origin yaw.
"""
import json
import math
from collections import defaultdict


class BoundaryError(ValueError):
    pass


def validate_topic_routes(input_grid, input_valid, output_grid, output_valid):
    """Names must first be resolved by ROS, including namespaces/remappings."""
    routes = (input_grid, input_valid, output_grid, output_valid)
    if any(not isinstance(name, str) or not name.startswith('/') for name in routes):
        raise BoundaryError('topic routes must be fully resolved ROS names')
    if len(set(routes)) != len(routes):
        raise BoundaryError('input/output grid and validity topics must all differ; feedback is forbidden')


def _finite(values):
    return all(isinstance(v, (int, float)) and not isinstance(v, bool)
               and math.isfinite(v) for v in values)


def clip_segment(a, b, rectangle):
    """Liang--Barsky clipping; bounded work even for extremely long edges."""
    xmin, ymin, xmax, ymax = rectangle
    dx, dy = b[0] - a[0], b[1] - a[1]
    low, high = 0.0, 1.0
    for p, q in ((-dx, a[0]-xmin), (dx, xmax-a[0]),
                 (-dy, a[1]-ymin), (dy, ymax-a[1])):
        if p == 0.0:
            if q < 0.0:
                return None
        else:
            ratio = q / p
            if p < 0.0:
                low = max(low, ratio)
            else:
                high = min(high, ratio)
            if low > high:
                return None
    return ((a[0]+low*dx, a[1]+low*dy),
            (a[0]+high*dx, a[1]+high*dy))


def supercover(a, b, width, height):
    """All cells touched by an XY line in cell coordinates, clipped first."""
    clipped = clip_segment(a, b, (0., 0., float(width), float(height)))
    if clipped is None:
        return set()
    a, b = clipped
    dx, dy = b[0]-a[0], b[1]-a[1]
    times = [0., 1.]
    for start, end, delta in ((a[0], b[0], dx), (a[1], b[1], dy)):
        if delta != 0.:
            for boundary in range(int(math.floor(min(start, end)))+1,
                                  int(math.ceil(max(start, end)))):
                t = (boundary-start)/delta
                if 0. < t < 1.:
                    times.append(t)
    times = sorted(set(times))
    cells = set()

    def add_at(t):
        x, y = a[0]+t*dx, a[1]+t*dy
        ix, iy = math.floor(x), math.floor(y)
        xs, ys = {ix}, {iy}
        # Closed-cell convention marks both sides of aligned boundaries and
        # all four touching cells at an exact corner; diagonal leaks cannot
        # result from point spacing or line direction.
        if abs(x-round(x)) < 1.e-8:
            xs.update((int(round(x))-1, int(round(x))))
        if abs(y-round(y)) < 1.e-8:
            ys.update((int(round(y))-1, int(round(y))))
        for cx in xs:
            for cy in ys:
                if 0 <= cx < width and 0 <= cy < height:
                    cells.add(cy*width+cx)

    for t in times:
        add_at(t)
    for left, right in zip(times, times[1:]):
        add_at((left+right)*.5)
    return cells


class BoundaryIndex:
    def __init__(self, document, enable_inferred=True, bin_size=10.):
        if not isinstance(document, dict) or document.get('schema_version') != 1:
            raise BoundaryError('boundary schema_version must be 1')
        self.frame = document.get('frame_id', '').lstrip('/')
        if not self.frame:
            raise BoundaryError('missing boundary frame_id')
        segments = document.get('segments')
        if not isinstance(segments, list) or not segments:
            raise BoundaryError('boundary segments must be a nonempty list')
        self.edges, self.bins, self.long_edges = [], defaultdict(list), []
        self.bin_size = float(bin_size)
        if not math.isfinite(self.bin_size) or self.bin_size <= 0.:
            raise BoundaryError('invalid spatial bin size')
        self.segment_count = 0
        self.inferred_count = 0
        ids = set()
        for segment in segments:
            if not isinstance(segment, dict):
                raise BoundaryError('each segment must be an object')
            sid = segment.get('id')
            if not isinstance(sid, (str, int)) or isinstance(sid, bool) or sid in ids:
                raise BoundaryError('segment ids must exist and be unique')
            ids.add(sid)
            status = segment.get('status')
            enabled = segment.get('planner_enabled')
            confidence = segment.get('confidence')
            if status not in ('confirmed', 'inferred', 'uncertain'):
                raise BoundaryError('unsupported boundary status')
            if not isinstance(enabled, bool):
                raise BoundaryError('planner_enabled must be boolean')
            if not _finite([confidence]) or not 0. <= confidence <= 1.:
                raise BoundaryError('confidence must be finite within [0,1]')
            if not isinstance(segment.get('source'), str) or not segment['source']:
                raise BoundaryError('segment source must be recorded')
            xyz = segment.get('xyz')
            if not isinstance(xyz, list) or len(xyz) < 2:
                raise BoundaryError('a boundary requires at least two XYZ vertices')
            if any(not isinstance(p, (list, tuple)) or len(p) != 3 or
                   not _finite(p) for p in xyz):
                raise BoundaryError('boundary XYZ vertices must be finite triples')
            if status == 'uncertain' and enabled:
                raise BoundaryError('uncertain boundary must not be planner_enabled')
            if not enabled or (status == 'inferred' and not enable_inferred):
                continue
            self.segment_count += 1
            self.inferred_count += int(status == 'inferred')
            for a, b in zip(xyz, xyz[1:]):
                if a[:2] == b[:2]:
                    continue
                index = len(self.edges)
                if index >= 200000:
                    raise BoundaryError('too many boundary edges')
                self.edges.append((tuple(a[:2]), tuple(b[:2])))
                ix0 = math.floor(min(a[0], b[0])/self.bin_size)
                ix1 = math.floor(max(a[0], b[0])/self.bin_size)
                iy0 = math.floor(min(a[1], b[1])/self.bin_size)
                iy1 = math.floor(max(a[1], b[1])/self.bin_size)
                if (ix1-ix0+1)*(iy1-iy0+1) > 4096:
                    self.long_edges.append(index)
                    if len(self.long_edges) > 512:
                        raise BoundaryError('too many unusually long boundary edges')
                    continue
                for ix in range(ix0, ix1+1):
                    for iy in range(iy0, iy1+1):
                        self.bins[(ix, iy)].append(index)
        if not self.edges:
            raise BoundaryError('no enabled nonzero boundary edges')

    @classmethod
    def load(cls, path, enable_inferred=True):
        with open(path, 'r', encoding='utf-8') as stream:
            text = stream.read(32*1024*1024+1)
        if len(text) > 32*1024*1024:
            raise BoundaryError('boundary JSON exceeds 32 MiB')
        return cls(json.loads(text), enable_inferred=enable_inferred)

    def query(self, bounds):
        xmin, ymin, xmax, ymax = bounds
        ix0, ix1 = math.floor(xmin/self.bin_size), math.floor(xmax/self.bin_size)
        iy0, iy1 = math.floor(ymin/self.bin_size), math.floor(ymax/self.bin_size)
        result = set(self.long_edges)
        if (ix1-ix0+1)*(iy1-iy0+1) > 100000:
            # Large but valid grids remain bounded by the actual static data.
            return range(len(self.edges))
        for ix in range(ix0, ix1+1):
            for iy in range(iy0, iy1+1):
                result.update(self.bins.get((ix, iy), ()))
        return result


class GridGeometry:
    def __init__(self, width, height, resolution, origin, quaternion,
                 frame_id, max_grid_cells=500000):
        if (not isinstance(width, int) or not isinstance(height, int) or
                isinstance(width, bool) or isinstance(height, bool) or
                width <= 0 or height <= 0 or width*height > max_grid_cells):
            raise BoundaryError('invalid or oversized grid dimensions')
        if not _finite([resolution]) or resolution <= 0.:
            raise BoundaryError('invalid grid resolution')
        if len(origin) != 3 or len(quaternion) != 4 or not _finite(origin+quaternion):
            raise BoundaryError('grid origin must be finite')
        qx, qy, qz, qw = quaternion
        if abs(sum(q*q for q in quaternion)-1.) > 1.e-4:
            raise BoundaryError('grid origin quaternion is not normalized')
        if abs(qx) > 1.e-6 or abs(qy) > 1.e-6:
            raise BoundaryError('grid origin must have planar yaw only')
        if not isinstance(frame_id, str) or not frame_id.lstrip('/'):
            raise BoundaryError('missing grid frame')
        yaw = math.atan2(2.*qw*qz, 1.-2.*qz*qz)
        self.width, self.height, self.resolution = width, height, resolution
        self.origin, self.c, self.s = origin, math.cos(yaw), math.sin(yaw)
        self.frame = frame_id.lstrip('/')

    def grid_xy(self, xy):
        dx, dy = xy[0]-self.origin[0], xy[1]-self.origin[1]
        return ((self.c*dx+self.s*dy)/self.resolution,
                (-self.s*dx+self.c*dy)/self.resolution)

    def map_xy(self, xy):
        x, y = xy[0]*self.resolution, xy[1]*self.resolution
        return (self.origin[0]+self.c*x-self.s*y,
                self.origin[1]+self.s*x+self.c*y)

    def bounds(self, margin):
        vertices = [self.map_xy(p) for p in
                    ((0, 0), (0, self.height), (self.width, 0),
                     (self.width, self.height))]
        return (min(p[0] for p in vertices)-margin,
                min(p[1] for p in vertices)-margin,
                max(p[0] for p in vertices)+margin,
                max(p[1] for p in vertices)+margin)


def overlay_cells(index, grid, data, margin_m=0.):
    if index.frame != grid.frame:
        raise BoundaryError('grid and boundary frame mismatch; no implicit TF applied')
    if not _finite([margin_m]) or not 0. <= margin_m <= .2:
        raise BoundaryError('boundary_margin_m must be in [0,0.2] metres')
    if len(data) != grid.width*grid.height:
        raise BoundaryError('grid data length differs from dimensions')
    if any(not isinstance(v, int) or isinstance(v, bool) or v < -1 or v > 100 for v in data):
        raise BoundaryError('grid occupancy values must be integers in [-1,100]')
    output = list(data)
    marked = set()
    candidates = index.query(grid.bounds(margin_m*math.sqrt(2.)+1.e-8))
    edge_count = 0
    margin = margin_m/grid.resolution
    for edge_id in candidates:
        edge_count += 1
        a, b = [grid.grid_xy(p) for p in index.edges[edge_id]]
        if margin == 0.:
            marked.update(supercover(a, b, grid.width, grid.height))
            continue
        clipped = clip_segment(a, b, (-margin, -margin,
                                     grid.width+margin, grid.height+margin))
        if clipped is None:
            continue
        # Shift into a temporary padded grid, so an entirely outside edge can
        # still mark a cell when its requested uncertainty margin touches it.
        pad = int(math.ceil(margin))+1
        padded_a = (clipped[0][0]+pad, clipped[0][1]+pad)
        padded_b = (clipped[1][0]+pad, clipped[1][1]+pad)
        stride = grid.width+2*pad
        base = supercover(padded_a, padded_b, stride, grid.height+2*pad)
        nearby = set()
        n = int(math.ceil(margin))
        for cell in base:
            x, y = cell % stride-pad, cell//stride-pad
            for nx in range(max(0, x-n), min(grid.width, x+n+1)):
                for ny in range(max(0, y-n), min(grid.height, y+n+1)):
                    nearby.add(ny*grid.width+nx)
        for cell in nearby:
            x, y = cell % grid.width, cell//grid.width
            if clip_segment(a, b, (x-margin, y-margin,
                                   x+1.+margin, y+1.+margin)) is not None:
                marked.add(cell)
    for cell in marked:
        output[cell] = 100
    return output, {'candidate_edges': edge_count, 'boundary_cells': len(marked),
                    'new_occupied_cells': sum(data[k] != 100 for k in marked)}


class ValidityGate:
    """Bool-input protocol: no expiry; an error requires a new successful grid.

    The ROS adapter publishes the replacement grid *before* calling grid_ok().
    Separate grid/Bool ROS topics have no shared timestamp or atomic delivery.
    This gate cannot serve as a process-crash watchdog.
    """
    def __init__(self, boundary_ok=True):
        self.boundary_ok = bool(boundary_ok)
        self.raw_valid = False
        self.have_grid = False

    @property
    def valid(self):
        return self.boundary_ok and self.raw_valid and self.have_grid

    def set_raw(self, value):
        self.raw_valid = bool(value)
        return self.valid

    def grid_ok(self):
        self.have_grid = True
        return self.valid

    def grid_failed(self):
        self.have_grid = False
        return False
