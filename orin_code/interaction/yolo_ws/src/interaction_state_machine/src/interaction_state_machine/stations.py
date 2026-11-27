"""Oriented station rectangles in map coordinates, without ROS dependencies."""

import math


class Station:
    def __init__(self, name, start, end, width=2.0):
        self.name = str(name)
        self.start = self._point(start)
        self.end = self._point(end)
        self.width = float(width)
        if not math.isfinite(self.width) or self.width <= 0:
            raise ValueError('Station width must be a positive finite number')
        dx = self.end[0] - self.start[0]
        dy = self.end[1] - self.start[1]
        self._length = math.hypot(dx, dy)
        if not math.isfinite(self._length) or self._length == 0:
            raise ValueError('Station start and end must be distinct finite points')
        self._ux = dx / self._length
        self._uy = dy / self._length

    def corners(self):
        """Return the four rectangle corners in boundary order."""
        offset_x = -self._uy * self.width / 2.0
        offset_y = self._ux * self.width / 2.0
        return (
            (self.start[0] + offset_x, self.start[1] + offset_y),
            (self.end[0] + offset_x, self.end[1] + offset_y),
            (self.end[0] - offset_x, self.end[1] - offset_y),
            (self.start[0] - offset_x, self.start[1] - offset_y),
        )

    @staticmethod
    def _point(value):
        if not isinstance(value, (list, tuple)) or len(value) != 2:
            raise ValueError('Station start/end must each contain exactly [x, y]')
        point = tuple(float(coordinate) for coordinate in value)
        if not all(math.isfinite(coordinate) for coordinate in point):
            raise ValueError('Station coordinates must be finite')
        return point

    def contains(self, x, y):
        if not math.isfinite(x) or not math.isfinite(y):
            return False
        dx = x - self.start[0]
        dy = y - self.start[1]
        along = dx * self._ux + dy * self._uy
        across = -dx * self._uy + dy * self._ux
        # Include all four edges despite floating-point projection roundoff.
        tolerance = 1e-9
        return (-tolerance <= along <= self._length + tolerance
                and abs(across) <= self.width / 2.0 + tolerance)


def load_stations(definitions):
    """Build the rectangles from the YAML `stations` list."""
    if not isinstance(definitions, list) or not definitions:
        raise ValueError('stations must be a nonempty list')
    stations = []
    for index, definition in enumerate(definitions):
        try:
            station = Station(
                definition['name'], definition['start'], definition['end'],
                definition.get('width', 2.0))
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            raise ValueError('Invalid station at index {}: {}'.format(index, error)) from error
        stations.append(station)
    return stations
