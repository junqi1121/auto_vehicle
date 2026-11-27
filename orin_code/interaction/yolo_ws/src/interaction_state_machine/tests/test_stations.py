import math
from pathlib import Path
import unittest

import yaml

from interaction_state_machine.stations import Station, load_stations


class StationTest(unittest.TestCase):
    def test_total_width_and_inclusive_sides(self):
        station = Station('test', [0, 0], [10, 0], 2.0)
        for point in ((5, 0), (5, 1), (5, -1), (0, 1), (10, -1)):
            self.assertTrue(station.contains(*point), point)
        for point in ((5, 1.001), (5, -1.001)):
            self.assertFalse(station.contains(*point), point)

    def test_no_extension_beyond_start_or_end(self):
        station = Station('test', [0, 0], [10, 0], 2.0)
        for point in ((0, 0), (10, 0), (0, -1), (10, 1)):
            self.assertTrue(station.contains(*point), point)
        for point in ((-0.01, 0), (10.01, 0), (-0.01, 0.5), (10.01, 0.5)):
            self.assertFalse(station.contains(*point), point)

    def test_rotated_rectangle_uses_perpendicular_width(self):
        station = Station('diagonal', [0, 0], [3, 4], 2.0)
        for point in ((1.5, 2), (0.7, 2.6), (2.3, 1.4), (-0.8, 0.6), (3.8, 3.4)):
            self.assertTrue(station.contains(*point), point)
        for point in ((0, 4), (3, 0), (0.692, 2.606), (2.308, 1.394)):
            self.assertFalse(station.contains(*point), point)

    def test_reversing_start_and_end_preserves_the_area(self):
        forward = Station('forward', [-7, 2], [5, -3], 2.0)
        backward = Station('backward', [5, -3], [-7, 2], 2.0)
        for x in range(-10, 10):
            for y in range(-6, 6):
                self.assertEqual(forward.contains(x, y), backward.contains(x, y))

    def test_yaml_contains_the_requested_stations_and_frames(self):
        path = Path(__file__).resolve().parents[1] / 'config/stations.yaml'
        with path.open() as stream:
            config = yaml.safe_load(stream)
        self.assertEqual(config['map_frame'], 'map')
        self.assertEqual(config['robot_frame'], 'base_link')
        stations = load_stations(config['stations'])
        expected = (
            ('station1', (-34.518, -121.319), (-29.778, -153.40)),
            ('station2', (-115.731, -151.860), (-124.486, -117.024)),
            ('station3', (-90.054, 93.313), (-82.950, 67.689)),
        )
        self.assertEqual(len(stations), len(expected))
        for station, (name, start, end) in zip(stations, expected):
            with self.subTest(station=name):
                self.assertEqual((station.name, station.start, station.end, station.width),
                                 (name, start, end, 2.0))
                midpoint = ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2)
                self.assertTrue(station.contains(*start))
                self.assertTrue(station.contains(*end))
                self.assertTrue(station.contains(*midpoint))
                dx, dy = end[0] - start[0], end[1] - start[1]
                length = math.hypot(dx, dy)
                for distance in (-1.0, 1.0):
                    self.assertTrue(station.contains(
                        midpoint[0] - distance * dy / length,
                        midpoint[1] + distance * dx / length))
                for distance in (-1.01, 1.01):
                    self.assertFalse(station.contains(
                        midpoint[0] - distance * dy / length,
                        midpoint[1] + distance * dx / length))

    def test_invalid_geometry_is_rejected(self):
        for start, end, width in (
                ([0, 0], [0, 0], 2), ([0, 0], [1, 0], 0),
                ([0, 0], [1, 0], -2), ([0, 0], [1, 0], float('nan')),
                ([float('inf'), 0], [1, 0], 2), ([0], [1, 0], 2)):
            with self.subTest(start=start, end=end, width=width):
                with self.assertRaises(ValueError):
                    Station('invalid', start, end, width)

    def test_invalid_station_list_reports_configuration_error(self):
        for definitions in (None, {}, [], [{}], [None]):
            with self.subTest(definitions=definitions):
                with self.assertRaises(ValueError):
                    load_stations(definitions)

    def test_nonfinite_position_is_outside(self):
        station = Station('test', [0, 0], [10, 0], 2.0)
        self.assertFalse(station.contains(float('nan'), 0))
        self.assertFalse(station.contains(5, float('inf')))


if __name__ == '__main__':
    unittest.main()
