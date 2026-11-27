"""Small synthetic checks; no real bag, map, model, GPU, or ROS node is used.

Run with ``python3 -B test_pipeline.py``. All fixture files and temporary output
stay under this workspace's .cache/tests; the run uses one numerical thread.
"""

import os
import sys

sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
for _name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
              "NUMEXPR_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[_name] = "1"
os.environ["CUDA_VISIBLE_DEVICES"] = ""
try:
    _nice = os.getpriority(os.PRIO_PROCESS, 0)
    if _nice < 19:
        os.nice(19 - _nice)
except (AttributeError, OSError):
    pass

from workspace_runtime import activate

ROOT = activate()

import contextlib
import io
from pathlib import Path
import tempfile
import unittest

import numpy as np
from PIL import Image

from bag_frames import Poses, camera_cloud, project
from map_fusion import fuse
from road_geometry import GeometryConfig, segment_road


def calibration():
    return {"K": [40., 0., 32., 0., 40., 32., 0., 0., 1.],
            "D": [0., 0., 0., 0., 0.],
            "T_camera_from_lidar": np.eye(4).tolist()}


def pose_records(angles=(0., 0., 0.)):
    dtype = [(name, "f8") for name in ("x", "y", "z", "roll", "pitch", "yaw", "time")]
    records = np.zeros(2, dtype=dtype)
    records["time"] = [0., 1.]
    records["roll"], records["pitch"], records["yaw"] = angles
    return records


class GeometryTransforms(unittest.TestCase):
    def test_optical_axis_and_lidar_forward_projection(self):
        cal = calibration()
        pixels, depth = project(np.array([[0., 0., 5.], [1., 0., 5.],
                                         [0., -1., 5.]]), cal)
        np.testing.assert_allclose(pixels, [[32., 32.], [40., 32.], [32., 24.]])
        np.testing.assert_allclose(depth, [5., 5., 5.])
        records = pose_records((0., 0., np.pi / 2))
        records["x"], records["y"], records["z"] = 10., 20., 3.
        poses = Poses(records)
        # Lidar +X is camera +Z, +Y is camera -X, +Z is camera -Y.
        extrinsic = np.array([[0., -1., 0., 0.], [0., 0., -1., 0.],
                              [1., 0., 0., 0.], [0., 0., 0., 1.]])
        cal["T_camera_from_lidar"] = extrinsic.tolist()
        camera = camera_cloud(np.array([[10., 25., 3.]]), poses, .5, cal)
        np.testing.assert_allclose(camera, [[0., 0., 5.]], atol=1e-12)
        np.testing.assert_allclose(project(camera, cal)[0], [[32., 32.]], atol=1e-12)
        # The lidar origin maps to the independently supplied camera translation.
        extrinsic[:3, 3] = [.2, -.1, 2.]
        cal["T_camera_from_lidar"] = extrinsic.tolist()
        origin = camera_cloud(np.array([[10., 20., 3.]]), poses, .5, cal)
        np.testing.assert_allclose(origin, [[.2, -.1, 2.]], atol=1e-12)
        np.testing.assert_allclose(project(origin, cal)[0], [[36., 30.]], atol=1e-12)

    def test_pose_euler_order_is_rz_ry_rx(self):
        roll, pitch, yaw = .31, -.22, .47
        cr, sr = np.cos(roll), np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)
        rx = np.array([[1., 0., 0.], [0., cr, -sr], [0., sr, cr]])
        ry = np.array([[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]])
        rz = np.array([[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]])
        records = pose_records((roll, pitch, yaw))
        records["x"] = [0., 2.]
        records["y"] = [0., 4.]
        rotation, translation = Poses(records).at(.25)
        np.testing.assert_allclose(rotation, rz.dot(ry).dot(rx), atol=1e-12)
        np.testing.assert_allclose(translation, [.5, 1., 0.], atol=1e-12)

    def test_motion_compensation_recovers_one_static_world_point(self):
        records = pose_records()
        records["x"] = [0., 1.]
        records["y"] = [0., 2.]
        records["yaw"] = [0., np.pi / 2]
        poses = Poses(records)
        world_point = np.array([4., 3., 1.])
        stamps = np.array([0., .5, 1.])
        local_points = []
        for stamp in stamps:
            angle = stamp * np.pi / 2
            c, s = np.cos(angle), np.sin(angle)
            rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
            local_points.append((world_point - [stamp, 2 * stamp, 0.]).dot(rotation))
        compensated = poses.world_cloud(np.asarray(local_points), stamps)
        np.testing.assert_allclose(compensated, np.tile(world_point, (3, 1)), atol=1e-12)
        self.assertEqual(poses.world_cloud(np.empty((0, 3)), np.empty(0)).shape, (0, 3))


class FakePoses:
    def at(self, _stamp):
        return np.eye(3), np.zeros(3)

    def world_cloud(self, xyz, _timestamps):
        return np.asarray(xyz)


class RecordingGuard:
    def __init__(self):
        self.checkpoints = 0

    def wait_if_busy(self):
        return None

    def checkpoint(self, elapsed):
        if elapsed < 0:
            raise AssertionError("negative batch duration")
        self.checkpoints += 1


class ConservativeRoadSeeds(unittest.TestCase):
    def test_raised_sidewalk_cannot_seed_itself_despite_visual_road(self):
        points = []
        is_sidewalk = []
        for ix in range(10):
            for iy in range(20):
                sidewalk = iy >= 15
                for dx, dy in ((.04, .04), (.04, .14), (.14, .04), (.14, .14)):
                    points.append((ix * .2 + dx, -1. + iy * .2 + dy,
                                   -2.05 + (.15 if sidewalk else 0.), 1.))
                    is_sidewalk.append(sidewalk)
        points = np.asarray(points, dtype=np.float32)
        sidewalk = np.asarray(is_sidewalk, dtype=bool)
        poses = np.array([[x, 0., 0.] for x in np.arange(.1, 2., .2)])
        visual = {"road": np.full(len(points), .99, dtype=np.float32),
                  "observations": np.full(len(points), 3, dtype=np.uint16),
                  "road_support": np.full(len(points), 3, dtype=np.uint16)}
        result = segment_road(points, poses, visual,
                              GeometryConfig(surface_start_index=0, chunk_size=512))
        self.assertTrue(result["ground_mask"][sidewalk].all())
        self.assertFalse(result["road_mask"][sidewalk].any())
        # These real road points are outside the seed corridor and require
        # propagation from nearby, visually confirmed road on the same level.
        far_road = ~sidewalk & (points[:, 1] > 1.4)
        self.assertTrue(far_road.any())
        self.assertTrue(result["road_mask"][far_road].all())
        diagnostics = result["diagnostics"]
        self.assertTrue((diagnostics["trajectory_distance"][diagnostics["seed_cells"]]
                         <= 1.25).all())
        self.assertGreater(diagnostics["seed_distance_rejected_count"], 0)

    def test_flat_terrain_stops_road_propagation(self):
        points = np.array([(ix * .2 + dx, iy * .2 + dy, -2.05, 1.)
                           for ix in range(8) for iy in range(8)
                           for dx, dy in ((.04, .04), (.04, .14), (.14, .04), (.14, .14))],
                          dtype=np.float32)
        grass = points[:, 1] >= .6
        poses = np.array([[x, .1, 0.] for x in np.arange(.1, 1.6, .2)])
        visual = {"road": np.where(grass, .01, .99).astype(np.float32),
                  "terrain": np.where(grass, .99, .01).astype(np.float32),
                  "observations": np.full(len(points), 3, dtype=np.uint16),
                  "road_support": np.where(grass, 0, 3).astype(np.uint16)}
        config = GeometryConfig(surface_start_index=0, chunk_size=512)
        result = segment_road(points, poses, visual, config)
        self.assertTrue(result["ground_mask"].all())
        self.assertTrue(result["road_mask"][~grass].all())
        self.assertFalse(result["road_mask"][grass].any())
        self.assertTrue(result["diagnostics"]["terrain_cells"].any())
        # Without terrain evidence this physically flat patch is reachable;
        # the barrier above must therefore come from the observed class.
        without_terrain = dict(visual)
        del without_terrain["terrain"]
        unknown = segment_road(points, poses, without_terrain, config)
        self.assertTrue(unknown["road_mask"][grass].all())
        self.assertFalse(unknown["diagnostics"]["terrain_cells"].any())


class FusionVisibility(unittest.TestCase):
    def setUp(self):
        fixture_root = ROOT / ".cache" / "tests"
        fixture_root.mkdir(parents=True, exist_ok=True)
        self.directory = tempfile.TemporaryDirectory(prefix="pipeline_", dir=str(fixture_root))
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name)
        maps = self.path / "maps"
        maps.mkdir()
        (maps / "GlobalMap.pcd").write_bytes(b"synthetic stat fixture, not a real PCD")
        (maps / "transformations.pcd").write_bytes(b"synthetic pose stat fixture")
        bag = self.path / "synthetic.bag"
        bag.write_bytes(b"synthetic bag stat fixture; never opened as ROS bag")
        self.output = self.path / "output"
        self.output.mkdir()
        self.config = {
            "maps": str(maps), "bag": str(bag), "output": str(self.output),
            "calibration": calibration(), "sampling": {"max_distance_m": 40.},
            "fusion": {"max_pixel_distance": 2.5, "road_probability": .80,
                       "removable_probability": .95,
                       "depth_absolute_tolerance_m": .30,
                       "depth_relative_tolerance": .02},
        }
        image_path = self.path / "image.png"
        Image.new("RGB", (64, 64), (60, 60, 60)).save(str(image_path))
        semantic_path = self.path / "semantics.npz"
        np.savez(str(semantic_path), road=np.zeros((64, 64), np.float32),
                 sidewalk=np.zeros((64, 64), np.float32),
                 terrain=np.zeros((64, 64), np.float32),
                 removable=np.full((64, 64), .99, np.float32),
                 label=np.full((64, 64), 13, np.uint8),
                 confidence=np.full((64, 64), .99, np.float32))
        self.record = {"valid": True, "index": 0, "image_time": .5,
                       "image_path": str(image_path), "semantics_path": str(semantic_path),
                       "cloud_path": str(self.path / "cloud.npz")}
        # Index 0: measured foreground; 1: background 0.4 m behind that return;
        # 2: a pixel with no nearby return; 3: known positive return 2 m beyond it.
        self.map = np.array([[0., 0., 10., 1.], [0., 0., 10.4, 1.],
                             [-6., -6., 10., 1.], [0., 0., 8., 1.]], np.float32)

    def run_fusion(self, scan):
        np.savez(self.record["cloud_path"], xyz=np.asarray(scan, np.float32),
                 timestamps=np.full(len(scan), .5))
        guard = RecordingGuard()
        with contextlib.redirect_stdout(io.StringIO()):
            result = fuse(self.map, FakePoses(), [self.record], self.config, guard)
        self.assertGreaterEqual(guard.checkpoints, 2)
        return result

    def test_loose_observation_cannot_delete_occluded_background(self):
        # 81 returns cover a small, flat front surface around the center pixel.
        uv = np.array([(u, v) for u in range(24, 41, 2) for v in range(24, 41, 2)])
        scan = np.column_stack(((uv[:, 0] - 32.) / 4.,
                                (uv[:, 1] - 32.) / 4., np.full(len(uv), 10.)))
        evidence = self.run_fusion(scan)
        self.assertEqual(int(evidence["observations"][0]), 1)
        self.assertEqual(int(evidence["remove_support"][0]), 1)
        # The loose 0.5 m observation tolerance admits the 0.4 m background.
        self.assertEqual(int(evidence["observations"][1]), 1)
        self.assertGreater(float(evidence["removable"][1]), .95)
        self.assertEqual(int(evidence["remove_support"][1]), 0)
        self.assertEqual(int(evidence["observations"][2]), 0)
        self.assertEqual(int(evidence["free_support"][2]), 0)
        self.assertEqual(int(evidence["free_support"][3]), 1)

    def test_no_returns_do_not_create_free_or_semantic_votes(self):
        evidence = self.run_fusion(np.empty((0, 3), dtype=np.float32))
        for field in ("observations", "road_support", "remove_support",
                      "free_support", "static_support"):
            self.assertFalse(evidence[field].any(), field)


if __name__ == "__main__":
    unittest.main(verbosity=2)
