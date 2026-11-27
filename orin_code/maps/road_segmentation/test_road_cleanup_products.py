"""Small exact-file regression checks for the separate road-band product."""

from workspace_runtime import activate
ROOT = activate()

from pathlib import Path
import tempfile
import unittest

import numpy as np
from geometry_products import _header
from pcd_io import read_pcd
import road_cleanup_products as products


class _Guard:
    def __init__(self):
        self.checkpoints = 0

    def check_stop(self):
        pass

    def checkpoint(self, elapsed):
        assert elapsed >= 0
        self.checkpoints += 1


class ExactSubsetTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='road_band_export_', dir=ROOT / '.cache' / 'tmp')
        self.work = Path(self.temp.name)
        self.baseline = self.work / 'baseline'
        self.baseline.mkdir()
        self.labels = np.array([2, 1, 0, 2, 1, 0, 2, 1, 0], dtype=np.uint8)
        records = np.zeros(9, dtype=[(name, '<f4') for name in ('x', 'y', 'z', 'rgb')])
        records['x'] = np.arange(9, dtype=np.float32)
        records['y'] = np.linspace(-1, 1, 9, dtype=np.float32)
        records['z'].view('<u4')[0] = 0x80000000  # Preserve negative zero.
        records['z'].view('<u4')[3] = 0x7fc01234  # Preserve a NaN payload exactly.
        records['rgb'].view('<u4')[:] = np.where(self.labels == 2, 255, 0xff0000)
        self.source_path = self.baseline / 'GlobalMap_XYZRGB.pcd'
        with self.source_path.open('wb') as stream:
            stream.write(_header(len(records)))
            records.tofile(stream)
        self.before = self.source_path.read_bytes()
        self.source = read_pcd(self.source_path)
        self.old_chunk = products.CHUNK_SIZE
        products.CHUNK_SIZE = 3

    def tearDown(self):
        products.CHUNK_SIZE = self.old_chunk
        self.temp.cleanup()

    def test_subset_preserves_bits_order_labels_and_both_red_classes(self):
        remove = np.zeros(9, dtype=bool)
        remove[[1, 2, 7]] = True
        guard = _Guard()
        out = self.work / 'clean'
        result = products.write_clean_subset(self.source, self.labels, remove, out, guard, self.baseline)
        actual = read_pcd(out / 'GlobalMap_XYZRGB_clean.pcd')
        self.assertTrue(np.array_equal(actual.view('<u4'), self.source[~remove].view('<u4')))
        self.assertTrue(np.array_equal(np.load(out / 'source_indices.npy'), [0, 3, 4, 5, 6, 8]))
        self.assertEqual(np.load(out / 'source_indices.npy').dtype, np.dtype('<u4'))
        self.assertTrue(np.array_equal(np.load(out / 'removed_source_indices.npy'), [1, 2, 7]))
        self.assertTrue(np.array_equal(np.load(out / 'removal_mask.npy'), remove))
        with np.load(out / 'labels.npz') as archive:
            self.assertTrue(np.array_equal(archive['label'], self.labels[~remove]))
            self.assertEqual(str(archive['original_full_labels']), str(self.baseline / 'labels.npz'))
        self.assertEqual(result['blue_points'], 3)
        self.assertEqual(result['removed_points'], 3)
        self.assertTrue(result['all_unselected_red_preserved'])
        self.assertGreaterEqual(guard.checkpoints, 9)
        self.assertEqual(self.source_path.read_bytes(), self.before)
        self.assertFalse(list(out.glob('*.partial')))

    def test_no_removals_is_exact_copy_with_empty_removed_indices(self):
        out = self.work / 'unchanged'
        result = products.write_clean_subset(self.source, self.labels, np.zeros(9, bool),
                                             out, _Guard(), self.baseline)
        self.assertEqual(result['removed_points'], 0)
        self.assertEqual(np.load(out / 'removed_source_indices.npy').shape, (0,))
        self.assertEqual((out / 'GlobalMap_XYZRGB_clean.pcd').read_bytes(), self.before)

    def test_blue_removal_aborts_before_creating_product(self):
        remove = np.zeros(9, dtype=bool)
        remove[3] = True
        out = self.work / 'invalid'
        with self.assertRaisesRegex(ValueError, 'blue point'):
            products.write_clean_subset(self.source, self.labels, remove, out, _Guard(), self.baseline)
        self.assertFalse(out.exists())
        self.assertEqual(self.source_path.read_bytes(), self.before)

    def test_label_color_disagreement_aborts(self):
        labels = self.labels.copy()
        labels[1] = 2
        with self.assertRaisesRegex(ValueError, 'disagree'):
            products.write_clean_subset(self.source, labels, np.zeros(9, bool),
                                         self.work / 'invalid', _Guard(), self.baseline)


if __name__ == '__main__':
    unittest.main()
