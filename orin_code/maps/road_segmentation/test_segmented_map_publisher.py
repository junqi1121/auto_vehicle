"""ROS message tests without starting a node or contacting the live master."""
from workspace_runtime import activate
ROOT = activate()

import io
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from sensor_msgs.msg import PointCloud2, PointField
from publish_segmented_map import load_cloud, main


class PublisherTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=str(ROOT/'.cache'/'tmp'))
        self.path = Path(self.temp.name)/'map.pcd'
        self.payload = (struct.pack('<fffI', 1.25, -2., 3., 0x000000ff) +
                        struct.pack('<fffI', -0., float('nan'), 7., 0x00ff0000))
        self.header = ('VERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F F\n'
                       'COUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n').encode('ascii')
        self.path.write_bytes(self.header+self.payload)

    def tearDown(self):
        self.temp.cleanup()

    def test_exact_bytes_colors_and_negative_zero_preserved(self):
        cloud = load_cloud(self.path)
        self.assertEqual(cloud.data, self.payload)
        self.assertEqual((cloud.width, cloud.height, cloud.point_step, cloud.row_step), (2, 1, 16, 32))
        self.assertEqual([(f.name,f.offset,f.datatype,f.count) for f in cloud.fields],
                         [(n,i*4,PointField.FLOAT32,1) for i,n in enumerate(('x','y','z','rgb'))])
        self.assertEqual(cloud.header.frame_id, 'original_map')
        self.assertEqual(cloud.header.stamp.to_sec(), 0.)
        self.assertFalse(cloud.is_dense)
        self.assertFalse(cloud.is_bigendian)

    def test_actual_ros_serialization_round_trip(self):
        cloud = load_cloud(self.path, 'camera_init')
        buffer = io.BytesIO()
        cloud.serialize(buffer)
        result = PointCloud2().deserialize(buffer.getvalue())
        self.assertEqual(result.data, self.payload)
        self.assertEqual(result.header.frame_id, 'camera_init')
        self.assertEqual(result.fields, cloud.fields)

    def test_organized_dimensions_preserved(self):
        self.path.write_bytes(self.header.replace(b'HEIGHT 1',b'HEIGHT 2').replace(b'POINTS 2',b'POINTS 4')+self.payload*2)
        cloud = load_cloud(self.path)
        self.assertEqual((cloud.width,cloud.height,cloud.row_step,len(cloud.data)), (2,2,32,64))

    def test_truncated_or_extra_bytes_rejected(self):
        for payload in (self.payload[:-1], self.payload+b'x'):
            self.path.write_bytes(self.header+payload)
            with self.assertRaisesRegex(ValueError, 'payload length'):
                load_cloud(self.path)

    def test_compressed_and_wrong_fields_rejected(self):
        for header in (self.header.replace(b'DATA binary',b'DATA binary_compressed'),
                       self.header.replace(b'FIELDS x y z rgb',b'FIELDS x y z intensity')):
            self.path.write_bytes(header+self.payload)
            with self.assertRaises(ValueError):
                load_cloud(self.path)

    def test_empty_frame_rejected(self):
        with self.assertRaises(ValueError):
            load_cloud(self.path, '/')

    def test_check_never_starts_ros_node(self):
        with patch('rospy.init_node') as init, patch('rospy.Publisher') as publisher, patch('sys.stdout',new_callable=io.StringIO):
            self.assertEqual(main(['--check','--pcd',str(self.path)]),0)
            init.assert_not_called()
            publisher.assert_not_called()


if __name__ == '__main__':
    unittest.main(verbosity=2)
