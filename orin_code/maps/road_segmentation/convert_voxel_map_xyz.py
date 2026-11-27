#!/usr/bin/env python3
"""Match the latest 0.5 m map's point layout to SurfMap_filtered4.pcd.

Write a separate binary XYZ map. Preserve every source coordinate bit and
point order; retain the colored source for semantic visualization.
"""
from workspace_runtime import activate
ROOT = activate()
import json
import logging
import os
from pathlib import Path
import time
from resource_guard import ResourceGuard


def header(path):
    lines, fields = [], {}
    with path.open('rb') as stream:
        while stream.tell() < 65536:
            line = stream.readline()
            if not line:
                break
            lines.append(line)
            tokens = line.decode('ascii').split()
            if tokens and not tokens[0].startswith('#'):
                fields[tokens[0]] = tokens[1:]
                if tokens[0] == 'DATA':
                    return lines, fields, stream.tell()
    raise ValueError('Missing or oversized PCD header: ' + str(path))


def main():
    logging.basicConfig(level=logging.INFO, format='%(message)s')
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from downsample_segmented_map import digest
        reference_path = Path('/home/paper/maps/SurfMap_filtered4.pcd')
        source_path = ROOT / 'outputs_voxel_0p5/GlobalMap_XYZRGB_completed_voxel_0p5.pcd'
        target = ROOT / 'outputs_voxel_0p5/GlobalMap_XYZ_completed_voxel_0p5.pcd'
        lines, expected, _ = header(reference_path)
        _, source_header, _ = header(source_path)
        assert expected['FIELDS'] == ['x', 'y', 'z']
        assert expected['SIZE'] == ['4'] * 3 and expected['TYPE'] == ['F'] * 3
        assert expected['COUNT'] == ['1'] * 3 and expected['DATA'] == ['binary']
        assert expected['HEIGHT'] == ['1']
        assert source_header['VIEWPOINT'] == expected['VIEWPOINT']
        source_hash = digest(source_path, guard)
        reference_hash = digest(reference_path, guard)
        source = read_pcd(source_path)
        dtype = np.dtype([(name, '<f4') for name in ('x', 'y', 'z')])
        assert all(source.dtype[name] == dtype[name] for name in dtype.names)
        partial = target.with_suffix('.pcd.partial')
        if partial.is_symlink() or target.is_symlink():
            raise ValueError('Refusing symlink output')
        try:
            with partial.open('wb') as stream:
                for line in lines:
                    tokens = line.decode('ascii').split()
                    if tokens and tokens[0] in ('WIDTH', 'POINTS'):
                        line = ('%s %d\n' % (tokens[0], len(source))).encode('ascii')
                    stream.write(line)
                for first in range(0, len(source), 100000):
                    started = time.monotonic()
                    part = source[first:first + 100000]
                    converted = np.empty(len(part), dtype=dtype)
                    for name in dtype.names:
                        converted[name].view('<u4')[:] = part[name].view('<u4')
                    converted.tofile(stream)
                    guard.checkpoint(time.monotonic() - started)
                stream.flush()
                os.fsync(stream.fileno())
            actual = read_pcd(partial)
            _, actual_header, offset = header(partial)
            assert actual.dtype == dtype and len(actual) == len(source)
            for key in ('VERSION', 'FIELDS', 'SIZE', 'TYPE', 'COUNT', 'HEIGHT', 'VIEWPOINT', 'DATA'):
                assert actual_header[key] == expected[key], key
            assert partial.stat().st_size == offset + 12 * len(source)
            for first in range(0, len(source), 100000):
                started = time.monotonic()
                for name in dtype.names:
                    assert np.array_equal(actual[name][first:first + 100000].view('<u4'),
                                          source[name][first:first + 100000].view('<u4'))
                guard.checkpoint(time.monotonic() - started)
            assert digest(source_path, guard) == source_hash
            assert digest(reference_path, guard) == reference_hash
            del actual
            partial.replace(target)
        finally:
            if partial.exists() and not partial.is_symlink():
                partial.unlink()
        report = dict(source=str(source_path), reference=str(reference_path), output=str(target),
                      points=len(source), fields=['x', 'y', 'z'], sizes=[4, 4, 4],
                      types=['F', 'F', 'F'], counts=[1, 1, 1], encoding='binary',
                      bytes_per_point=12, file_bytes=target.stat().st_size,
                      every_xyz_bit_and_point_order_unchanged=True,
                      source_unchanged=True, reference_unchanged=True,
                      source_sha256=source_hash, reference_sha256=reference_hash,
                      output_sha256=digest(target, guard),
                      removed_fields=['rgb'], no_additional_voxel_filter=True,
                      source_voxel_size_m=.5, frame_coordinates='map',
                      cpu_threads=1, duty_cycle=.5, gpu_used=False)
        (target.parent / 'xyz_conversion_report.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()
