"""Export a verified, ordered XYZRGB subset without altering source records.

The caller activates workspace_runtime and ResourceGuard before calling this
module. Numerical imports are deliberately delayed until write_clean_subset.
"""

import json
from pathlib import Path
import time


CHUNK_SIZE = 100000


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _tick(guard, began):
    if guard is not None:
        guard.checkpoint(time.monotonic() - began)


def _begin(guard):
    if guard is not None:
        guard.check_stop()
    return time.monotonic()


def write_clean_subset(source, labels, remove, output, guard, baseline):
    """Write GlobalMap_XYZRGB_clean.pcd and index/label sidecars in output.

    output and baseline are directories inside the workspace. remove indexes
    the full original source map; only red rows may be removed. Retained rows
    retain all 16 XYZRGB bytes, including negative-zero or NaN XYZ payloads.
    The final PCD is promoted from its partial file only after full verification.
    """
    import numpy as np
    from geometry_products import _header, _payload_offset
    from pcd_io import read_pcd

    root = Path(__file__).resolve().parent
    output, baseline = Path(output).resolve(), Path(baseline).resolve()
    _require(root in output.parents, 'output must be inside the workspace')
    _require(root in baseline.parents or baseline == root,
             'baseline must be inside the workspace')
    _require(output != baseline, 'clean output must differ from the baseline')
    expected_dtype = np.dtype([(name, '<f4') for name in ('x', 'y', 'z', 'rgb')])
    _require(source.ndim == 1 and source.dtype == expected_dtype,
             'source must contain exactly packed float32 x y z rgb fields')
    total = len(source)
    _require(total <= np.iinfo(np.uint32).max,
             'source indices exceed the uint32 product format')
    _require(labels.dtype == np.uint8 and labels.shape == (total,),
             'labels must be aligned full-source uint8')
    _require(remove.dtype == np.bool_ and remove.shape == (total,),
             'remove must be aligned full-source bool')

    blue_input = removed_count = 0
    for first in range(0, total, CHUNK_SIZE):
        began = _begin(guard)
        last = min(total, first + CHUNK_SIZE)
        lab, selected = labels[first:last], remove[first:last]
        rgb = source['rgb'][first:last].view('<u4')
        _require(np.all(lab <= 2), 'labels must be 0 unknown, 1 nonroad, 2 road')
        _require(np.all(rgb == np.where(lab == 2, 255, 0xff0000)),
                 'source labels and pure red/blue RGB disagree')
        _require(not np.any(selected & (lab == 2)), 'refusing to delete a blue point')
        blue_input += int(np.count_nonzero(lab == 2))
        removed_count += int(np.count_nonzero(selected))
        _tick(guard, began)
    retained_count = total - removed_count
    _require(retained_count > 0, 'refusing to export an empty point cloud')
    output.mkdir(parents=True, exist_ok=True)
    names = ('GlobalMap_XYZRGB_clean.pcd', 'source_indices.npy',
             'removed_source_indices.npy', 'removal_mask.npy', 'labels.npz',
             'verification.json')
    final = {name: output / name for name in names}
    partial = {name: output / (name + '.partial') for name in names}
    for path in list(final.values()) + list(partial.values()):
        _require(not path.is_symlink(), 'refusing symlink output: ' + str(path))
    source_path = getattr(source, 'filename', None)
    if source_path is not None:
        _require(Path(source_path).resolve() not in final.values(),
                 'output cannot overwrite its source')

    mapping = removed_ids = removal_mask = actual = None
    try:
        mapping = np.lib.format.open_memmap(partial['source_indices.npy'], mode='w+',
                                            dtype='<u4', shape=(retained_count,))
        removed_ids = np.lib.format.open_memmap(partial['removed_source_indices.npy'],
                                               mode='w+', dtype='<u4',
                                               shape=(removed_count,))
        removal_mask = np.lib.format.open_memmap(partial['removal_mask.npy'], mode='w+',
                                                dtype=np.bool_, shape=(total,))
        retained_labels = np.empty(retained_count, dtype=np.uint8)
        offset = removed_offset = 0
        with partial['GlobalMap_XYZRGB_clean.pcd'].open('wb') as stream:
            stream.write(_header(retained_count))
            for first in range(0, total, CHUNK_SIZE):
                began = _begin(guard)
                last = min(total, first + CHUNK_SIZE)
                selected = remove[first:last]
                kept_local, removed_local = np.flatnonzero(~selected), np.flatnonzero(selected)
                kept = source[first:last][kept_local]
                kept.tofile(stream)
                stop, removed_stop = offset + len(kept), removed_offset + len(removed_local)
                mapping[offset:stop] = kept_local + first
                removed_ids[removed_offset:removed_stop] = removed_local + first
                removal_mask[first:last] = selected
                retained_labels[offset:stop] = labels[first:last][kept_local]
                offset, removed_offset = stop, removed_stop
                _tick(guard, began)
        _require(offset == retained_count and removed_offset == removed_count,
                 'output row counters disagree')
        began = _begin(guard)
        mapping.flush(); removed_ids.flush(); removal_mask.flush()
        _tick(guard, began)
        actual = read_pcd(partial['GlobalMap_XYZRGB_clean.pcd'])
        _require(actual.dtype == expected_dtype and len(actual) == retained_count,
                 'written PCD fields or point count differ')
        _require(partial['GlobalMap_XYZRGB_clean.pcd'].stat().st_size ==
                 _payload_offset(partial['GlobalMap_XYZRGB_clean.pcd']) + 16 * retained_count,
                 'written PCD payload has an incorrect byte count')
        offset = removed_offset = blue_output = 0
        for first in range(0, total, CHUNK_SIZE):
            began = _begin(guard)
            last = min(total, first + CHUNK_SIZE)
            selected = remove[first:last]
            kept_local, removed_local = np.flatnonzero(~selected), np.flatnonzero(selected)
            expected = source[first:last][kept_local]
            stop, removed_stop = offset + len(expected), removed_offset + len(removed_local)
            result = actual[offset:stop]
            _require(np.array_equal(result.view('<u4'), expected.view('<u4')),
                     'retained XYZRGB byte patterns differ from source')
            _require(np.array_equal(mapping[offset:stop], kept_local + first),
                     'retained source index mapping differs')
            _require(np.array_equal(removed_ids[removed_offset:removed_stop], removed_local + first),
                     'removed source index mapping differs')
            _require(np.array_equal(removal_mask[first:last], selected),
                     'saved removal mask differs')
            _require(np.array_equal(retained_labels[offset:stop], labels[first:last][kept_local]),
                     'retained labels differ')
            rgb = result['rgb'].view('<u4')
            _require(np.all((rgb == 255) | (rgb == 0xff0000)), 'output contains another color')
            blue_output += int(np.count_nonzero(rgb == 255))
            offset, removed_offset = stop, removed_stop
            _tick(guard, began)
        _require(blue_output == blue_input, 'output lost a blue point')
        began = _begin(guard)
        with partial['labels.npz'].open('wb') as stream:
            np.savez(stream, label=retained_labels,
                     label_names=np.asarray(['unknown_red', 'nonroad_red', 'road_blue']),
                     source_index_file=np.asarray('source_indices.npy'),
                     source_index_rule=np.asarray('Clean row -> source_indices.npy -> full original GlobalMap row; no reordering'),
                     original_full_labels=np.asarray(str(baseline / 'labels.npz')))
        with np.load(partial['labels.npz'], allow_pickle=False) as saved:
            _require(np.array_equal(saved['label'], retained_labels), 'saved labels do not align')
        _tick(guard, began)
        verification = {
            'status': 'passed', 'input_points': total, 'output_points': retained_count,
            'removed_points': removed_count, 'blue_points': blue_output,
            'red_points': retained_count - blue_output,
            'all_kept_xyzrgb_bit_patterns_equal': True,
            'all_retained_records_checked': retained_count,
            'original_order_preserved': True, 'all_blue_preserved': True,
            'all_unselected_red_preserved': True, 'colors_only_pure_red_blue': True,
            'fields': ['x', 'y', 'z', 'rgb'], 'data': 'binary',
            'bytes_per_point': 16,
            'retained_original_index_mapping': 'source_indices.npy',
            'removed_original_indices': 'removed_source_indices.npy',
            'full_original_removal_mask': 'removal_mask.npy',
            'labels_match_retained_rows': True,
            'scope': 'Exact subset file consistency; no claim of semantic obstacle accuracy.'}
        began = _begin(guard)
        partial['verification.json'].write_text(json.dumps(verification, indent=2) + '\n')
        actual = mapping = removed_ids = removal_mask = None
        # The validated PCD is the final artifact promoted, after its sidecars.
        for name in names[1:]:
            partial[name].replace(final[name])
        partial[names[0]].replace(final[names[0]])
        _tick(guard, began)
        return verification
    except BaseException:
        actual = mapping = removed_ids = removal_mask = None
        for path in partial.values():
            if not path.is_symlink() and path.exists():
                path.unlink()
        raise
