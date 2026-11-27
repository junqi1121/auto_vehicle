#!/usr/bin/env python3
"""Bounded independent raw-neighbor audit of the selected red deletions."""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        out = ROOT/'outputs_road_noise_clean'
        source = read_pcd(ROOT/'outputs_lawn_boundary/GlobalMap_XYZRGB.pcd')
        data = source.view(np.float32).reshape(-1, 4)
        selected = np.load(out/'removed_source_indices.npy')
        centers = data[selected, :3].copy()
        groups = [[] for _ in selected]
        for first in range(0, len(data), 100000):
            started = time.monotonic()
            p = data[first:first+100000]
            for index, center in enumerate(centers):
                hit = (np.abs(p[:, 0]-center[0]) <= 1.1) & (np.abs(p[:, 1]-center[1]) <= 1.1)
                groups[index].append(np.flatnonzero(hit)+first)
            guard.checkpoint(time.monotonic()-started)
        results = []
        for index, (source_id, center) in enumerate(zip(selected, centers)):
            started = time.monotonic()
            ids = np.concatenate(groups[index])
            xyz = data[ids, :3].astype(float)
            isblue = source['rgb'][ids].view('<u4') == 255
            delta = xyz-center
            red = delta[~isblue & (ids != source_id)]
            nearest_red = float(np.linalg.norm(red, axis=1).min()) if len(red) else None
            column = ((np.linalg.norm(red[:, :2], axis=1) <= .16) &
                      (red[:, 2] >= .10) & (red[:, 2] <= 1.0))
            blue = delta[isblue]
            radius = np.linalg.norm(blue[:, :2], axis=1)
            blue = blue[np.argsort(radius)[:48]]
            blue = blue[np.linalg.norm(blue[:, :2], axis=1) <= .8]
            design = np.column_stack((blue[:, :2], np.ones(len(blue))))
            # Independent trimmed least squares, distinct from production MAD clipping.
            fit = np.linalg.lstsq(design, blue[:, 2], rcond=None)[0]
            errors = np.abs(blue[:, 2]-design @ fit)
            retain = np.argsort(errors)[:max(12, int(np.ceil(.9*len(blue))))]
            fit = np.linalg.lstsq(design[retain], blue[retain, 2], rcond=None)[0]
            error = blue[retain, 2]-design[retain] @ fit
            farblue = blue[np.linalg.norm(blue[:, :2], axis=1) >= .2]
            angles = np.sort(np.mod(np.arctan2(farblue[:, 1], farblue[:, 0]), 2*np.pi))
            maxgap = float(np.degrees(np.diff(np.r_[angles, angles[0]+2*np.pi]).max()))
            result = {
                'source_index': int(source_id), 'xyz': center.tolist(),
                'nearest_other_red_distance_m': nearest_red,
                'other_red_within_0_25m': int((np.linalg.norm(red, axis=1) <= .25).sum()),
                'red_vertical_column_returns': int(column.sum()),
                'blue_neighbors_fit': len(blue), 'blue_neighbors_trimmed': len(retain),
                'independent_floor_residual_m': float(-fit[2]),
                'independent_fit_rmse_m': float(np.sqrt(np.mean(error**2))),
                'independent_plane_slope': float(np.linalg.norm(fit[:2])),
                'surrounding_maximum_angle_gap_degrees': maxgap,
                'source_rgb_is_red': bool(source['rgb'][source_id].view('<u4') == 0xff0000),
            }
            assert result['source_rgb_is_red']
            assert result['other_red_within_0_25m'] == 0
            assert result['red_vertical_column_returns'] == 0
            assert abs(result['independent_floor_residual_m']) <= .065
            assert result['independent_fit_rmse_m'] <= .025
            assert result['surrounding_maximum_angle_gap_degrees'] <= 120
            results.append(result)
            guard.checkpoint(time.monotonic()-started)
        report = {
            'status': 'passed', 'audited_all_selected_candidates': len(results),
            'method': 'Raw bounded XY extraction, exact all-red distance and column counts, independent 90% trimmed blue-plane fit.',
            'candidates': results,
            'limitation': 'Geometric isolation is verified; sensor noise versus a physical sub-6cm isolated object is not ground-truth resolved.',
        }
        (out/'independent_candidate_review.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
