#!/usr/bin/env python3
"""Review observed blue-floor fit stability; infer no curb or new road labels."""
from workspace_runtime import activate
ROOT = activate()
import json
import time
from resource_guard import ResourceGuard


def robust_plane(points, center):
    import numpy as np
    matrix = np.column_stack((points[:, :2]-center, np.ones(len(points))))
    keep = np.ones(len(points), bool)
    for _ in range(6):
        if keep.sum() < 20 or np.linalg.matrix_rank(matrix[keep]) < 3:
            return None
        plane = np.linalg.lstsq(matrix[keep], points[keep, 2], rcond=None)[0]
        residual = points[:, 2]-matrix @ plane
        median = np.median(residual[keep])
        mad = 1.4826*np.median(np.abs(residual[keep]-median))
        keep = np.abs(residual-median) <= max(.015, min(.06, 3*mad))
    return plane, keep


def medians(points):
    import numpy as np
    bins = np.floor(points[:, :2]/[.2, .4]).astype(int)
    _, inverse = np.unique(bins, axis=0, return_inverse=True)
    return np.asarray([np.median(points[inverse == i], axis=0) for i in range(inverse.max()+1)])


def camber_design(points, center):
    import numpy as np
    dx, dy = (points[:, :2]-center).T
    # Approximate northbound road direction from reported 85.7-degree heading.
    across = dx-.075*dy
    return np.column_stack((across, dy, across**2, np.ones(len(points))))


def robust_camber(points, center):
    import numpy as np
    matrix = camber_design(points, center)
    keep = np.ones(len(points), bool)
    for _ in range(6):
        if keep.sum() < 24 or np.linalg.matrix_rank(matrix[keep]) < 4:
            return None
        fit = np.linalg.lstsq(matrix[keep], points[keep, 2], rcond=None)[0]
        residual = points[:, 2]-matrix @ fit
        median = np.median(residual[keep])
        mad = 1.4826*np.median(np.abs(residual[keep]-median))
        keep = np.abs(residual-median) <= max(.015, min(.06, 3*mad))
    return fit


def main():
    out = ROOT/'outputs_parked_road'
    with ResourceGuard({'cpu_threads': 1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        with np.load(out/'roi.npz', allow_pickle=False) as cache:
            p = cache['points'][:, :3]
            labels = cache['labels']
            before_removed = cache['removed_before']
        summaries = []
        for y in np.arange(-68., 5., 8.):
            started = time.monotonic()
            local = np.abs(p[:, 1]-y) <= 3.
            blue = p[local & (labels == 2)]
            if len(blue) < 100:
                continue
            samples = medians(blue)
            center = np.array([np.median(samples[:, 0]), y])
            fitted = robust_plane(samples, center)
            if fitted is None:
                continue
            plane, inliers = fitted
            prediction = (blue[:, :2]-center) @ plane[:2]+plane[2]
            residual = blue[:, 2]-prediction
            band_error = np.abs(residual)
            q80 = np.quantile(samples[:, 0], .8)
            left = samples[:, 0] < q80
            test = samples[~left]
            fit_without_right = robust_plane(samples[left], center)
            holdout = {}
            if fit_without_right is not None:
                extrapolated = ((test[:, :2]-center) @ fit_without_right[0][:2]+fit_without_right[0][2])
                error = test[:, 2]-extrapolated
                holdout = {'withheld_right_samples': len(test),
                           'right_holdout_bias_m': float(np.median(error)),
                           'right_holdout_abs_p95_m': float(np.quantile(np.abs(error), .95)),
                           'right_holdout_x_range': [float(test[:, 0].min()), float(test[:, 0].max())]}
            quadratic = robust_camber(samples, center)
            quadratic_without_right = robust_camber(samples[left], center)
            camber = {}
            if quadratic is not None and quadratic_without_right is not None:
                qerror = blue[:, 2]-camber_design(blue, center) @ quadratic
                qholdout = test[:, 2]-camber_design(test, center) @ quadratic_without_right
                camber = {'quadratic_coefficients_u_y_u2_z0': quadratic.tolist(),
                          'blue_raw_abs_error_p95_m': float(np.quantile(np.abs(qerror), .95)),
                          'right_holdout_bias_m': float(np.median(qholdout)),
                          'right_holdout_abs_p95_m': float(np.quantile(np.abs(qholdout), .95))}
            # This is only recoverability evidence near observed road samples,
            # not a road footprint and not permission to color these points.
            probe = local & (labels != 2) & (p[:, 0] >= np.quantile(blue[:, 0], .15)) & (p[:, 0] <= np.max(blue[:, 0])+.5)
            ids = np.flatnonzero(probe)
            red_dz = p[ids, 2]-((p[ids, :2]-center) @ plane[:2]+plane[2])
            low = np.abs(red_dz) <= .045
            summary = {
                'station_y_m': float(y), 'blue_points': len(blue), 'spatial_median_samples': len(samples),
                'inlier_median_samples': int(inliers.sum()), 'plane_center_xy': center.tolist(),
                'plane_dz_dx_dz_dy_z0': plane.tolist(),
                'blue_raw_abs_error_p50_p90_p95_m': np.quantile(band_error, [.5, .9, .95]).tolist(),
                'blue_x_p05_p50_p95_m': np.quantile(blue[:, 0], [.05, .5, .95]).tolist(),
                'unconfirmed_red_probe_points': len(ids),
                'unconfirmed_red_within_4_5cm_of_plane': int(low.sum()),
                'such_near_floor_points_removed_by_previous_cleaning': int(before_removed[ids][low].sum()),
                'unconfirmed_red_15cm_to_1_7m_above_plane': int(((red_dz >= .15) & (red_dz <= 1.7)).sum()),
                'right_holdout': holdout,
                'quadratic_camber_comparison': camber,
            }
            summaries.append(summary)
            guard.checkpoint(time.monotonic()-started)
        result = {
            'status': 'fit_evidence_only', 'stations': summaries,
            'method': 'Blue-only local robust XYZ plane; 0.2m x 0.4m spatial median weighting; independent rightmost-20%-width holdout.',
            'limitations': ['Probe counts include unconfirmed areas and are not a road segmentation.',
                           'A blue-plane fit cannot establish the road curb; use independent measured boundaries.',
                           'Existing returns must pass local floor and ground-support checks before recoloring.',
                           'Fully occluded ground has no measured point to recover.'],
        }
        (out/'road_fit_diagnostics.json').write_text(json.dumps(result, indent=2)+'\n')
        for item in summaries:
            print('Y=%6.1f blue=%5d median=%4d slope=(%+.4f,%+.4f) p95=%.4f holdout=%s red45mm=%d previously_removed=%d' % (
                item['station_y_m'], item['blue_points'], item['spatial_median_samples'],
                *item['plane_dz_dx_dz_dy_z0'][:2], item['blue_raw_abs_error_p50_p90_p95_m'][2],
                item['right_holdout'].get('right_holdout_abs_p95_m'),
                item['unconfirmed_red_within_4_5cm_of_plane'],
                item['such_near_floor_points_removed_by_previous_cleaning']))


if __name__ == '__main__':
    main()
