"""Auditable comparisons; none of these measurements is a ground-truth score."""
import time
import numpy as np
from geometry_pipeline import profile_at


def _width(u):
    if len(u) < 5:
        return None
    return float(np.percentile(u, 98)-np.percentile(u, 2))


def compare_geometry(points, spatial, records, labels, previous, guard):
    summaries = []
    totals = {name: 0 for name in ('old_road_observations', 'new_road_observations',
                                 'old_outside_curbs', 'new_outside_curbs',
                                 'old_inside_above_surface', 'new_inside_above_surface')}
    for record in records:
        if not record.get('valid'):
            continue
        began = time.monotonic()
        center = np.asarray(record['center']); forward = np.asarray(record['forward'])
        lateral = np.asarray(record['lateral'])
        left, right = float(record['road_left']), float(record['road_right'])
        ids = spatial.indices(center, max(abs(left), abs(right))+1.5)
        delta = points[ids, :2]-center[:2]
        s = delta[:, 0]*forward[0]+delta[:, 1]*forward[1]
        u = delta[:, 0]*lateral[0]+delta[:, 1]*lateral[1]
        select = (np.abs(s) <= .5) & (u >= right-1.) & (u <= left+1.)
        ids, u, s = ids[select], u[select], s[select]
        z = profile_at(record, u, s)
        inside = (u >= right+.1) & (u <= left-.1)
        outside_boundary = (u < right) | (u > left)
        known = np.isfinite(z)
        above = np.zeros(len(ids), dtype=bool)
        above[known] = inside[known] & (points[ids[known], 2]-z[known] > .08)
        old = previous[ids] == 2; new = labels[ids] == 2
        row = {'index':record['index'], 'pose_index':record.get('pose_index'),
               'branch':bool(record.get('branch')), 'width_between_curbs_m':left-right,
               'previous_blue_width_2_98_percentile_m':_width(u[old]),
               'new_blue_width_2_98_percentile_m':_width(u[new]),
               'old_road_observations':int(old.sum()), 'new_road_observations':int(new.sum()),
               'old_outside_curbs':int((old & outside_boundary).sum()),
               'new_outside_curbs':int((new & outside_boundary).sum()),
               'old_inside_above_surface':int((old & above).sum()),
               'new_inside_above_surface':int((new & above).sum()),
               'interpolated':bool(record.get('interpolated'))}
        summaries.append(row)
        for name in totals:
            totals[name] += row[name]
        guard.checkpoint(time.monotonic()-began)
    # Same raster origin/resolution/connectivity for old and new. Gaps in an
    # occupancy raster depend on map density as well as classification.
    raster = {}
    origin = np.floor(np.min(points[:, :2], axis=0)/.2)*.2
    from scipy import ndimage
    for name, lab in (('previous', previous), ('geometry', labels)):
        began = time.monotonic()
        ids = np.flatnonzero(lab == 2)
        if not len(ids):
            raster[name] = {'occupied_area_m2':0., 'components_8_connected':0}
            continue
        ij = np.floor((points[ids, :2]-origin)/.2).astype(np.int32)
        shape = ij.max(axis=0)+1
        cells = np.zeros((int(shape[1]), int(shape[0])), dtype=bool)
        cells[ij[:, 1], ij[:, 0]] = True
        components, count = ndimage.label(cells, np.ones((3,3), dtype=np.uint8))
        sizes = np.bincount(components.ravel())[1:]
        filled = ndimage.binary_fill_holes(cells)
        raster[name] = {'occupied_area_m2':float(cells.sum()*.04),
                        'components_8_connected':int(count),
                        'components_at_least_1_m2':int((sizes >= 25).sum()),
                        'largest_component_m2':float(sizes.max()*.04),
                        'enclosed_empty_cells':int((filled & ~cells).sum())}
        guard.checkpoint(time.monotonic()-began)
    selected = []
    main = [r for r in records if not r.get('branch')]
    for pose, scene in ((25,'reviewed plaza'), (120,'narrow road / partial boundary'),
                        (249,'occlusion and nonplanar shoulders'), (360,'narrow paired curbs'),
                        (501,'wide road with camber'), (600,'turn / incomplete boundary'),
                        (700,'reviewed pedestrian passage')):
        record = min(main, key=lambda r: abs(r['pose_index']-pose))
        summary = next((r for r in summaries if r['index']==record['index']), {})
        selected.append(dict(summary, target_pose=pose, actual_pose=record['pose_index'],
                             scene=scene, valid=bool(record.get('valid')), reason=record.get('reason'),
                             left_candidates=len(record.get('left_candidates', [])),
                             right_candidates=len(record.get('right_candidates', []))))
    gaps = []
    pending = []
    for record in main+[{'valid':True}]:
        if not record.get('valid') and not record.get('excluded'):
            pending.append(record)
        elif pending:
            gaps.append({'first_index':pending[0]['index'], 'last_index':pending[-1]['index'],
                         'station_count':len(pending), 'approx_length_m':len(pending)*1.})
            pending = []
    return {'interpretation':'No surveyed truth. Differences and geometry-consistency checks do not establish accuracy.',
            'cross_section_comparison':summaries, 'representative_scenes':selected,
            'observation_totals':totals,
            'observation_note':'Outside means beyond physical curb offsets, not the extra 0.10 m inset. Station observations may overlap; other valid sections can explain labels near junctions. These are consistency flags, not ground-truth errors.',
            'raster_comparison':raster, 'raster_resolution_m':.2,
            'raster_note':'Same origin and 8-connectivity; area/component changes alone are not accuracy metrics.',
            'unconfirmed_route_spans':gaps,
            'interpolated_station_indices':[r['index'] for r in records if r.get('valid') and r.get('interpolated')]}
