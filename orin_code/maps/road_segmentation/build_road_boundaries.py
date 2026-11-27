#!/usr/bin/env python3
"""Extract auditable, finite physical kerb lines; never contour red canopy.

Run offline in this directory. Inputs are read-only; all products are written
to outputs_road_boundary. Cached SurfMap/CornerMap measurements are reused.
Planner confidence values are evidence ranks, not calibrated probabilities.
"""
from workspace_runtime import activate
ROOT = activate()

import collections
import datetime
import json
from pathlib import Path
import time


def load_json(relative):
    return json.loads((ROOT / relative).read_text())


def resample_line(vertices, spacing=0.10):
    import numpy as np
    points = np.asarray(vertices, dtype=float)
    pieces = []
    for a, b in zip(points[:-1], points[1:]):
        distance = np.linalg.norm(b[:2] - a[:2])
        if distance <= 1e-8:
            continue
        n = max(1, int(np.ceil(distance / spacing)))
        pieces.append(a[None] + np.arange(n)[:, None] / n * (b - a)[None])
    return np.concatenate(pieces + [points[-1:]], axis=0)


def line_length(points):
    import numpy as np
    return float(np.linalg.norm(np.diff(np.asarray(points)[:, :2], axis=0), axis=1).sum())


def cap_crossings(segments, caps, endpoint_clearance=.40):
    """Find enabled lines across the interior of known open road cutoffs.

    Exempt only the cap endpoints, where a legitimate longitudinal side kerb
    terminates or continues. Also catches a collinear artificial closing edge.
    """
    import numpy as np
    crossings = []
    for cap in caps:
        if 'vertices' not in cap:
            continue
        a, b = np.asarray(cap['vertices'], float)
        vector = b - a; length = np.linalg.norm(vector)
        tangent = vector / length; normal = np.array([-tangent[1], tangent[0]])
        for segment in segments:
            if not segment['planner_enabled']:
                continue
            points = np.asarray(segment['xyz'])[:, :2] - a
            u, v = points.dot(tangent), points.dot(normal)
            touches = (np.abs(v) < 1e-7) & (u > endpoint_clearance) & (u < length - endpoint_clearance)
            if touches.any():
                crossings.append(dict(segment=segment['id'], cap=cap['reason'])); continue
            crossing = v[:-1] * v[1:] < 0
            if crossing.any():
                f = -v[:-1][crossing] / (v[1:][crossing] - v[:-1][crossing])
                at = u[:-1][crossing] + f * (u[1:][crossing] - u[:-1][crossing])
                if ((at > endpoint_clearance) & (at < length - endpoint_clearance)).any():
                    crossings.append(dict(segment=segment['id'], cap=cap['reason']))
    return crossings


def runs(mask):
    import numpy as np
    mask = np.asarray(mask, bool)
    changes = np.diff(np.r_[False, mask, False].astype(int))
    return list(zip(np.where(changes == 1)[0], np.where(changes == -1)[0]))


def local_road_height(xy, road, tree):
    """Fit local sloping road surface, restricted to measured blue returns."""
    import numpy as np
    distance, indices = tree.query(xy, k=24)
    z, near = [], []
    for p, d, ids in zip(xy, distance, indices):
        q = road[ids[d < 2.0]]
        if len(q) >= 6:
            design = np.column_stack((q[:, :2] - p, np.ones(len(q))))
            coeff = np.linalg.lstsq(design, q[:, 2], rcond=None)[0]
            residual = q[:, 2] - design.dot(coeff)
            keep = np.abs(residual - np.median(residual)) < .06
            if keep.sum() >= 6:
                coeff = np.linalg.lstsq(design[keep], q[keep, 2], rcond=None)[0]
            # A degenerate edge-only point set cannot justify plane extrapolation.
            eig = np.linalg.eigvalsh(np.cov(q[:, :2].T))
            if eig[0] > .002 and np.linalg.norm(coeff[:2]) < .35:
                z.append(coeff[2])
            else:
                z.append(float(np.median(q[:, 2])))
        else:
            z.append(float(np.median(road[ids[:6], 2])))
        near.append(float(d[0]))
    return np.asarray(z), np.asarray(near)


def append_line(segments, name, xy, source, status, confidence, enabled,
                road, tree, z=None, **metadata):
    import numpy as np
    xy = np.asarray(xy, float)
    if len(xy) < 2:
        return
    height_method = 'local plane of latest measured road points'
    if z is None:
        z, distance = local_road_height(xy, road, tree)
    else:
        distance = tree.query(xy, k=1)[0]
        height_method = 'cached road-side geometric surface estimate'
    xyz = np.column_stack((xy, z))
    dense = resample_line(xyz)
    assert np.isfinite(dense).all()
    segments.append(dict(id=name, source=source, status=status,
                         confidence=confidence, planner_enabled=bool(enabled),
                         xyz=dense.tolist(), length_m=line_length(dense),
                         height_method=height_method,
                         nearest_road_distance_max_m=float(distance.max()),
                         **metadata))


def explicit_curves(road, tree, guard):
    """Use physical open curves, never closed segmentation/edit polygons."""
    import numpy as np
    from matplotlib.path import Path as Polygon
    segments, exclude_polygons, ignored_caps = [], [], []
    curved = load_json('curved_curb_constraint.json')
    trace = load_json(curved['source_trace'])
    xy = np.asarray(curved['vertices_xy'])
    z = np.asarray([v['z_road'] for v in trace['vertices']])
    uncertain = set(curved.get('uncertain_segments', []))
    for i in range(len(xy) - 1):
        status = 'uncertain' if i in uncertain else 'confirmed'
        append_line(segments, 'curved_island_%02d' % i, xy[i:i+2],
                    'curved_curb_constraint.json', status, .45 if i in uncertain else .95,
                    i not in uncertain, road, tree, z=z[i:i+2],
                    original_edge_index=i, road_side='left',
                    lateral_uncertainty_m=.15)
    exclude_polygons.append(Polygon(curved['scope_polygon']))

    entry = load_json('entry_boundary_constraint.json')
    polygon = np.asarray(entry['road_polygon_xy'])
    for chain in entry['entry_chains']:
        indices = chain['polygon_vertex_indices']
        append_line(segments, 'entry_' + chain['name'], polygon[indices],
                    'entry_boundary_constraint.json:entry_chains', 'confirmed', .95,
                    True, road, tree, original_vertex_indices=indices,
                    lateral_uncertainty_m=.20)
    exclude_polygons.append(Polygon(entry['scope_polygon_xy']))
    ignored_caps.append(dict(source='entry_boundary_constraint.json',
                             vertices=polygon[[54, 55]].tolist(),
                             reason='open south road connection; review polygon cap'))

    east = load_json('east_access_constraint.json')
    for key, status, enabled in [('verified_curb_polylines_nonroad_right', 'confirmed', True),
                                  ('uncertain_curb_polylines_nonroad_right', 'uncertain', False)]:
        for i, chain in enumerate(east[key]):
            append_line(segments, 'east_%s_%02d' % (status, i), chain,
                        'east_access_constraint.json:' + key, status,
                        .90 if enabled else .35, enabled, road, tree,
                        road_side='left', lateral_uncertainty_m=.20 if enabled else .60)
    exclude_polygons.append(Polygon(east['scope_polygon_xy']))
    eastpoly = np.asarray(east['road_polygon_xy'])
    for a, b, reason in [(40, 41, 'south road connection'), (68, 69, 'east road connection'),
                         (96, 0, 'west road connection')]:
        if a < len(eastpoly) and b < len(eastpoly):
            ignored_caps.append(dict(source='east_access_constraint.json',
                                     vertices=eastpoly[[a, b]].tolist(), reason=reason))

    lawn = load_json('lawn_boundary_constraint.json')
    # Peripheral planted-bed edges are physical guides, but do not necessarily
    # border the current drivable surface. Keep them review-only. Their Z comes
    # from actual local lower returns rather than a remote road extrapolation.
    from scipy.spatial import cKDTree
    lawn_cache = np.load(ROOT/'outputs_lawn_boundary/roi_complete.npz')
    raw_lawn = lawn_cache['points'][:, :3]
    raw_lawn = raw_lawn[(raw_lawn[:, 2] > -2.9) & (raw_lawn[:, 2] < -1.1)]
    lawn_tree = cKDTree(raw_lawn[:, :2])
    for region in lawn['lawn_regions']:
        uncertainty = [Polygon(p) for p in region.get('uncertain_boundary_polygons_xy', [])]
        for j, chain in enumerate(region['physical_curb_polylines_xy']):
            dense = resample_line(chain, .25)
            uncertain_mask = np.zeros(len(dense), bool)
            for p in uncertainty:
                uncertain_mask |= p.contains_points(dense, radius=.01)
            heights, road_distance = local_road_height(dense, road, tree)
            remote = road_distance > 1.5
            uncertain_mask |= remote
            for index in np.where(remote)[0]:
                ids = lawn_tree.query_ball_point(dense[index], .50)
                if len(ids) >= 5:
                    heights[index] = np.percentile(raw_lawn[ids, 2], 20)
            # All physical guides were image/geometry-reviewed; uncertain corner
            # locations stay review-only instead of fabricating hard constraints.
            for flag in (False, True):
                for k, (start, stop) in enumerate(runs(uncertain_mask == flag)):
                    if stop - start < 2:
                        continue
                    append_line(segments, 'lawn_%s_%d_%d_%d' % (region['name'], j, flag, k),
                                dense[start:stop], 'lawn_boundary_constraint.json:physical_curb_polylines_xy',
                                'uncertain' if flag else 'confirmed', .40 if flag else .90,
                                not flag, road, tree, z=heights[start:stop], lateral_uncertainty_m=.20,
                                low_curb_supported=True,
                                height_evidence='Local measured-road plane; beyond 1.5m from blue road use nearby raw lower-return quantile for review only',
                                road_adjacency_max_m=float(road_distance[start:stop].max()))
        north = 18. if region['name'].startswith('west') else 14.
        ignored_caps.append(dict(source='lawn_boundary_constraint.json',
                                 reason='%s Y=%.1f finite cap; not physical curb' % (region['name'], north)))
    exclude_polygons.append(Polygon(lawn['scope_polygon_xy']))

    parked = load_json('parked_road_constraint.json')
    y = np.arange(parked['y_range'][0], parked['y_range'][1] + .001, .5)
    for side in ['left', 'right']:
        slope, offset = parked[side + '_x_from_y']
        xy = np.column_stack((slope * y + offset, y))
        append_line(segments, 'parked_road_' + side, xy, 'parked_road_constraint.json',
                    'inferred', .80, True, road, tree, lateral_uncertainty_m=.20,
                    inference='Reviewed straight curb regression over measured flank sections; includes vehicle occlusions')
    x0 = parked['left_x_from_y'][0] * y + parked['left_x_from_y'][1]
    x1 = parked['right_x_from_y'][0] * y + parked['right_x_from_y'][1]
    exclude_polygons.append(Polygon([[x0[0]-1,y[0]],[x1[0]+1,y[0]],
                                     [x1[-1]+1,y[-1]],[x0[-1]-1,y[-1]]]))

    vehicle = load_json('vehicle_completion_constraint.json')
    from vehicle_completion_geometry import road_z, curb_x
    y = np.arange(vehicle['repair_y'][0], vehicle['repair_y'][1] + .001, .1)
    xy = np.column_stack((curb_x(y, vehicle), y))
    append_line(segments, 'vehicle_occluded_curb', xy, 'vehicle_completion_constraint.json',
                'inferred', .85, True, road, tree, z=road_z(xy, vehicle),
                lateral_uncertainty_m=.17,
                inference='User-approved curb continuation under removed car from before/after measured steps')
    exclude_polygons.append(Polygon([[xy[0,0]-1,y[0]],[xy[0,0]+1,y[0]],
                                     [xy[-1,0]+1,y[-1]],[xy[-1,0]-1,y[-1]]]))
    return segments, exclude_polygons, ignored_caps


def candidate_latest_road_check(point, lateral, side_sign, road, tree):
    """A real kerb needs road inside, not a blue road continuing across it."""
    import numpy as np
    ids = tree.query_ball_point(point[:2], 1.25)
    q = road[ids]
    if not len(q):
        return False, dict(reason='no_current_road_support', inside=0, outside=0)
    delta = q[:, :2] - point[:2]
    outward = np.asarray(lateral) * side_sign
    normal = delta.dot(outward)
    along = delta.dot(np.array([-outward[1], outward[0]]))
    same_surface = np.abs(q[:, 2] - point[2]) < .15
    inner = (normal > -.95) & (normal < -.15) & (np.abs(along) < .70) & same_surface
    outer = (normal > .22) & (normal < .95) & (np.abs(along) < .70) & same_surface
    ni, no = int(inner.sum()), int(outer.sum())
    good = ni >= 3 and no <= max(2, .10 * ni)
    return good, dict(reason='latest_road_consistent' if good else 'insufficient_or_crossing_blue_support',
                     inside=ni, outside=no)


def automatic_curves(road, tree, exclusions, guard):
    """Join only consecutive, directly supported side measurements.

    No smoothing through a missing section and no pairing across trajectory
    branches. Object/width/prior limits are never promoted into physical kerbs.
    """
    import numpy as np
    original = load_json('outputs_geometry/sections.json')['records']
    current = load_json('outputs_trajectory/sections.json')['records']
    segments, decisions = [], []
    for side, sign in [('left', 1.), ('right', -1.)]:
        candidates = []
        for a, b in zip(original, current):
            begun = time.monotonic()
            u = b.get('road_' + side)
            record = dict(index=b['index'], side=side, selected=False)
            if u is None or b.get('branch'):
                record['reason'] = 'missing_or_branch'; decisions.append(record); candidates.append(None); continue
            xy = np.asarray(b['center'][:2]) + np.asarray(b['lateral']) * u
            source = b.get('boundary_sources', {}).get(side, '')
            if any(p.contains_point(xy, radius=.05) for p in exclusions):
                record['reason'] = 'reviewed_local_geometry_has_priority'; decisions.append(record); candidates.append(None); continue
            raw = a[side + '_candidates']
            matches = [q for q in raw if abs(q['u'] - u) <= .45]
            chosen = min(matches, key=lambda q: abs(q['u'] - u)) if matches else None
            # These original candidates already require two surface planes,
            # >=0.6m platform, 6-30cm step and CornerMap support.
            direct = chosen is not None and chosen['corner_count'] >= 3 and chosen['corner_span'] >= .4
            if direct:
                point = np.asarray(chosen['point'])
                okay, support = candidate_latest_road_check(point, b['lateral'], sign, road, tree)
                record.update(support)
                direct = okay
            if not direct:
                record.setdefault('reason', 'no_matching_two_surface_corner_supported_curb')
                # Preserve uncertain *section ends* only as review evidence.
                # This is explicitly not the road boundary used by the planner.
                z = float(np.interp(u, b['profile_u'],
                                   np.asarray(b['profile_z'], dtype=float)))
                record.update(xyz=[float(xy[0]), float(xy[1]), z] if np.isfinite(z) else None,
                              boundary_source=source)
                decisions.append(record); candidates.append(None); continue
            record.update(selected=True, xyz=point.tolist(), boundary_source=source,
                          step_height_m=chosen['step_height'], corner_points=chosen['corner_count'],
                          platform_roughness_m=chosen['platform_roughness'])
            decisions.append(record)
            candidates.append(dict(point=point, section=b, evidence=record))
            if b['index'] % 100 == 0:
                guard.checkpoint(time.monotonic() - begun)

        groups, group = [], []
        for candidate in candidates:
            if candidate is None:
                if group: groups.append(group); group = []
                continue
            if group:
                prev, now = group[-1], candidate
                a, b = prev['section'], now['section']
                displacement = now['point'] - prev['point']
                parallel = np.dot(a['forward'], b['forward']) >= np.cos(np.deg2rad(20.))
                continuous = (a['chain_id'] == b['chain_id'] and
                              0 < b['s'] - a['s'] <= 1.5 and parallel and
                              np.linalg.norm(displacement[:2]) <= 1.65 and
                              abs(np.dot(displacement[:2], a['lateral'])) <= .65 and
                              abs(displacement[2]) <= .25)
                if not continuous:
                    groups.append(group); group = []
            group.append(candidate)
        if group: groups.append(group)
        for j, group in enumerate(groups):
            if len(group) < 2:
                group[0]['evidence']['run_reason'] = 'isolated_measurement'; continue
            span = group[-1]['section']['s'] - group[0]['section']['s']
            # Sections overlap by 2m; >=5m span ensures disjoint end evidence.
            enabled = span >= 5.0 and len(group) >= 6
            p = np.asarray([c['point'] for c in group])
            for c in group:
                c['evidence']['run_reason'] = 'longitudinal_support' if enabled else 'short_unconfirmed_run'
            append_line(segments, 'geometry_%s_%03d' % (side, j), p[:, :2],
                        'outputs_geometry/sections.json:SurfMap_CornerMap_candidates',
                        'confirmed' if enabled else 'uncertain', .85 if enabled else .45,
                        enabled, road, tree, z=p[:, 2],
                        section_indices=[c['section']['index'] for c in group],
                        independent_support_span_m=float(span),
                        lateral_uncertainty_m=.25,
                        latest_road_check='inside measured blue; no blue continuation through outer side')
    return segments, decisions


def write_pcd(path, points, colors):
    import numpy as np
    dtype = np.dtype([(name, '<f4') for name in ('x','y','z','rgb')])
    data = np.empty(len(points), dtype=dtype)
    for i, name in enumerate(('x','y','z')): data[name] = points[:, i]
    data['rgb'] = np.asarray(colors, '<u4').view('<f4')
    header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\n'
              'TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\n'
              'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n' % (len(data), len(data)))
    partial = path.with_suffix('.pcd.partial')
    with partial.open('wb') as f:
        f.write(header.encode('ascii')); data.tofile(f)
    partial.replace(path)
    from pcd_io import read_pcd
    readback = read_pcd(path)
    assert readback.dtype == dtype and np.array_equal(readback, data)


def plot_products(segments, background, road, out, guard):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    colors = {'confirmed':'#16a34a', 'inferred':'#f59e0b', 'uncertain':'#d946ef'}
    def panel(ax, bounds=None):
        a, b = background, road
        if bounds:
            x0,x1,y0,y1 = bounds
            a = a[(a[:,0]>=x0)&(a[:,0]<=x1)&(a[:,1]>=y0)&(a[:,1]<=y1)]
            b = b[(b[:,0]>=x0)&(b[:,0]<=x1)&(b[:,1]>=y0)&(b[:,1]<=y1)]
        a = a[::max(1,len(a)//50000)]; b = b[::max(1,len(b)//45000)]
        ax.scatter(a[:,0], a[:,1], c='#b9bdc4', s=.3, rasterized=True)
        ax.scatter(b[:,0], b[:,1], c='#5b8cfa', s=.4, rasterized=True)
        for s in segments:
            p = np.asarray(s['xyz'])
            if bounds and (p[:,0].max()<x0 or p[:,0].min()>x1 or p[:,1].max()<y0 or p[:,1].min()>y1): continue
            ax.plot(p[:,0],p[:,1],color=colors[s['status']],
                    lw=1.8 if bounds else .8,ls='-' if s['planner_enabled'] else '--')
        if bounds: ax.set_xlim(x0,x1); ax.set_ylim(y0,y1)
        ax.set_aspect('equal'); ax.set_xlabel('map X (m)'); ax.set_ylabel('map Y (m)')
        ax.grid(alpha=.15)
    legend=[Line2D([0],[0],color=colors[k],lw=2,label=label) for k,label in
            [('confirmed','Supported kerb (enabled)'),('inferred','Reviewed inferred kerb (enabled)'),
             ('uncertain','Uncertain / no planner wall')]]
    begun=time.monotonic()
    extent=[float(road[:,0].min()-15),float(road[:,0].max()+15),
            float(road[:,1].min()-15),float(road[:,1].max()+15)]
    fig, ax = plt.subplots(figsize=(10,14)); panel(ax,extent)
    ax.set_title('Road boundaries from physical kerbs\nSampling holes / canopy / review caps do not create barriers')
    ax.legend(handles=legend,loc='lower left',fontsize=9)
    fig.tight_layout(); fig.savefig(out/'boundary_overview.png',dpi=180); plt.close(fig)
    guard.checkpoint(time.monotonic()-begun)
    views=[('Curved island',[-164,-143,-129,-107]),
           ('North entrance: south opening retained',[-151,-121,140,169]),
           ('East access: unsupported gaps remain open',[-77,-33,120,163]),
           ('Low lawn kerbs: paved crossing retained',[-43,20,-4,22]),
           ('Parked-road fit',[-150,-136,-55,-5]),
           ('Latest vehicle-occluded curb',[-61,-48,117,133])]
    fig, axes=plt.subplots(2,3,figsize=(20,13))
    for ax,(title,bounds) in zip(axes.flat,views):
        begun=time.monotonic(); panel(ax,bounds); ax.set_title(title)
        guard.checkpoint(time.monotonic()-begun)
    fig.legend(handles=legend,loc='lower center',ncol=3)
    fig.tight_layout(rect=[0,.035,1,1]); fig.savefig(out/'boundary_local_reviews.png',dpi=180); plt.close(fig)


def main():
    from resource_guard import ResourceGuard
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        from scipy.spatial import cKDTree
        from pcd_io import read_pcd, xyz_array
        out=ROOT/'outputs_road_boundary'; out.mkdir(exist_ok=True)
        inputs=['outputs_vehicle_completion/full/GlobalMap_XYZRGB.pcd',
                'outputs_geometry/sections.json','outputs_trajectory/sections.json',
                'curved_curb_constraint.json','entry_boundary_constraint.json',
                'east_access_constraint.json','lawn_boundary_constraint.json',
                'parked_road_constraint.json','vehicle_completion_constraint.json',
                'outputs_curved_curb/curb_trace_measured.json',
                'outputs_lawn_boundary/roi_complete.npz']
        stamps={name:dict(bytes=(ROOT/name).stat().st_size,mtime_ns=(ROOT/name).stat().st_mtime_ns)
                for name in inputs}
        source=read_pcd(ROOT/inputs[0]); blue_parts=[]; background=[]
        for start in range(0,len(source),150000):
            begun=time.monotonic(); part=source[start:start+150000]
            blue=part['rgb'].view('<u4')==255
            blue_parts.append(xyz_array(part[blue])); background.append(xyz_array(part[~blue][::30]))
            guard.checkpoint(time.monotonic()-begun)
        road=np.concatenate(blue_parts); background=np.concatenate(background)
        tree=cKDTree(road[:,:2])
        print('Measured road points:',len(road),flush=True)
        begun=time.monotonic()
        explicit,exclusions,caps=explicit_curves(road,tree,guard)
        guard.checkpoint(time.monotonic()-begun)
        automatic,decisions=automatic_curves(road,tree,exclusions,guard)
        segments=explicit+automatic
        print('Explicit curves:',len(explicit),'section curves:',len(automatic),flush=True)
        document=dict(schema_version=1,frame_id='map',segments=segments,
                      metadata=dict(generated_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                                    sampling_spacing_m=.10,coordinate_meaning='estimated road-side kerb foot at local road height',
                                    wall_height_added=False,vehicle_inflation_added=False,
                                    confidence_interpretation='evidence rank, not a calibrated probability',
                                    uncertain_policy='never enabled by default; gaps are not fabricated obstacles',
                                    source_stamps=stamps,ignored_edit_caps=caps))
        (out/'boundary_segments.json').write_text(json.dumps(document,indent=2,allow_nan=False)+'\n')
        (out/'section_decisions.json').write_text(json.dumps(decisions,indent=2,allow_nan=False)+'\n')
        counts={}; origins=[]; point_parts=[]; rgb_parts=[]
        color={'confirmed':0x00ff00,'inferred':0xffa500,'uncertain':0xff00ff}
        for subset,filename in [('enabled','Road_Boundary.pcd'),('inferred','Road_Boundary_Inferred.pcd'),
                                 ('uncertain','Road_Boundary_Uncertain.pcd'),('all','Boundary_Review.pcd')]:
            chosen=[(i,s) for i,s in enumerate(segments) if subset=='all' or
                    (subset=='enabled' and s['planner_enabled']) or s['status']==subset]
            xyz=np.concatenate([np.asarray(s['xyz'],np.float32) for i,s in chosen]) if chosen else np.empty((0,3),np.float32)
            rgb=np.concatenate([np.full(len(s['xyz']),color[s['status']],np.uint32) for i,s in chosen]) if chosen else np.empty(0,np.uint32)
            write_pcd(out/filename,xyz,rgb); counts[filename]=len(xyz)
            if subset=='all':
                origins=np.concatenate([np.full(len(s['xyz']),i,np.uint32) for i,s in chosen])
                np.savez(out/'boundary_point_provenance.npz',segment_index=origins,
                         planner_enabled=np.array([s['planner_enabled'] for s in segments],bool)[origins],
                         status=np.array([{'confirmed':1,'inferred':2,'uncertain':0}[s['status']] for s in segments],np.uint8)[origins],
                         confidence=np.array([s['confidence'] for s in segments],np.float32)[origins],
                         source_index=np.full(len(origins),-1,np.int64))
        total=collections.Counter(); enabled_length=0
        for s in segments:
            total[s['status']]+=s['length_m']
            if s['planner_enabled']: enabled_length+=s['length_m']
        coverage=dict(section_side_observations=len(decisions),
                      direct_measurements=sum(d['selected'] for d in decisions),
                      enabled_section_measurements=sum(d.get('run_reason')=='longitudinal_support' for d in decisions),
                      decision_reasons=dict(collections.Counter(d['reason'] for d in decisions)))
        for name,stamp in stamps.items():
            assert (ROOT/name).stat().st_size==stamp['bytes'] and (ROOT/name).stat().st_mtime_ns==stamp['mtime_ns']
        report=dict(boundary_segments=len(segments),length_by_status_m=dict(total),
                    planner_enabled_length_m=enabled_length,pcd_points=counts,
                    current_measured_road_points=len(road),coverage=coverage,
                    input_files_unchanged=True,no_map_labels_or_points_edited=True,
                    point_spacing_max_xy_m=.100001,excluded_caps=caps,
                    limitation='Partial physical-kerb coverage, not a closed drivable polygon. Uncertain gaps remain unprotected by this layer; live obstacle detection remains necessary.',
                    runtime=dict(cpu_threads=1,duty_cycle=.5,nice=19,gpu_used=False),
                    provenance='All boundary samples are geometric estimates, source_index=-1; confirmed means geometric/review support, not literal raw returns')
        spacing = max(float(np.linalg.norm(np.diff(np.asarray(s['xyz'])[:, :2], axis=0), axis=1).max())
                      for s in segments)
        assert spacing <= .100001
        assert len({s['id'] for s in segments}) == len(segments)
        assert all(not s['planner_enabled'] for s in segments if s['status'] == 'uncertain')
        crossing = cap_crossings(segments,caps)
        assert not crossing, 'Enabled boundaries cross open road caps: %r' % crossing
        provenance=np.load(out/'boundary_point_provenance.npz')
        review=read_pcd(out/'Boundary_Review.pcd')
        enabled=read_pcd(out/'Road_Boundary.pcd')
        assert len(review)==len(provenance['segment_index'])
        assert np.array_equal(review[provenance['planner_enabled']],enabled)
        assert (provenance['source_index']==-1).all()
        report['validation'] = dict(finite_coordinates=True,unique_ids=True,
                                    maximum_measured_sample_step_m=spacing,
                                    uncertain_curves_all_disabled=True,
                                    pcd_roundtrip_exact=True,
                                    pcd_provenance_rows_exact=True,
                                    artificial_cap_crossings=0,
                                    source_file_sizes_and_mtimes_unchanged=True)
        (out/'quality_report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        (out/'RESULT.txt').write_text(
            'Physical road/kerb boundary products\n\n'
            'boundary_segments.json is the authoritative ordered-curve input for the grid overlay.\n'
            'Road_Boundary.pcd contains enabled supported and reviewed inferred boundaries.\n'
            'Boundary_Review.pcd contains all curves, including disabled uncertainty.\n'
            'Green: supported; orange: reviewed inferred; magenta: uncertain and disabled.\n'
            'Road_Boundary_Inferred.pcd and Road_Boundary_Uncertain.pcd are separate inspection layers.\n'
            'boundary_point_provenance.npz indexes Boundary_Review.pcd rows to segments.\n'
            'Every point is a geometric line sample, not an added raw map measurement; source_index=-1.\n'
            'The original full and cleaned maps are unchanged.\n\n'
            'Sources: reviewed open physical curves plus cached original SurfMap/CornerMap cross-sections.\n'
            'Automatic lines require actual inner/outer surfaces and CornerMap edge evidence, matching the\n'
            'current measured blue road and at least 5m of consecutive longitudinal support.\n'
            'No red-cloud contour, canopy projection, vehicle silhouette, missing-data hole or finite edit cap\n'
            'is used as a physical boundary. No unsupported section gaps are joined.\n'
            'Review-only lawn guides farther than 1.5m from classified road do not constrain the planner.\n\n'
            'Coordinates are in map metres, at estimated local road-side kerb-foot elevation. No wall height\n'
            'or robot inflation is added. Confidence is an evidence rank, not a calibrated probability.\n'
            'Coverage is partial: missing/uncertain sections remain unprotected by this layer.\n'
            'The planner must retain its existing live obstacle processing and footprint checks.\n\n'
            'Rebuild: python3 -B build_road_boundaries.py\n'
            'CPU1, nice19, idle I/O, ~50% duty, guarded memory/load, no GPU.\n'
            'See quality_report.json, boundary_overview.png, boundary_local_reviews.png.\n')
        plot_products(segments,background,road,out,guard)
        print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':
    main()
