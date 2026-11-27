#!/usr/bin/env python3
"""Use the dense measured trace, independent of the simplified rule polygons."""
from workspace_runtime import activate
ROOT=activate()
import json
from resource_guard import ResourceGuard


def main():
    with ResourceGuard({'cpu_threads':1}) as guard:
        guard.wait_if_busy()
        import numpy as np
        out=ROOT/'outputs_lawn_boundary'
        roi=np.load(out/'roi_complete.npz'); local=np.load(out/'local_labels.npz')
        assert np.array_equal(roi['source_indices'],local['source_index'])
        p=roi['points']; before=local['before']; after=local['after']; ids=roi['source_indices']
        traces=json.loads((out/'measured_lawn_boundaries.json').read_text())
        def measured_y(name):
            xy=np.array([r['xy'] for r in traces[name] if not r['interpolated']])
            order=np.argsort(xy[:,0]); xy=xy[order]
            return np.interp(p[:,0],xy[:,0],xy[:,1])
        def measured_x(name):
            xy=np.array([r['xy'] for r in traces[name] if not r['interpolated']])
            order=np.argsort(xy[:,1]); xy=xy[order]
            return np.interp(p[:,1],xy[:,1],xy[:,0])
        wy=measured_y('west_lawn_front'); ey=measured_y('east_lawn_front')
        wx=measured_x('crossing_west_edge'); ex=measured_x('crossing_east_edge')
        masks={
            'west_measured_road_neighbor': ('preserve',(p[:,0]>-34)&(p[:,0]<-18)&(p[:,1]>wy-.8)&(p[:,1]<wy-.4)),
            'east_measured_road_neighbor': ('preserve',(p[:,0]>-5)&(p[:,0]<10)&(p[:,1]>ey-.8)&(p[:,1]<ey-.4)),
            'measured_crossing_interior': ('preserve',(p[:,1]>7)&(p[:,1]<16)&(p[:,0]>wx+.4)&(p[:,0]<ex-.4)),
            'west_measured_grass_neighbor': ('remove',(p[:,0]>-34)&(p[:,0]<-18)&(p[:,1]>wy+.4)&(p[:,1]<wy+1.3)),
            'east_measured_grass_neighbor': ('remove',(p[:,0]>-5)&(p[:,0]<10)&(p[:,1]>ey+.4)&(p[:,1]<ey+1.3)),
        }
        rows={}
        for name,(expectation,mask) in masks.items():
            mask &= before==2
            mismatch=mask & ((after!=2) if expectation=='preserve' else (after==2))
            rows[name]={'expectation':expectation,'baseline_blue_points':int(mask.sum()),
                        'mismatch_count':int(mismatch.sum()),'passed':bool(mask.any() and not mismatch.any()),
                        'mismatch_indices':ids[mismatch][:20].tolist(),
                        'mismatch_xyz':p[mismatch,:3][:20].tolist()}
        (out/'independent_curb_neighbor_review.json').write_text(json.dumps(rows,indent=2)+'\n')
        print(json.dumps(rows,indent=2),flush=True)


if __name__=='__main__':main()
