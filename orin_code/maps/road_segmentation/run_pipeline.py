#!/usr/bin/env python3
"""Offline road-map builder. Does not connect to ROS or change live maps."""
import argparse
import json
import logging
import os
from pathlib import Path
import subprocess
import select
import sys
import time
from workspace_runtime import activate
activate()
import yaml
from resource_guard import ResourceGuard, GuardStopped, GuardResourceExceeded

ROOT=Path(__file__).resolve().parent


def infer(records, config, guard):
    import numpy as np
    pending=[]
    width=config.get('semantic',{}).get('inference_width',640)
    for record in records:
        if not record['valid']: continue
        valid_cache=False
        if Path(record['semantics_path']).exists():
            with np.load(record['semantics_path'],allow_pickle=False) as cached:
                valid_cache=int(cached['inference_shape'][1])==width
        if not valid_cache: pending.append(record)
    if not pending: return
    stderr=(Path(config['output'])/'semantic_worker.log').open('a')
    process=subprocess.Popen([config['semantic_python'],'-B',str(ROOT/'semantic_worker.py'),'--stdin','--threads',str(config['resources']['cpu_threads']),'--inference-width',str(width)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stderr,text=True,bufsize=1)
    try:
        for count,record in enumerate(pending):
            guard.wait_if_busy(); started=time.monotonic()
            request={'id':record['index'],'image_path':record['image_path'],'output_path':record['semantics_path']}
            process.stdin.write(json.dumps(request)+'\n'); process.stdin.flush()
            while not select.select([process.stdout],[],[],0.5)[0]:
                guard.check_stop()
                if process.poll() is not None: raise RuntimeError('semantic worker exited before replying')
            line=process.stdout.readline()
            if not line: raise RuntimeError('semantic worker stopped; inspect semantic_worker.log')
            result=json.loads(line)
            if not result.get('ok'): raise RuntimeError(result)
            if count%10==0 or count+1==len(pending): print('INFER %d/%d keyframe=%d seconds=%s'%(count+1,len(pending),record['index'],result['seconds']),flush=True)
            guard.checkpoint(time.monotonic()-started)
        process.stdin.close()
        if process.wait(timeout=30)!=0: raise RuntimeError('semantic worker exited with errors')
    finally:
        if process.poll() is None:
            process.terminate()
            try: process.wait(timeout=10)
            except subprocess.TimeoutExpired: process.kill(); process.wait()
        stderr.close()


def contact_sheet(records, config):
    import numpy as np
    from PIL import Image,ImageDraw
    records=[r for r in records if r['valid'] and Path(r['semantics_path']).exists()]
    output=Path(config['output']); (output/'review').mkdir(exist_ok=True)
    for start in range(0,len(records),12):
        subset=records[start:start+12]
        canvas=Image.new('RGB',(960,225*((len(subset)+2)//3)),(240,240,240))
        draw=ImageDraw.Draw(canvas)
        for j,record in enumerate(subset):
            im=Image.open(record['image_path']).convert('RGB')
            a=np.asarray(im).copy()
            with np.load(record['semantics_path']) as sem:
                road=sem['road']>=0.8; removable=sem['removable']>=0.85
                a[road]=(0.55*a[road]+0.45*np.array([0,80,255])).astype(np.uint8)
                a[removable]=(0.5*a[removable]+0.5*np.array([255,30,30])).astype(np.uint8)
            tile=Image.fromarray(a).resize((320,200))
            x,y=j%3*320,j//3*225
            canvas.paste(tile,(x,y)); draw.text((x+4,y+203),'keyframe %d, t %.1fs'%(record['index'],record['pose_time']-records[0]['pose_time']),fill=(0,0,0))
        canvas.save(str(output/'review'/('semantics_%03d.jpg'%start)),quality=85)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default=str(ROOT/'config.yaml'))
    parser.add_argument('--stage',choices=['sample','prepare','infer','fuse','export','all'],default='sample')
    parser.add_argument('--sample-count',type=int,default=30)
    args=parser.parse_args()
    config=yaml.safe_load(Path(args.config).read_text())
    if ROOT not in Path(config['output']).resolve().parents:
        raise ValueError('All output must stay inside the road_segmentation workspace')
    output=Path(config['output']); output.mkdir(parents=True,exist_ok=True)
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(message)s')
    with ResourceGuard(config['resources']) as guard:
        guard.wait_if_busy()
        import numpy as np
        from pcd_io import read_pcd
        from bag_frames import Poses,extract_frames
        pose_records=read_pcd(Path(config['maps'])/'transformations.pcd')
        poses=Poses(pose_records,config['sampling']['max_pose_gap_s'])
        if args.stage=='sample': indices=np.unique(np.linspace(0,len(pose_records)-1,args.sample_count).round().astype(int))
        else: indices=np.arange(0,len(pose_records),config['sampling'].get('frame_stride',1))
        if args.stage in ['sample','prepare','all']:
            records=extract_frames(config,poses,indices,guard)
            manifest=output/('sample_manifest.json' if args.stage=='sample' else 'manifest.json')
            manifest.write_text(json.dumps(records,indent=2))
        else:
            records=json.loads((output/'manifest.json').read_text())
        if args.stage in ['sample','infer','all']:
            infer(records,config,guard)
            if args.stage=='sample': contact_sheet(records,config)
        if args.stage in ['sample','prepare','infer']: return
        from map_fusion import fuse
        points_struct=read_pcd(Path(config['maps'])/'GlobalMap.pcd')
        points=points_struct.view(np.float32).reshape(-1,4)
        evidence=fuse(points,poses,records,config,guard)
        if args.stage=='fuse': return
        from map_export import export_map
        export_map(points,poses,evidence,records,config,guard)


if __name__=='__main__':
    try: main()
    except (GuardStopped,GuardResourceExceeded) as exc:
        print('Stopped safely: %s'%exc,file=sys.stderr)
        sys.exit(2)
