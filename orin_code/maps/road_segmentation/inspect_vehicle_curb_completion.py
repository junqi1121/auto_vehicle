from workspace_runtime import activate
ROOT=activate()
from resource_guard import ResourceGuard
import time,json

def main():
 with ResourceGuard({'cpu_threads':1}) as guard:
  guard.wait_if_busy()
  import numpy as np
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  out=ROOT/'outputs_vehicle_completion';out.mkdir(exist_ok=True)
  a=np.load(ROOT/'outputs_vehicle_remnant/east_roi.npz');p=a['points'];ids=a['source_indices'];rgb=a['rgb'];h=a['height']
  rem=np.load(ROOT/'outputs_vehicle_remnant_clean/removal_mask.npy',mmap_mode='r')[ids]
  fig,axes=plt.subplots(4,2,figsize=(13,14));stats=[]
  for y,ax in zip([118.5,120.5,122,123.5,125,127,129,131],axes.flat):
   began=time.monotonic();take=(abs(p[:,1]-y)<.5)&(p[:,0]>-59)&(p[:,0]<-53)&(p[:,2]>-.6)&(p[:,2]<.5)
   ax.scatter(p[take,0],p[take,2],s=3,c='gray',alpha=.5)
   b=take&~rem&(rgb==255);r=take&~rem&(rgb!=255)
   ax.scatter(p[r,0],p[r,2],s=3,c='red');ax.scatter(p[b,0],p[b,2],s=3,c='blue')
   ax.set_title('y=%.1f +/-0.5'%y);ax.set_ylim(-.6,.5);ax.set_xlim(-59,-53);ax.grid(alpha=.3)
   rows=[]
   for x in np.arange(-58.8,-53,.1):
    s=take&(p[:,0]>=x)&(p[:,0]<x+.1)
    if s.sum()>2:rows.append([float(x+.05),int(s.sum()),*np.quantile(p[s,2],[.1,.25,.5,.75,.9]).tolist()])
   stats.append({'y':y,'columns':['x','n','q10','q25','q50','q75','q90'],'samples':rows})
   guard.checkpoint(time.monotonic()-began)
  fig.tight_layout();fig.savefig(out/'curb_raw_cross_sections.png',dpi=140);plt.close(fig)
  (out/'curb_raw_bins.json').write_text(json.dumps(stats,indent=2))
  print('Done')
if __name__=='__main__':main()
