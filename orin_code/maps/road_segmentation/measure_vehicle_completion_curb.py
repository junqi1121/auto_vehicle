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
  a=np.load(ROOT/'outputs_vehicle_remnant/east_roi.npz');p=a['points'];ids=a['source_indices'];rgb=a['rgb']
  rem=np.load(ROOT/'outputs_vehicle_remnant_clean/removal_mask.npy',mmap_mode='r')[ids]
  low=(p[:,0]>-58.3)&(p[:,0]<-53)&(p[:,1]>117)&(p[:,1]<133)&(p[:,2]>-.6)&(p[:,2]<.4)
  v=p[low];color=rgb[low];rr=rem[low]
  def design(q):
   x=q[:,0]+56;y=q[:,1]-125
   return np.column_stack((np.ones(len(q)),x,y,x*x,x*y,y*y))
  def robust(q,z):
   A=design(q);keep=np.ones(len(q),bool)
   for _ in range(7):
    c=np.linalg.lstsq(A[keep],z[keep],rcond=None)[0];e=z-A@c;mad=np.median(abs(e[keep]-np.median(e[keep])))*1.4826
    keep=abs(e)<max(.025,min(.07,3*mad))
   return c,keep
  road=v[color==255];c,ki=robust(road,road[:,2]);height=v[:,2]-design(v)@c
  witnesses=[]
  ys=[118,119,120,121,128,129,130,131,132]
  fig,axes=plt.subplots(3,3,figsize=(13,10))
  for y,ax in zip(ys,axes.flat):
   begin=time.monotonic();sel=(abs(v[:,1]-y)<.5)&(v[:,0]<-56.9)&(height<.25)&(height>-.04)
   q=v[sel];h=height[sel]
   candidates=[]
   for cx in np.arange(-58.05,-57,.01):
    inner=(q[:,0]>cx+.08)&(q[:,0]<cx+.45)
    outer=(q[:,0]<cx-.08)&(q[:,0]>cx-.45)
    riser=(abs(q[:,0]-cx)<.08)&(h>.035)&(h<.14)
    if inner.sum()<2 or outer.sum()<3 or riser.sum()<2:continue
    ih=np.median(h[inner]);oh=np.median(h[outer]);step=oh-ih
    if step<.065 or step>.23:continue
    score=abs(ih)+np.median(abs(h[inner]-ih))+.5*np.median(abs(h[outer]-oh))-.002*min(20,riser.sum())
    candidates.append((score,cx,step,int(inner.sum()),int(outer.sum()),int(riser.sum()),ih,oh))
   best=sorted(candidates)[0] if candidates else None
   ax.scatter(q[:,0],h,s=7,c='gray');ax.axhline(0,c='blue',lw=.6)
   if best:
    _,cx,step,ni,no,nr,ih,oh=best
    witnesses.append({'y':y,'x':float(cx),'step':float(step),'n_inside':ni,'n_outside':no,'n_riser':nr,'road_offset':float(ih),'platform_offset':float(oh)})
    ax.axvline(cx,c='limegreen');ax.set_title('Y=%s x=%.3f step=%.3f'%(y,cx,step))
   ax.set_xlim(-58.2,-56.9);ax.set_ylim(-.04,.25);ax.grid(alpha=.2)
   guard.checkpoint(time.monotonic()-begin)
  X=np.array([[1,w['y']-125] for w in witnesses]);x=np.array([w['x'] for w in witnesses]);bc=np.linalg.lstsq(X,x,rcond=None)[0]
  zroad=design(v)@c
  # Fit raised sidewalk relative to road. Exclude vehicle and foliage/trunks.
  curb=bc[0]+bc[1]*(v[:,1]-125)
  platform=(v[:,0]<curb-.12)&(v[:,0]>curb-.7)&((v[:,1]<122)|(v[:,1]>127.5))&(height>.06)&(height<.26)
  pc,pk=robust(v[platform],v[platform,2])
  tops=[]
  for w in witnesses:
   tt=(abs(v[:,1]-w['y'])<.5)&(abs(v[:,0]-w['x'])<.17)&(height>.04)&(height<.22)
   tops.append([w['y'],float(np.quantile(height[tt],.85)),int(tt.sum())])
  T=np.array([[1,t[0]-125] for t in tops]);tz=np.array([t[1] for t in tops]);tc=np.linalg.lstsq(T,tz,rcond=None)[0]
  report={'coordinate_origin_xy':[-56,125],'road_design':['1','x+56','y-125','(x+56)^2','(x+56)*(y-125)','(y-125)^2'],'road_coefficients':c.tolist(),'road_fit_points':len(road),'road_inlier_points':int(ki.sum()),'road_residual_abs_quantile':np.quantile(abs(road[:,2]-design(road)@c),[.5,.9,.95,.99]).tolist(),'curb_x_model':'intercept + slope*(y-125)','curb_coefficients':bc.tolist(),'curb_witnesses':witnesses,'curb_fit_abs_residual':abs(X@bc-x).tolist(),'curb_top_height_model':'intercept + slope*(y-125), above fitted road','curb_top_height_coefficients':tc.tolist(),'curb_top_witnesses_y_height_count':tops,'curb_top_width_note':'0.10 m inferred cap width; vertical riser placement and height measured, cap width only approximate because sparse cross sections.','sidewalk_coefficients':pc.tolist(),'sidewalk_fit_points':int(platform.sum()),'recommended_repair_y':[121.8,127.6],'vehicle_occlusion_y':[122.3,127.2],'curb_width_estimate_m':.10,'note':'Inferred curb under vehicle is continuation from actual before/after stair-step; original source remains unchanged. Road east of curb, raised sidewalk west. Median step from witnesses.'}
  (out/'independent_curb_completion_geometry.json').write_text(json.dumps(report,indent=2));fig.tight_layout();fig.savefig(out/'curb_measured_witnesses.png',dpi=140);plt.close(fig)
  print(json.dumps(report,indent=2))
if __name__=='__main__':main()
