"""Offline review of three confirmation holds; explicitly exclude misoperation."""
from pathlib import Path
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import rosbag
import yaml

ROOT=Path('/home/paper/interaction')
OUT=Path(__file__).resolve().parent
SOURCE=ROOT/'yolo_ws/data/throttle_calibration'
VOID='20261022_203850_rb_throttle_z4umld8c'
RUNS=['20261022_203914_rb_throttle_6aid7mi4',
      '20261022_204032_rb_throttle_nyxafhld',
      '20261022_204220_rb_throttle_hv6ld0l6']
rows=[]
fig,axes=plt.subplots(3,1,figsize=(11,9))
for name,ax in zip(RUNS,axes):
    session=SOURCE/name
    segment=pd.read_csv(session/'segments.csv').iloc[0]
    samples=pd.read_csv(session/'samples.csv')
    origin=float(np.median(samples.ros_time-samples.elapsed_s))
    a,b=segment.start_elapsed_s,segment.end_elapsed_s
    odom=[];commands=[];can=[]
    with rosbag.Bag(str(session/'performance.bag')) as bag:
        for topic,msg,stamp in bag.read_messages(topics=['/odom','/cmd_ll_ctrl','/vehicle/speed_mps']):
            t=stamp.to_sec()-origin
            if topic=='/odom':
                v=msg.twist.twist.linear
                odom.append(dict(t=t,speed=float(np.linalg.norm([v.x,v.y,v.z])),stamp=msg.header.stamp.to_sec()))
            elif topic=='/cmd_ll_ctrl':commands.append(dict(t=t,command=msg.linear.x))
            else:can.append(dict(t=t,speed=msg.data))
    odom=pd.DataFrame(odom).drop_duplicates('stamp').sort_values('t')
    can=pd.DataFrame(can).sort_values('t')
    commands=pd.DataFrame(commands)
    row=dict(session=name,throttle_percent=float(segment.throttle_percent),hold_seconds=float(b-a),
             recording_error=yaml.safe_load((session/'metadata.yaml').read_text()).get('recording_error'))
    for seconds in [10,5,3,2]:
        tail=odom[(odom.t>=b-seconds)&(odom.t<b)]
        row.update({f'last{seconds}_samples':len(tail),f'last{seconds}_mean_mps':float(tail.speed.mean()),
                    f'last{seconds}_std_mps':float(tail.speed.std(ddof=0)),
                    f'last{seconds}_slope_mps2':float(np.polyfit(tail.t-tail.t.iloc[0],tail.speed,1)[0])})
    values=commands[(commands.t>=a+.2)&(commands.t<b)].command.unique()
    row['observed_final_hold_commands_percent']=','.join(str(v) for v in sorted(values))
    row['map_anchor_usable']=segment.throttle_percent in [25,28]
    rows.append(row)
    ax.plot(odom.t-a,odom.speed,label='/odom speed')
    ax.step(can.t-a,can.speed,where='post',label='CAN speed',alpha=.65)
    goal={25:1.75,28:2.0,57:3.5}[segment.throttle_percent]
    ax.axhline(goal,color='black',linestyle=':',label=f'Intended goal {goal:g} m/s')
    ax.axvline(b-a,color='gray',linestyle='--',label='RB release')
    ax.axvspan(max(0,b-a-5),b-a,color='green',alpha=.1,label='Final 5-second window')
    ax.set_title(f'{segment.throttle_percent:.0f}% throttle | {name[9:15]}')
    ax.set_ylabel('Speed (m/s)');ax.set_xlim(0,float(samples.elapsed_s.max())-a);ax.grid(alpha=.25)
axes[0].legend(ncol=3,fontsize=8)
axes[-1].set_xlabel('Seconds since RB hold started')
fig.tight_layout();fig.savefig(str(OUT/'confirmation_runs.png'),dpi=160)
plt.close(fig)
results=pd.DataFrame(rows)
results.to_csv(OUT/'confirmation_summary.csv',index=False)
old=pd.read_csv(ROOT/'analysis/throttle_calibration_20261022/hold_summary.csv')
anchors=old[old.throttle_percent<=60][['throttle_percent','last5_mean_mps']].copy()
anchors=pd.concat([anchors,results[results.map_anchor_usable][['throttle_percent','last5_mean_mps']]])
anchors=anchors.sort_values('last5_mean_mps').reset_index(drop=True)
anchors.to_csv(OUT/'proposed_measured_anchors.csv',index=False)
queries=np.array([1.75,2.0,3.0,3.5])
examples=pd.DataFrame(dict(target_mps=queries,proposed_base_throttle_percent=np.interp(
    queries,anchors.last5_mean_mps,anchors.throttle_percent)))
examples.to_csv(OUT/'proposed_target_examples.csv',index=False)
manifest=dict(analysis_only=True,controller_changes_made=False,
    excluded=[dict(session=VOID,reason='User voided this run due to misoperation; never used for calibration.')],
    reviewed=RUNS,
    provisional=[dict(session=RUNS[-1],reason='57% terminal plateau is short; final 5-second mean includes acceleration. Keep as confirmation only.')],
    prior_80percent='Still excluded from definitive map because its plateau is short.',
    proposed_anchors_source='Original 10–60% anchors plus stable 25% and 28% holds; nothing applied.')
(OUT/'selection.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(results.to_string(index=False))
print('\nUPDATED EXAMPLE BASE THROTTLES\n'+examples.to_string(index=False))
