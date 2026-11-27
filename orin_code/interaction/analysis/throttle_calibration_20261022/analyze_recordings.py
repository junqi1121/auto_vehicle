"""Offline analysis of the RB calibration bags; does not initialize ROS nodes."""
from collections import Counter, defaultdict
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np
import pandas as pd
import rosbag
import yaml

ROOT = Path('/home/paper/interaction')
OUT = Path(__file__).resolve().parent
SOURCE = ROOT/'yolo_ws/data/throttle_calibration'
TOPICS = ['/odom', '/Odometry', '/localization', '/laser_odom_stamped',
          '/cmd_ll_ctrl_raw', '/cmd_ll_ctrl', '/vehicle/speed_kmh', '/vehicle/speed_mps']
results, inventories, traces, quality = [], [], [], []
extracted = defaultdict(list)


def stats(frame):
    if frame.empty:
        return {}
    t = frame.t.values
    v = frame.speed.values
    return dict(samples=len(frame), duration_s=float(t[-1]-t[0]), mean_mps=float(v.mean()),
                std_mps=float(v.std()), median_mps=float(np.median(v)),
                slope_mps2=float(np.polyfit(t-t[0], v, 1)[0]) if len(t)>1 else None,
                min_mps=float(v.min()), max_mps=float(v.max()))


def crossing(frame, threshold, after=-np.inf):
    a = frame.loc[frame.t>=after]
    # First of three consecutive samples over threshold, to reject isolated noise.
    above = (a.speed.values >= threshold)
    for i in range(len(a)-2):
        if above[i:i+3].all():
            return float(a.t.iloc[i])
    return np.nan


for session in sorted(SOURCE.iterdir()):
    samples = pd.read_csv(session/'samples.csv')
    segments = pd.read_csv(session/'segments.csv')
    metadata = yaml.safe_load((session/'metadata.yaml').read_text())
    origin = float(np.median(samples.ros_time-samples.elapsed_s))
    rows = defaultdict(list)
    counts = Counter()
    with rosbag.Bag(str(session/'performance.bag')) as bag:
        duration = bag.get_end_time()-bag.get_start_time()
        for topic, message, received in bag.read_messages():
            counts[(topic, message._type)] += 1
            if topic not in TOPICS:
                continue
            row = dict(session=session.name, topic=topic, ros_time=received.to_sec(),
                       t=received.to_sec()-origin)
            if message._type == 'nav_msgs/Odometry':
                p, v = message.pose.pose.position, message.twist.twist.linear
                row.update(stamp=message.header.stamp.to_sec(), x=p.x, y=p.y, z=p.z,
                    vx=v.x, vy=v.y, vz=v.z,
                    speed=float(np.linalg.norm([v.x,v.y,v.z])),
                    yaw_rate=message.twist.twist.angular.z,
                    frame=message.header.frame_id, child=message.child_frame_id)
                kind='odometry'
            elif message._type == 'geometry_msgs/PoseWithCovarianceStamped':
                p=message.pose.pose.position
                row.update(stamp=message.header.stamp.to_sec(), x=p.x, y=p.y, z=p.z)
                kind='poses'
            elif message._type == 'geometry_msgs/Twist':
                row.update(command=message.linear.x, steering=message.angular.z)
                kind='commands'
            else:
                row['value']=message.data
                kind='scalars'
            rows[topic].append(row)
            extracted[kind].append(row)
    inventory=dict(session=session.name, duration_s=duration,
        recording_error=metadata.get('recording_error'),
        topics=[dict(topic=k[0], type=k[1], count=n) for k,n in sorted(counts.items())])
    inventories.append(inventory)
    odom = pd.DataFrame(rows['/odom']).sort_values('t').drop_duplicates('stamp')
    commands = pd.DataFrame(rows['/cmd_ll_ctrl']).sort_values('t')
    can = pd.DataFrame(rows['/vehicle/speed_mps']).sort_values('t')
    fast = pd.DataFrame(rows['/Odometry']).sort_values('stamp')
    # Separately differentiate LiDAR poses over an actual 0.5 s time window.
    # These poses share the LiDAR sensor with /odom; this is not another sensor.
    if not fast.empty:
        fast = fast.drop_duplicates('stamp').copy()
        times=fast.stamp.values
        previous=np.column_stack([np.interp(times-.5,times,fast[axis].values)
                                  for axis in ['x','y','z']])
        fast['pose_speed_05s']=np.linalg.norm(fast[['x','y','z']].values-previous,axis=1)/.5
        fast.loc[times-times[0]<.5,'pose_speed_05s']=np.nan
    quality.append(dict(session=session.name, odom_hz=float(1/np.median(np.diff(odom.t))),
        odom_age_median_s=float(np.median(odom.ros_time-odom.stamp)),
        odom_age_p95_s=float(np.percentile(odom.ros_time-odom.stamp,95)),
        csv_joy_fresh_fraction=float(samples.joy_fresh.mean()),
        can_hz=float(1/np.median(np.diff(can.t))),
        samples=len(samples), max_odom_receive_gap_s=float(np.diff(odom.t).max())))
    for _, segment in segments.iterrows():
        q = float(segment.throttle_percent)
        a, b = segment.start_elapsed_s, segment.end_elapsed_s
        final = commands[(commands.t>=a-.01)&(commands.t<b)&(np.abs(commands.command-q)<1e-6)]
        step = float(final.t.iloc[0])
        held = odom[(odom.t>=step)&(odom.t<b)].copy()
        held['t']-=step
        end = b-step
        last5 = held[held.t>=end-5]
        last2 = held[held.t>=end-2]
        s5, s2 = stats(last5), stats(last2)
        plateau = s2['median_mps'] if q==80 else s5['median_mps']
        t10, t50, t90 = [crossing(held, plateau*f) for f in [.1,.5,.9]]
        tmove = crossing(held, .05)
        stable = held[(held.t>=t90)&(held.t<=end)]
        # Time after which all remaining samples stay within max(5%, 0.05 m/s).
        tolerance=max(.05, plateau*.05)
        outside=np.flatnonzero(np.abs(held.speed.values-plateau)>tolerance)
        settling=float(held.t.iloc[outside[-1]+1]) if len(outside) and outside[-1]+1<len(held) else np.nan
        ramp=held[(held.speed>=plateau*.25)&(held.speed<=plateau*.75)]
        mid_slope=stats(ramp).get('slope_mps2')
        can5 = can[(can.t>=b-5)&(can.t<b)]
        can2 = can[(can.t>=b-2)&(can.t<b)]
        motion = odom[(odom.t>=step)&(odom.t<b)]
        distance=np.linalg.norm(np.diff(motion[['x','y','z']].values,axis=0),axis=1).sum()
        after = commands[commands.t>=b]
        brakes = after[after.command<-.1]
        brake_start=float(brakes.t.iloc[0]) if len(brakes) else np.nan
        zeros = after[abs(after.command)<.01]
        release=float(zeros.t.iloc[0]) if len(zeros) else b
        next_nonzero=after[(after.t>release)&(abs(after.command)>.1)]
        coast_end=float(next_nonzero.t.iloc[0]) if len(next_nonzero) else float(commands.t.max())
        coast=odom[(odom.t>=release+.2)&(odom.t<coast_end)]
        coastslope=stats(coast).get('slope_mps2') if len(coast)>=3 else None
        raw=pd.DataFrame(rows['/cmd_ll_ctrl_raw'])
        rawstep=raw[(raw.t>=a-.01)&(raw.t<b)&(abs(raw.command-q)<1e-6)]
        forward_delay=step-float(rawstep.t.iloc[0]) if len(rawstep) else None
        pose5=fast[(fast.t>=b-5)&(fast.t<b)] if not fast.empty else pd.DataFrame()
        row=dict(session=session.name, segment_id=int(segment.segment_id), throttle_percent=q,
            hold_s=end, final_step_elapsed_s=step, raw_to_final_topic_delay_s=forward_delay,
            moving_005mps_delay_s=tmove, t10_s=t10,t50_s=t50,t90_s=t90,
            rise_10_90_s=t90-t10, settling_5percent_or_005mps_s=settling,
            midrange_accel_mps2=mid_slope,
            **{'last5_'+k:v for k,v in s5.items()}, **{'last2_'+k:v for k,v in s2.items()},
            can_last5_mean_mps=float(can5.value.mean()),can_last2_mean_mps=float(can2.value.mean()),
            pose_05s_last5_mean_mps=float(pose5.pose_speed_05s.mean()) if len(pose5) else None,
            max_steering_deg=float(np.abs(final.steering).max()),
            max_yaw_rate_rps=float(np.abs(held.yaw_rate).max()),
            travel_during_hold_m=float(distance),
            release_to_brake_s=brake_start-release if np.isfinite(brake_start) else None,
            zero_command_coast_s=coast_end-release,coast_slope_mps2=coastslope,
            map_usable=q<=60, map_speed_mps=s5['mean_mps'] if q<=60 else None)
        results.append(row)
        traces.append(dict(q=q,session=session.name,segment_id=int(segment.segment_id),step=step,
            end=end,held=held,commands=commands,odom=odom,can=can,fast=fast))

frame = pd.DataFrame(results).sort_values('throttle_percent')
frame.to_csv(OUT/'hold_summary.csv', index=False)
pd.DataFrame(quality).to_csv(OUT/'data_quality.csv',index=False)
for kind, rows in extracted.items():
    pd.DataFrame(rows).to_csv(OUT/(kind+'.csv'),index=False)
(OUT/'bag_inventory.json').write_text(json.dumps(inventories,indent=2)+'\n')
usable=frame[frame.map_usable]
speed=usable.map_speed_mps.values
throttle=usable.throttle_percent.values
query=np.array([.5,1.0,1.5,1.75,2.0,2.5,3.0,3.4,3.5])
lookup=pd.DataFrame(dict(target_mps=query,estimated_final_throttle_percent=np.interp(query,speed,throttle)))
lookup.to_csv(OUT/'feedforward_examples.csv',index=False)
model=dict(review_required=True,applied_to_controller=False,
    input_units='target speed m/s',output_units='final Arduino throttle percentage points',
    interpolation='piecewise linear inside measured coverage',extrapolation_allowed=False,
    coverage_mps=[float(speed[0]),float(speed[-1])],zero_speed_command_percent=0,
    below_coverage='Not characterized; do not linearly interpolate from standstill as a validated calibration.',
    measured_points=[dict(speed_mps=float(v),throttle_percent=float(u)) for v,u in zip(speed,throttle)],
    high_throttle_observation=dict(throttle_percent=80,last2_speed_mps=float(frame.iloc[-1].last2_mean_mps),
        used_in_map=False,reason='Only about 2.5 seconds at terminal plateau; final 5-second window includes acceleration.'),
    limitations=['One hold per percentage, one route/direction; no repeatability or grade/load/SOC validation.',
        'A steady-speed map is not an acceleration or brake model.',
        'Bypass/invert both existing PC tanh mappings before using final-percent values.',
        'Stop and obstacle braking must override feedforward as well as feedback.'])
(OUT/'feedforward_candidate.yaml').write_text(yaml.safe_dump(model,sort_keys=False))

plt.rcParams.update({'font.size':10,'axes.grid':True,'grid.alpha':.25})
colors=plt.cm.viridis(np.linspace(.08,.92,len(traces)))
fig, axes=plt.subplots(2,1,figsize=(12,8),sharex=True,gridspec_kw={'height_ratios':[2,1]})
for c,tr in zip(colors,traces):
    axes[0].plot(tr['held'].t,tr['held'].speed,color=c,label=f"{tr['q']:.0f}%")
    commands=tr['commands'][(tr['commands'].t>=tr['step'])&(tr['commands'].t<tr['step']+tr['end'])]
    axes[1].step(commands.t-tr['step'],commands.command,where='post',color=c)
axes[0].legend(ncol=7);axes[0].set_ylabel('Odometry speed (m/s)')
axes[1].set_ylabel('Final throttle (%)');axes[1].set_xlabel('Seconds since final positive command')
axes[0].set_title('Seven fixed-throttle holds: ramp followed by speed plateau')
fig.tight_layout();fig.savefig(OUT/'throttle_response.png',dpi=170)
figures=[fig]

fig,axes=plt.subplots(1,2,figsize=(12,5))
axes[0].errorbar(usable.throttle_percent,usable.last5_mean_mps,yerr=usable.last5_std_mps,
    marker='o',capsize=4,label='Final 5 s mean ± within-hold std')
high=frame.iloc[-1]
axes[0].errorbar([80],[high.last2_mean_mps],yerr=[high.last2_std_mps],fmt='s',
    color='tab:orange',capsize=4,label='80%: final 2 s only (tentative)')
axes[0].set_xlabel('Final Arduino throttle (%)');axes[0].set_ylabel('Speed (m/s)')
axes[0].legend(fontsize=8);axes[0].set_title('Measured curve is nonlinear')
axes[1].plot(speed,throttle,'o-',label='Inverse measured curve')
axes[1].scatter(lookup.target_mps,lookup.estimated_final_throttle_percent,marker='x',color='tab:red',label='Example cruise targets')
for _,r in lookup[lookup.target_mps.isin([1.75,2.0,3.4,3.5])].iterrows():
    axes[1].annotate(f'{r.target_mps:g} m/s: {r.estimated_final_throttle_percent:.1f}%',
        (r.target_mps,r.estimated_final_throttle_percent),xytext=(-80,8),textcoords='offset points',fontsize=8)
axes[1].set_xlabel('Desired cruise speed (m/s)');axes[1].set_ylabel('Base throttle (%)')
axes[1].legend(fontsize=8);fig.tight_layout();fig.savefig(OUT/'throttle_map.png',dpi=170)
figures.append(fig)

fig,axes=plt.subplots(3,2,figsize=(13,10),sharex=False)
for ax,tr in zip(axes.flat,traces[1:]):
    step=tr['step']; o=tr['odom']; c=tr['can'];f=tr['fast']
    ax.plot(o.t-step,o.speed,label='/odom')
    ax.step(c.t-step,c.value,where='post',label='CAN',alpha=.7)
    if not f.empty:
        ax.plot(f.t-step,f.pose_speed_05s,label='LiDAR pose / 0.5 s',alpha=.7)
    ax.axvline(tr['end'],color='gray',ls='--',label='RB released')
    ax.set_xlim(0,min(22,tr['end']+5));ax.set_title(f"{tr['q']:.0f}% throttle")
    ax.set_ylabel('Speed (m/s)');ax.set_xlabel('Seconds since final command')
axes[0,0].legend(fontsize=8);fig.tight_layout();fig.savefig(OUT/'feedback_crosscheck.png',dpi=150)
figures.append(fig)

fig,axes=plt.subplots(2,1,figsize=(12,7),sharex=True)
for tr in traces:
    command=tr['commands']; o=tr['odom']; step=tr['step']+tr['end']
    q=tr['q'];label=f'{q:.0f}% hold'
    axes[0].plot(o.t-step,o.speed,label=label)
    axes[1].step(command.t-step,command.command,where='post',label=label)
axes[0].set_xlim(-1,8);axes[0].legend(ncol=4);axes[0].set_ylabel('Speed (m/s)')
axes[0].set_title('Release response: 30–80% holds are followed by manual brake commands')
axes[1].set_ylabel('Final throttle / brake (%)');axes[1].set_xlabel('Seconds since RB release')
fig.tight_layout();fig.savefig(OUT/'release_and_braking.png',dpi=150)
figures.append(fig)
with PdfPages(OUT/'throttle_charts.pdf') as pdf:
    for fig in figures:pdf.savefig(fig);plt.close(fig)
print(frame[['throttle_percent','hold_s','last5_mean_mps','last5_std_mps','last5_slope_mps2',
    'last2_mean_mps','last2_slope_mps2','moving_005mps_delay_s','t90_s','midrange_accel_mps2',
    'can_last5_mean_mps','pose_05s_last5_mean_mps','travel_during_hold_m','release_to_brake_s','coast_slope_mps2']].to_string(index=False))
print('\nEXAMPLE CRUISE BASE THROTTLES\n',lookup.to_string(index=False))
print('\nDATA QUALITY\n',pd.DataFrame(quality).to_string(index=False))
