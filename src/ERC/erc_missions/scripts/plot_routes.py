#!/usr/bin/env python3
"""Offline ERC route PDF and acceptance metrics. Run against a completed rosbag."""
import argparse,json,math
from pathlib import Path
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from erc_geometry import load_boundary,path,distance_to_edges

def stamp(header,fallback):
    t=header.stamp.sec+header.stamp.nanosec/1e9
    return t if t>0 else fallback

def read_bag(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    meta=yaml.safe_load((Path(bag)/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id=meta['storage_identifier']),
                rosbag2_py.ConverterOptions('cdr','cdr'))
    types={x.name:get_message(x.type) for x in reader.get_all_topics_and_types()
           if x.name in ['/plan','/odometry/filtered','/ground_truth/odom','/erc/mission_events']}
    plans=[];est=[];truth=[];events=[]
    while reader.has_next():
        topic,data,ns=reader.read_next()
        if topic not in types:continue
        msg=deserialize_message(data,types[topic]);t=ns/1e9
        if topic=='/erc/mission_events':events.append(json.loads(msg.data))
        elif topic=='/plan':
            if msg.header.frame_id!='map':raise ValueError(f'Plan is not map frame: {msg.header.frame_id}')
            if msg.poses:plans.append((stamp(msg.header,t),np.array([[p.pose.position.x,p.pose.position.y] for p in msg.poses])))
        else:
            if topic=='/odometry/filtered' and msg.header.frame_id!='map':raise ValueError('Estimated odom must use map frame')
            # Existing Gazebo bridge publishes actual world coordinates even if
            # its frame_id is model-scoped. Verify with the spawn check first.
            p=msg.pose.pose.position; row=[stamp(msg.header,t),p.x,p.y]
            (est if topic=='/odometry/filtered' else truth).append(row)
    return plans,np.array(est).reshape(-1,3),np.array(truth).reshape(-1,3),events

def length(p):return float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum()) if len(p)>1 else 0.
def interval(data,t0,t1):
    if not len(data):return np.empty((0,2))
    data=data[np.argsort(data[:,0])]
    return data[(data[:,0]>=t0)&(data[:,0]<=t1),1:]
def at(data,t):
    if not len(data):return None
    data=data[np.argsort(data[:,0])]
    if t<data[0,0] or t>data[-1,0]:return None
    idx=np.searchsorted(data[:,0],t)
    if 0<idx<len(data) and data[idx,0]-data[idx-1,0]>2.:return None
    return np.array([np.interp(t,data[:,0],data[:,i]) for i in (1,2)])
def directed_gap(a,b):
    if not len(a) or not len(b):return float('nan')
    if len(b)==1:return float(np.linalg.norm(a-b[0],axis=1).max())
    v=b[1:]-b[:-1]; den=np.maximum(np.sum(v*v,axis=1),1e-12); result=0.
    for chunk in np.array_split(a,max(1,math.ceil(len(a)/128))):
        d=chunk[:,None,:]-b[None,:-1,:]
        u=np.clip(np.sum(d*v,axis=2)/den,0,1)
        result=max(result,float(np.linalg.norm(d-u[:,:,None]*v,axis=2).min(1).max()))
    return result

def metrics(plans,est,truth,events,main,waypoints,safe=None):
    start_event=next((x for x in events if x['event']=='mission_start'),None)
    end_event=next((x for x in reversed(events) if x['event']=='mission_end'),None)
    if start_event is None:raise ValueError('Bag lacks mission_start; record /erc/mission_events from launch')
    t0=start_event['t'];t1=end_event['t'] if end_event else max([t0]+[r[0] for r in est])
    start_local=next((x for x in events if x['event']=='localized_start'),None)
    st=start_local['xy'] if start_local else None
    if start_local:t0=start_local.get('started_at',t0)
    starts=[x for x in events if x['event']=='leg_start'];ends={x['seq']:x for x in events if x['event']=='leg_end'}
    route=[]
    for s in starts:
        end=ends.get(s['seq']); a,b=s['t'],end['t'] if end else t1
        # Reject a stale or unrelated goal's plan; keep first per attempt.
        choices=[(t,p) for t,p in plans if a<=t<=b and len(p) and np.linalg.norm(p[-1]-s['target'])<=.35]
        first=min(choices,key=lambda x:x[0])[1] if choices else np.empty((0,2))
        driven=interval(est,a,b)
        E=at(est,a);F=at(est,b)
        if E is not None:driven=np.vstack([E,driven])
        if F is not None:driven=np.vstack([driven,F])
        gap=max(directed_gap(first,driven),directed_gap(driven,first)) if len(first) and len(driven) else float('nan')
        route.append(dict(start=s,end=end,plan=first,driven=driven,gap=gap,length=length(first),driven_length=length(driven)))
    rows=[]
    goals=list(waypoints)+([dict(name='START',x=st[0],y=st[1])] if st else [])
    for i,w in enumerate(goals):
        legs=[r for r in route if r['start']['leg_index']==i]
        success=next((r for r in reversed(legs) if not r['start']['recovery'] and r['end'] and r['end']['status']=='succeeded'),None)
        arrival=success['end']['t'] if success else None
        requested=np.array([w['x'],w['y']])
        # Arrival is evaluated against the target actually sent to Nav2.
        # Keep requested-goal accuracy separately, especially for Task 2.
        target=np.array(success['start']['target']) if success else requested
        e=at(est,arrival) if arrival is not None else None;g=at(truth,arrival) if arrival is not None else None
        clamp_attempts=[]
        for r in legs:
            a=r['start'];end=r['end']
            if a['recovery'] or np.linalg.norm(np.array(a['target'])-a['requested'])<=1e-5:continue
            gt_end=at(truth,end['t']) if end else None
            clamp_attempts.append(dict(attempt=a['attempt'],requested=a['requested'],target=a['target'],
               status=end['status'] if end else 'incomplete',
               true_end_error_m=float(np.linalg.norm(gt_end-a['target'])) if gt_end is not None else None))
        rows.append(dict(name=w['name'],arrival=arrival-t0 if arrival is not None else None,
                         requested=requested.tolist(),target=target.tolist(),clamp_attempts=clamp_attempts,
                         error_est=float(np.linalg.norm(e-target)) if e is not None else None,
                         error_true=float(np.linalg.norm(g-target)) if g is not None else None,
                         error_true_requested=float(np.linalg.norm(g-requested)) if g is not None else None,
                         plan_len=sum(r['length'] for r in legs) if legs and all(len(r['plan']) for r in legs) else None,
                         driven_len=sum(r['driven_length'] for r in legs) if legs and all(len(r['driven']) for r in legs) else None,
                         max_gap=max([r['gap'] for r in legs if np.isfinite(r['gap'])],default=None)))
    E=est[(est[:,0]>=t0)&(est[:,0]<=t1)] if len(est) else est
    G=truth[np.argsort(truth[:,0])] if len(truth) else truth
    errors=[]
    if len(E) and len(G):
        common=E[(E[:,0]>=G[0,0])&(E[:,0]<=G[-1,0])]
        gt=np.c_[np.interp(common[:,0],G[:,0],G[:,1]),np.interp(common[:,0],G[:,0],G[:,2])]
        errors=np.linalg.norm(common[:,1:]-gt,axis=1)
    gt_run=interval(G,t0,t1)
    outside=int((~path(main).contains_points(gt_run,radius=1e-8)).sum()) if len(gt_run) else None
    true_start=at(truth,t0)
    summary=dict(initial_position_error_m=float(np.linalg.norm(np.array(st)-true_start)) if st is not None and true_start is not None else None,
                 duration_s=t1-t0,status=end_event['status'] if end_event else 'incomplete',
                 localization_rms_m=float(np.sqrt(np.mean(np.square(errors)))) if len(errors) else None,
                 truth_coverage_s=float(min(t1,G[-1,0])-max(t0,G[0,0])) if len(G) else 0.0,
                 truth_samples=len(gt_run),outside_main_samples=outside,
                 waypoints_within_0_5m=sum(r['error_true'] is not None and r['error_true']<=.5 for r in rows if r['name']!='START'),
                 return_within_0_5m=bool(rows and rows[-1]['name']=='START' and rows[-1]['error_true_requested'] is not None and rows[-1]['error_true_requested']<=.5))
    # Original task waypoint metric remains strict, even if a goal was moved.
    summary['waypoints_within_0_5m']=sum(r['error_true_requested'] is not None and r['error_true_requested']<=.5 for r in rows if r['name']!='START')
    summary['actual_targets_within_0_5m']=sum(r['error_true'] is not None and r['error_true']<=.5 for r in rows if r['name']!='START')
    summary['clamped_goals']=[dict(name=r['name'],attempts=r['clamp_attempts']) for r in rows if r['clamp_attempts']]
    summary['truth_samples_full_bag']=len(G)
    summary['outside_main_samples_full_bag']=int((~path(main).contains_points(G[:,1:],radius=1e-8)).sum()) if len(G) else None
    if safe is not None:
        summary['outside_safety_samples_full_bag']=int((~path(safe).contains_points(G[:,1:],radius=1e-8)).sum()) if len(G) else None
        first_points=[r['plan'] for r in route if len(r['plan'])]
        if first_points:
            pp=np.vstack(first_points);bad=pp[~path(safe).contains_points(pp,radius=1e-8)]
            summary['first_plan_points_outside_safety']=len(bad)
            summary['first_plan_max_safety_excursion_m']=max((distance_to_edges(safe,q)[0] for q in bad),default=0.)
        else:
            summary['first_plan_points_outside_safety']=None
            summary['first_plan_max_safety_excursion_m']=None
    return rows,route,summary,st,t0,t1

def render(filename,plans,est,truth,events,boundary,landmark_file,waypoint_file,fixture=False):
    main,safe=load_boundary(boundary);landmarks=json.loads(Path(landmark_file).read_text())['landmarks'];wps=yaml.safe_load(Path(waypoint_file).read_text())['waypoints']
    rows,route,summary,st,t0,t1=metrics(plans,est,truth,events,main,wps,safe)
    fig=plt.figure(figsize=(11.7,16.5),layout='constrained')
    gs=fig.add_gridspec(3,1,height_ratios=[8,2,1.4])
    ax=fig.add_subplot(gs[0]); table=fig.add_subplot(gs[1]);notes=fig.add_subplot(gs[2])
    ax.set_title('ERC Navigation Traverse — '+('SYNTHETIC TEST FIXTURE (not a simulation run)' if fixture else 'planned vs. traversed route'),fontsize=15,pad=16)
    for ring,color,label in ((main,'#252c36','Main boundary'),(safe,'#cc9717','Safety boundary')):
        q=np.vstack([ring,ring[0]]);ax.plot(*q.T,color=color,lw=1.5,label=label)
    first_label=True
    for r in route:
        p=r['plan']
        if len(p):
            ax.plot(*p.T,color='#4167b2',lw=1.6,alpha=.85,label='First plan / leg attempt' if first_label else None)
            first_label=False
    e=interval(est,t0,t1);g=interval(truth,t0,t1)
    if len(e):ax.plot(*e.T,color='#0b9867',lw=1.5,label='Estimated route')
    if len(g):ax.plot(*g.T,color='#d24c40',ls=':',lw=1.7,label='Ground truth (check only)')
    ax.scatter([p['position'][0] for p in landmarks],[p['position'][1] for p in landmarks],c='#6452a0',marker='^',s=32,label='ArUco poles')
    for p in landmarks:ax.annotate(str(p['id']),p['position'][:2],xytext=(3,2),textcoords='offset points',fontsize=8)
    for w in wps:
        ax.scatter(w['x'],w['y'],c='#15263c',s=55,zorder=12);ax.annotate(w['name'],(w['x'],w['y']),xytext=(5,4),textcoords='offset points',weight='bold')
    clamp_label=True
    drawn=set()
    for r in rows:
        for a in r['clamp_attempts']:
            key=tuple(a['target'])
            if key in drawn:continue
            drawn.add(key)
            ax.scatter(*a['target'],c='#bb4e17',marker='X',s=70,zorder=13,label='Clamped target' if clamp_label else None)
            ax.plot([a['target'][0],a['requested'][0]],[a['target'][1],a['requested'][1]],color='#bb4e17',ls='--',lw=.8)
            clamp_label=False
    if st:ax.scatter(*st,marker='*',s=120,c='#e89f19',zorder=12,label='Localized start')
    ax.set_aspect('equal');ax.set_xlabel('Map x [m]');ax.set_ylabel('Map y [m]');ax.grid(alpha=.18);ax.legend(loc='upper left',fontsize=9)
    def fmt(x):return '—' if x is None else f'{x:.2f}'
    table.axis('off');table.set_title('Waypoint metrics (errors to actual target; time from mission start)',loc='left',fontsize=13)
    columns=['Goal','Arrival [s]','True error [m]','Est. error [m]','Planned [m]','Driven [m]','Max gap [m]']
    vals=[[r['name'],fmt(r['arrival']),fmt(r['error_true']),fmt(r['error_est']),fmt(r['plan_len']),fmt(r['driven_len']),fmt(r['max_gap'])] for r in rows]
    tab=table.table(cellText=vals,colLabels=columns,cellLoc='center',loc='center');tab.auto_set_font_size(False);tab.set_fontsize(10);tab.scale(1,1.65)
    for (i,j),c in tab.get_celld().items():
        if i==0:c.set_facecolor('#15334b');c.set_text_props(color='white',weight='bold')
        elif i%2:c.set_facecolor('#eff4f5')
    notes.axis('off'); notes.text(0,.92,f"Status: {summary['status']}   |   Duration: {summary['duration_s']:.1f} s   |   RMS: {fmt(summary['localization_rms_m'])} m\n"
        f"Waypoints within 0.5 m: {summary['waypoints_within_0_5m']}/{len(wps)}   |   Return within 0.5 m: {summary['return_within_0_5m']}\n"
        f"True samples outside main boundary: {summary['outside_main_samples']} / {summary['truth_samples']}\n"
        f"Initial localization error: {fmt(summary['initial_position_error_m'])} m\n"
        "Lengths sum first plans and estimated driven paths for all attempts, including recovery.\n"
        "Max gap = symmetric maximum point-to-polyline distance; dash = missing data.\n"
        + ("Clamps: orange crosses = actual targets; requested-goal count remains strict." if summary['clamped_goals'] else ""),va='top',fontsize=11,linespacing=1.4)
    fig.savefig(filename);plt.close(fig)
    return summary

def main():
    p=argparse.ArgumentParser();p.add_argument('bag',type=Path);p.add_argument('--output',type=Path);p.add_argument('--config-dir',type=Path);p.add_argument('--waypoints-file',type=Path)
    a=p.parse_args()
    if a.config_dir is None:
        root=Path(__file__).resolve().parent.parent/'config'
        if not root.exists():
            from ament_index_python.packages import get_package_share_directory
            root=Path(get_package_share_directory('erc_missions'))/'config'
    else:root=a.config_dir
    out=a.output or a.bag.with_name(a.bag.name+'_routes.pdf')
    summary=render(out,*read_bag(a.bag),root/'erc_yard_boundary.json',root/'aruco_landmarks.json',a.waypoints_file or root/'waypoints.yaml')
    out.with_suffix('.json').write_text(json.dumps(summary,indent=2)+'\n');print(out);print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
