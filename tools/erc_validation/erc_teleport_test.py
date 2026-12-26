#!/usr/bin/env python3
"""Simulation-only ERC teleport experiment; never feeds truth to navigation.

preview: find suitable perturbation opportunities in a previous recording.
inject: watch the chosen active mission leg and request ONE Gazebo pose change.
verify: read an existing bag and injection record, preserving raw evidence.
"""
import argparse
import json
import math
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
import numpy as np

def load_geometry(workspace):
    pkg=workspace/"src/ERC/erc_missions"
    sys.path.insert(0,str(pkg/"scripts"))
    from erc_geometry import load_boundary,contains,distance_to_edges,path
    main,safe=load_boundary(pkg/"config/erc_yard_boundary.json")
    landmarks=np.asarray([v["position"][:2] for v in json.loads(
        (pkg/"config/aruco_landmarks.json").read_text())["landmarks"]],float)
    return pkg,main,safe,landmarks,contains,distance_to_edges,path

def choose_target(xy, geo, max_shift, band_depth, max_marker_distance):
    _,main,safe,landmarks,contains,distance,_=geo
    xy=np.asarray(xy,float)
    if not np.isfinite(xy).all() or not contains(safe,xy):
        return None
    d,edge=distance(safe,xy)
    if d<.015 or d+band_depth>max_shift:
        return None
    # Continue across the nearest boundary from the inside point.
    target=edge+(edge-xy)/d*band_depth
    if contains(safe,target) or not contains(main,target):
        return None
    clearance=distance(main,target)[0]
    # Circumscribed footprint radius is approx. 0.683 m.
    if clearance<.70:
        return None
    marker_distance=float(np.linalg.norm(landmarks-target,axis=1).min())
    if marker_distance>max_marker_distance:
        return None
    return dict(target_xy=target.tolist(),before_xy=xy.tolist(),
                shift_m=float(np.linalg.norm(target-xy)),main_clearance_m=clearance,
                depth_into_band_m=distance(safe,target)[0],
                nearest_marker_distance_m=marker_distance)

def preview(args,geo):
    from plot_routes import read_bag
    _,_,truth,events=read_bag(args.bag)
    ends={e["seq"]:e for e in events if e["event"]=="leg_end"}
    candidates=[]
    for e in events:
        if e["event"]!="leg_start" or e.get("name")!=args.leg or e.get("recovery"):
            continue
        end=ends.get(e["seq"])
        if not end: continue
        xy=truth[(truth[:,0]>=e["t"]+2)&(truth[:,0]<=end["t"])]
        for row in xy[::10]:
            q=choose_target(row[1:],geo,args.max_shift,args.band_depth,args.max_marker_distance)
            if q:
                candidates.append(dict(t=float(row[0]),**q))
    if not candidates:
        print("NO eligible near-boundary points in the old bag for",args.leg,
              "; do not start this experiment yet.")
        return 2
    candidates.sort(key=lambda q:(q["shift_m"],q["nearest_marker_distance_m"]))
    print("Eligible samples:",len(candidates))
    print("Example low-displacement candidate:",json.dumps(candidates[0],indent=2))
    print("Preview is only a feasibility check; live injection is selected from current truth.")
    return 0

def write_state(path,data,create=False):
    if create:
        with path.open("x") as f: json.dump(data,f,indent=2,allow_nan=False);f.write("\n")
    else:
        temp=path.with_suffix(path.suffix+".tmp")
        temp.write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")
        temp.replace(path)

def inject(args,geo):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    if shutil.which("gz") is None:
        raise SystemExit("gz executable missing: source the ROS/Gazebo environment first")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    initial=dict(status="waiting",leg=args.leg,world=args.world,entity=args.entity)
    write_state(args.output,initial,create=True)
    class Probe(Node):
        def __init__(self):
            super().__init__("erc_teleport_test_only")
            self.active=None
            self.finished=False
            self.attempted=False
            self.last_t=-1e9
            self.last_notice=0.0
            self.state=initial
            latched=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(String,"/erc/mission_events",self.event,latched)
            self.create_subscription(Odometry,"/ground_truth/odom",self.truth,qos_profile_sensor_data)
        def event(self,msg):
            e=json.loads(msg.data)
            if e["event"]=="leg_start":
                self.active=e
                print("Active leg:",e.get("name"),"seq",e.get("seq"),flush=True)
            elif e["event"]=="leg_end":
                if self.active and self.active.get("seq")==e.get("seq"):
                    self.active=None
            elif e["event"]=="mission_end":
                if not self.attempted:
                    self.state=dict(status="no_injection",reason="mission ended before eligible position",mission_end=e)
                    write_state(args.output,self.state)
                    self.finished=True
        def truth(self,msg):
            if self.finished or self.attempted:
                return
            if not self.active or self.active.get("name")!=args.leg or self.active.get("recovery"):
                return
            t=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            if t<self.active["t"]+2 or t-self.last_t<.2:
                return
            self.last_t=t
            p=msg.pose.pose.position
            o=msg.pose.pose.orientation
            candidate=choose_target([p.x,p.y],geo,args.max_shift,args.band_depth,args.max_marker_distance)
            if candidate is None:
                if time.monotonic()-self.last_notice>20:
                    print("Waiting for safe perturbation opportunity at",round(p.x,3),round(p.y,3),flush=True)
                    self.last_notice=time.monotonic()
                return
            # One test-only pose service call. No ROS goals, velocity, TF or
            # ground-truth-derived pose are published into the navigation stack.
            self.attempted=True
            x,y=candidate["target_xy"]
            q=np.array([o.x,o.y,o.z,o.w],float)
            if not np.isfinite(q).all() or np.linalg.norm(q)<.9 or not math.isfinite(p.z):
                self.state=dict(status="invalid_pose",**candidate)
                write_state(args.output,self.state);self.finished=True;return
            q=q/np.linalg.norm(q)
            req=(f'name: "{args.entity}" position {{x: {x:.9f} y: {y:.9f} z: {p.z:.9f}}} '
                 f'orientation {{x: {q[0]:.9f} y: {q[1]:.9f} z: {q[2]:.9f} w: {q[3]:.9f}}}')
            cmd=["gz","service","-s",f"/world/{args.world}/set_pose",
                 "--reqtype","gz.msgs.Pose","--reptype","gz.msgs.Boolean",
                 "--timeout","3000","--req",req]
            self.state=dict(status="requested",t=t,leg=self.active["name"],
                leg_index=self.active["leg_index"],leg_seq=self.active["seq"],
                entity=args.entity,world=args.world,z=p.z,orientation_xyzw=q.tolist(),
                command=cmd,**candidate)
            write_state(args.output,self.state)
            try:
                proc=subprocess.run(cmd,capture_output=True,text=True,timeout=10)
                ok=proc.returncode==0 and bool(re.search(r"\bdata\s*:\s*true\b",proc.stdout,re.I))
                self.state.update(status="service_accepted" if ok else "service_not_confirmed",
                                  returncode=proc.returncode,stdout=proc.stdout,stderr=proc.stderr)
            except subprocess.TimeoutExpired:
                self.state.update(status="service_timeout",reason="Do not auto-retry an uncertain injection.")
            write_state(args.output,self.state)
            print(json.dumps(self.state,indent=2),flush=True)
            print("Injection probe finished. Leave the autonomous mission running.",flush=True)
            self.finished=True
    rclpy.init(args=[])
    n=Probe()
    try:
        deadline=time.monotonic()+args.max_wall_minutes*60
        while rclpy.ok() and not n.finished and time.monotonic()<deadline:
            rclpy.spin_once(n,timeout_sec=.5)
        if not n.finished and not n.attempted:
            write_state(args.output,dict(status="no_injection",reason="probe timed out or shut down"))
    except KeyboardInterrupt:
        if not n.attempted:
            write_state(args.output,dict(status="no_injection",reason="probe stopped by user"))
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
    return 0 if n.state.get("status")=="service_accepted" else 2

def verify(args,geo):
    from plot_routes import read_bag,at
    _,main,safe,_,_,_,path=geo
    inject_record=json.loads(args.injection.read_text())
    _,_,truth,events=read_bag(args.bag)
    truth=truth[truth[:,0].argsort()]
    if inject_record.get("status")!="service_accepted":
        raise SystemExit("No confirmed test injection; inspect injection record. Recovery is unverified.")
    t0=float(inject_record["t"])
    all_inside=path(main).contains_points(truth[:,1:],radius=1e-8)
    safe_inside=path(safe).contains_points(truth[:,1:],radius=1e-8)
    band=(all_inside & ~safe_inside)
    # Require an actual post-service visit to the band, not just a request.
    candidates=np.flatnonzero(band&(truth[:,0]>=t0)&(truth[:,0]<=t0+8))
    entry=float(truth[candidates[0],0]) if len(candidates) else None
    target_observed_m=(float(np.min(np.linalg.norm(truth[candidates,1:]-
        np.array(inject_record["target_xy"]),axis=1))) if len(candidates) else None)
    recovery_starts=[e for e in events if e["event"]=="leg_start" and e.get("recovery")
                     and e["t"]>=t0 and (entry is None or e["t"]<=entry+120)
                     and e.get("leg_index")==inject_record["leg_index"]]
    recovery_seq={e["seq"] for e in recovery_starts}
    recovery_ends=[e for e in events if e["event"]=="leg_end" and e["seq"] in recovery_seq]
    first_recovery=min((e["t"] for e in recovery_starts),default=None)
    reentry=None
    if entry is not None and first_recovery is not None:
        # Confirm the center stays inside continuously for at least two sim seconds
        # after an explicit recovery begins, without a recording gap >0.2 s.
        for i in np.flatnonzero(safe_inside & (truth[:,0]>=max(entry,first_recovery))&
                               (truth[:,0]<=entry+120)):
            j=np.searchsorted(truth[:,0],truth[i,0]+2,side="left")
            if j<len(truth) and np.all(safe_inside[i:j+1]) and np.max(np.diff(truth[i:j+1,0]))<=.2:
                reentry=float(truth[i,0]);break
    later=[e for e in events if e["event"]=="leg_start" and not e.get("recovery")
           and e.get("name")==inject_record["leg"] and e.get("leg_index")==inject_record["leg_index"]
           and first_recovery is not None and e["t"]>first_recovery]
    resumed_seqs={e["seq"] for e in later}
    success=[e for e in events if e["event"]=="leg_end" and e["seq"] in resumed_seqs
             and e.get("status")=="succeeded"]
    last=success[-1] if success else None
    p=at(truth,last["t"]) if last else None
    final_error=float(np.linalg.norm(p-last["requested"])) if p is not None else None
    end=next((e for e in reversed(events) if e["event"]=="mission_end"),None)
    # Ensure observation stayed near the requested perturbation, the main
    # boundary remained intact, and autonomous recovery resumed its own goal.
    passed=bool(entry is not None and target_observed_m is not None and target_observed_m<=.15
                and first_recovery is not None and reentry is not None
                and later and last and final_error is not None and final_error<=.5
                and not np.any(~all_inside) and end
                and end["status"] in ("completed","completed_with_skips"))
    result=dict(teleport_recovery_pass=passed,injection_record=inject_record,
        band_entry_s=entry,minimum_observed_distance_to_injected_target_m=target_observed_m,
        recovery_start_s=first_recovery,stable_safety_reentry_s=reentry,
        recovery_ends=[dict(seq=e["seq"],t=e["t"],status=e["status"]) for e in recovery_ends],
        resumed_original_leg=bool(later),resumed_leg_success=bool(last),
        resumed_goal_true_end_error_m=final_error,outside_main_samples=int((~all_inside).sum()),
        mission_end=end,notes="Test only; ground truth was not fed to navigation. Intentional band excursion is not a normal notch-test violation.")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    write_state(args.output,result,create=True)
    print(json.dumps(result,indent=2))
    return 0 if passed else 2

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workspace",type=Path,default=Path.home()/"erc_rover_ws")
    sub=p.add_subparsers(dest="mode",required=True)
    def candidate_args(q):
        q.add_argument("--leg",default="NOTCH_B")
        q.add_argument("--max-shift",type=float,default=.70)
        q.add_argument("--band-depth",type=float,default=.08)
        q.add_argument("--max-marker-distance",type=float,default=8.)
    q=sub.add_parser("preview");q.add_argument("--bag",type=Path,required=True);candidate_args(q)
    q=sub.add_parser("inject");q.add_argument("--output",type=Path,required=True)
    q.add_argument("--world",default="erc_yard");q.add_argument("--entity",default="my_robot")
    q.add_argument("--max-wall-minutes",type=float,default=80.);candidate_args(q)
    q=sub.add_parser("verify");q.add_argument("--bag",type=Path,required=True)
    q.add_argument("--injection",type=Path,required=True);q.add_argument("--output",type=Path,required=True)
    a=p.parse_args();workspace=a.workspace.expanduser().resolve()
    if a.mode!="verify":
        if not 0<a.band_depth<=.10 or not a.band_depth<a.max_shift<=1.0 or not 0<a.max_marker_distance<=15:
            p.error("Unsafe or invalid test perturbation bounds")
    if a.mode=="inject" and not all(re.fullmatch(r"[A-Za-z0-9_-]+",v) for v in (a.world,a.entity)):
        p.error("Invalid entity/world name")
    geo=load_geometry(workspace)
    return {"preview":preview,"inject":inject,"verify":verify}[a.mode](a,geo)
if __name__=="__main__":
    raise SystemExit(main())
