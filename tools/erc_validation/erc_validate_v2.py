#!/usr/bin/env python3
"""Unattended ERC navigation validation, ROS 2 Jazzy / WSL Linux.

Run from a sourced ERC workspace, with no unrelated ROS/Gazebo sessions.
No navigation parameters, source files, or existing evidence are modified.
"""
import argparse
import csv
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import random
import shutil
import signal
import sqlite3
import subprocess
import sys
import time
from datetime import datetime

def write_json(path, data):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    tmp.replace(path)

def say(root, msg):
    line = f"{datetime.now().isoformat(timespec='seconds')}  {msg}"
    print(line, flush=True)
    with (root / "suite.log").open("a") as f:
        f.write(line + "\n")

def file_hash(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def make_manifest(pkg, nav_params=None):
    import yaml
    import numpy as np
    sys.path.insert(0, str(pkg / "scripts"))
    from erc_geometry import load_boundary, contains, distance_to_edges
    cfg = pkg / "config"
    main, safe = load_boundary(cfg / "erc_yard_boundary.json")
    lo, hi = safe.min(axis=0), safe.max(axis=0)
    official = yaml.safe_load((cfg / "waypoints.yaml").read_text())
    notch = yaml.safe_load((cfg / "notch_test.yaml").read_text())
    jobs = []
    def job(id, group, goals, spawn=None, correction=True, seed=None):
        jobs.append(dict(id=id, group=group, config=goals, spawn=spawn or {},
                         marker_correction=correction, seed=seed))
    job("notch", "notch", notch)
    # Ten reproducible one-goal trials, sampled from the whole safe polygon.
    # Do not resample because of a failed run or a difficult obstacle.
    for seed in range(1, 11):
        rng = random.Random(seed)
        for _ in range(100000):
            q = np.array([rng.uniform(lo[i], hi[i]) for i in (0, 1)])
            if np.linalg.norm(q) >= 3 and contains(safe, q) and distance_to_edges(safe,q)[0] >= .35:
                break
        else:
            raise RuntimeError("Cannot sample a random goal")
        yaw = rng.uniform(-math.pi, math.pi)
        goals = dict(frame_id="map", waypoints=[dict(name=f"RANDOM_{seed:02d}",
          x=float(q[0]), y=float(q[1]), qz=math.sin(yaw/2), qw=math.cos(yaw/2))],
          leg_timeout_sec=150.0, retries=1, mission_timeout_sec=1200.0)
        job(f"random_{seed:02d}", "random", goals, seed=seed)
    # Suggested start poses from README_NAVIGATION.md. Z estimates are
    # provisional; actual spawn/contact/localization must be checked in bags.
    poses = [(0,0,.007,0), (9,0,-.063,1), (10,10,.227,-1),
             (7,24,.547,2), (-3,15,.687,-2)]
    for i, pose in enumerate(poses, 1):
        if not contains(safe, pose[:2]):
            raise RuntimeError(f"README spawn {i} is outside the safety polygon")
        job(f"traverse_{i:02d}", "traverse", official,
            {} if i == 1 else dict(zip(("x","y","z","yaw"), pose)))
    job("correction_off", "comparison", official, correction=False)
    hashes = {str(p.relative_to(pkg)): file_hash(p) for p in
              [cfg / "erc_yard_boundary.json", cfg / "waypoints.yaml",
               cfg / "notch_test.yaml", cfg / "aruco_landmarks.json",
               cfg / "nav2_erc.yaml", cfg / "erc_keepout.yaml",
               pkg / "scripts/erc_geometry.py",
               pkg / "scripts/mission.py", pkg / "scripts/plot_routes.py",
               pkg / "scripts/aruco_localizer.py", pkg / "launch/erc_navigation.launch.py"]}
    nav_params = Path(nav_params or (cfg / "nav2_erc.yaml")).resolve()
    return dict(version=2, files_sha256=hashes, jobs=jobs,
                active_nav_params=dict(path=str(nav_params),sha256=file_hash(nav_params)))

def cleanup(ws, logfile):
    # These repository helpers intentionally stop the entire local rover stack.
    with logfile.open("a") as f:
        subprocess.run(["ros2","daemon","stop"], cwd=ws, stdout=f, stderr=f, timeout=40)
        for name in ("kill_stack.sh", "clean_dds_shm.sh"):
            subprocess.run(["bash",str(ws/"tools"/name)], cwd=ws, stdout=f,
                           stderr=f, timeout=90, check=True)

def end_process(p):
    if p.poll() is not None:
        return
    for sig, seconds in [(signal.SIGINT,45),(signal.SIGTERM,15),(signal.SIGKILL,5)]:
        try:
            os.killpg(p.pid,sig)
        except ProcessLookupError:
            return
        try:
            p.wait(timeout=seconds)
            return
        except subprocess.TimeoutExpired:
            pass

def bag_counts(bag):
    counts = {}
    for db in sorted(bag.glob("*.db3")):
        with sqlite3.connect(db.as_uri()+"?mode=ro", uri=True) as con:
            for name,n in con.execute("SELECT topics.name, count(messages.id) FROM topics LEFT JOIN messages ON topics.id=messages.topic_id GROUP BY topics.name"):
                counts[name] = counts.get(name,0) + n
    return counts

def audit_truth(pkg, bag, spec, metrics):
    """Use the independent audit's separate scan and navigation intervals."""
    sys.path.insert(0,str(pkg/"scripts"))
    from erc_audit import audit
    from plot_routes import read_bag
    from erc_geometry import load_boundary, path
    main,safe=load_boundary(pkg/"config/erc_yard_boundary.json")
    plans,est,truth,events=read_bag(bag)
    a=audit(spec,plans,est,truth,events,path(main),path(safe))
    metrics["audit"]=a
    metrics.update(true_start_xy=a["actual_spawn_xy"],spawn_xy_error_m=a["spawn_error_m"],
        true_return_error_m=a["true_return_error_m"],
        true_return_within_0_5m=bool(a["true_return_error_m"] is not None and a["true_return_error_m"]<=.5),
        maximum_displacement_m=a["max_displacement_m"],
        audit_requested_waypoints_within_0_5m=a["requested_goals_within_0_5m_at_end"],
        audit_nav2_success_count=a["nav2_success_count"],audit_nav_rms_m=a["nav_rms_m"],
        audit_truth_complete=a["truth_coverage"]["complete"],
        audit_estimated_nav_complete=a["estimated_nav_coverage"]["complete"])
    return a

def assess(spec, metrics, counts):
    """Separate the task sheet's physical acceptance from action completion."""
    failures=dict(boundary_pass=False,navigation_pass=False,traverse_pass=False,
                  traverse_nav2_pass=False,notch_pass=False)
    a=(metrics or {}).get("audit")
    if not a or a.get("error"):
        return failures
    topics=all(counts.get(t,0)>0 for t in ("/plan","/odometry/filtered",
        "/ground_truth/odom","/erc/mission_events"))
    boundary=bool(topics and a.get("boundary_evidence_pass"))
    goals=a.get("goals",[])
    attempts=a.get("attempts",[])
    start=[v for v in attempts if v.get("name")=="START" and not v.get("recovery")]
    count=len(spec["config"]["waypoints"])
    actual=a.get("actual_targets_within_0_5m_at_end")
    nav2=bool(boundary and a.get("estimated_nav_coverage",{}).get("complete")
        and a.get("mission_status")=="completed" and len(goals)==count and actual==count
        and a.get("nav2_success_count")==count and start
        and start[-1].get("status")=="succeeded"
        and a.get("true_return_error_m") is not None and a["true_return_error_m"]<=.5)
    physical=bool(boundary and spec["group"]=="traverse" and count==4
                  and a.get("physical_waypoint_criteria_pass"))
    # Check first plan of each attempt, not merely a combined partial plot.
    notch=bool(spec["group"]=="notch" and nav2 and a.get("outside_safety")==0
               and attempts and all(v.get("first_plan") is not None
                   and v["first_plan"]["outside_safety"]==0 for v in attempts)
               and any(v.get("requested")!=v.get("target") and not v.get("recovery")
                   and v.get("status")=="succeeded" for v in attempts))
    return dict(boundary_pass=boundary,navigation_pass=nav2,traverse_pass=physical,
                traverse_nav2_pass=bool(physical and nav2),notch_pass=notch)

def summarize(root, jobs):
    results = []
    for spec in jobs:
        result = root/spec["id"]/"result.json"
        if result.exists():
            results.append(json.loads(result.read_text()))
    randoms=[r for r in results if r["group"]=="random"]
    traverses=[r for r in results if r["group"]=="traverse"]
    by_id={r["id"]:r for r in results}
    on=by_id.get("traverse_01",{}); off=by_id.get("correction_off",{})
    r_on=((on.get("metrics") or {}).get("audit") or {}).get("nav_rms_m")
    r_off=((off.get("metrics") or {}).get("audit") or {}).get("nav_rms_m")
    matched=bool(on.get("navigation_pass") and off.get("navigation_pass"))
    summary=dict(attempted=len(results), planned=len(jobs),
        random_attempted=len(randoms), random_boundary_passes=sum(r.get("boundary_pass",False) for r in randoms),
        random_navigation_passes=sum(r.get("navigation_pass",False) for r in randoms),
        notch_pass=by_id.get("notch",{}).get("notch_pass"),
        traverse_attempted=len(traverses), traverse_passes=sum(r.get("traverse_pass",False) for r in traverses),
        traverse_nav2_passes=sum(r.get("traverse_nav2_pass",False) for r in traverses),
        marker_comparison=dict(matched_completed_routes=matched,on_rms_m=r_on,off_rms_m=r_off,
           rms_ratio=(r_off/r_on if matched and r_on and r_off is not None else None),
           interpretation="Review route coverage and magnitude; no automatic claim of clearly larger error."),
        teleport_recovery="Not tested by this runner", results=results)
    write_json(root/"summary.json",summary)
    keys=["id","group","status","boundary_pass","navigation_pass","traverse_pass","traverse_nav2_pass","notch_pass",
          "duration_s","initial_position_error_m","localization_rms_m","waypoints_within_0_5m",
          "actual_targets_within_0_5m","audit_requested_waypoints_within_0_5m",
          "audit_nav2_success_count","audit_nav_rms_m","audit_truth_complete","audit_estimated_nav_complete",
          "return_within_0_5m","true_return_error_m","true_return_within_0_5m","spawn_xy_error_m","outside_main_samples_full_bag",
          "outside_safety_samples_full_bag","first_plan_points_outside_safety","error"]
    with (root/"summary.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=keys,extrasaction="ignore");w.writeheader()
        for r in results:w.writerow({**(r.get("metrics") or {}),**r})
    return summary

def run_one(ws,pkg,root,spec,minutes,nav_params):
    import yaml
    d=root/spec["id"]
    result=dict(id=spec["id"],group=spec["group"],status="incomplete",metrics=None)
    if d.exists():
        if (d/"result.json").exists():
            say(root,f"Preserving existing result: {spec['id']}")
            return
        result["error"]="Previous attempt interrupted; evidence preserved, no hidden rerun"
        result.update(assess(spec,None,{}));write_json(d/"result.json",result)
        return
    d.mkdir()
    started=time.monotonic(); p=None
    bag=d/"bag"; config=d/"waypoints.yaml"; logfile=d/"launch.log"
    config.write_text(yaml.safe_dump(spec["config"],sort_keys=False))
    cmd=["ros2","launch","erc_missions","erc_navigation.launch.py","rviz:=false","gz_gui:=false",
         "mission_enabled:=true","record:=true",f"bag:={bag}",f"waypoints_file:={config}",
         f"marker_correction:={str(spec['marker_correction']).lower()}",f"nav_params:={nav_params}"]
    cmd += [f"spawn_{k}:={v}" for k,v in spec["spawn"].items()]
    write_json(d/"spec.json", dict(spec, command=cmd))
    say(root,f"START {spec['id']} (waypoints: {[w['name'] for w in spec['config']['waypoints']]})")
    cleanup_ok=False
    try:
        cleanup(ws,d/"cleanup.log")
        with logfile.open("w") as f:
            p=subprocess.Popen(cmd,cwd=ws,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                result["launch_returncode"]=p.wait(timeout=minutes*60)
            except subprocess.TimeoutExpired:
                result["error"]="Wall-clock timeout"
                end_process(p)
        cleanup(ws,d/"cleanup.log")
        cleanup_ok=True
        if not (bag/"metadata.yaml").exists() and list(bag.glob("*.db3")):
            with (d/"report.log").open("a") as f:
                subprocess.run(["ros2","bag","reindex","--storage","sqlite3",str(bag)],
                               cwd=ws,stdout=f,stderr=f,check=True,timeout=180)
        counts=bag_counts(bag);result["topic_counts"]=counts
        with (d/"report.log").open("a") as f:
            subprocess.run([sys.executable,str(pkg/"scripts/plot_routes.py"),str(bag),
                "--waypoints-file",str(config),"--output",str(d/"routes.pdf")],
                cwd=ws,stdout=f,stderr=f,check=True,timeout=900)
        metrics=json.loads((d/"routes.json").read_text())
        audit_truth(pkg,bag,spec,metrics)
        result["metrics"]=metrics
        write_json(d/"validation_metrics.json",metrics)
        result["status"]=metrics["status"]
        result.update(assess(spec,metrics,counts))
    except KeyboardInterrupt:
        result["error"]="Interrupted by operator"
        raise
    except Exception as exc:
        result["error"]=f"{result.get('error','')} {type(exc).__name__}: {exc}".strip()
    finally:
        if p is not None and p.poll() is None:
            end_process(p)
        if not cleanup_ok:
            try:
                cleanup(ws,d/"cleanup.log");cleanup_ok=True
            except Exception as exc:
                result["cleanup_error"]=str(exc)
        if "boundary_pass" not in result:result.update(assess(spec,None,{}))
        result["wall_s"]=round(time.monotonic()-started,1)
        write_json(d/"result.json",result)
        say(root,f"END {spec['id']}: {result['status']}; boundary={result['boundary_pass']}, navigation={result['navigation_pass']}, error={result.get('error','none')}")
    if not cleanup_ok:
        raise RuntimeError("Cleanup failed; suite stopped to prevent contaminated trials")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workspace",type=Path,default=Path.home()/"erc_rover_ws")
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--phase",choices=["all","boundary","traverse"],default="all")
    p.add_argument("--plan-only",action="store_true")
    p.add_argument("--trials", help="Comma-separated exact job IDs; preserve all scheduled jobs in manifest")
    p.add_argument("--nav-params",type=Path,help="Explicit Nav2 YAML, used without editing installed or source configs")
    p.add_argument("--resume",action="store_true")
    p.add_argument("--exclusive",action="store_true",help="Allow local stack shutdown between trials; no unrelated ROS/Gazebo sessions")
    p.add_argument("--wall-timeout-minutes",type=float,default=100)
    a=p.parse_args();ws=a.workspace.expanduser().resolve();root=a.output.expanduser().resolve()
    pkg=ws/"src/ERC/erc_missions"
    if not .1<=a.wall_timeout_minutes<=360:p.error("timeout must be between 0.1 and 360 minutes")
    nav_params=(a.nav_params or pkg/"config/nav2_erc.yaml").expanduser().resolve()
    if not nav_params.is_file():p.error(f"Missing Nav2 params: {nav_params}")
    manifest=make_manifest(pkg,nav_params);jobs=manifest["jobs"]
    chosen=[j for j in jobs if a.phase=="all" or (a.phase=="boundary" and j["group"] in ("notch","random")) or (a.phase=="traverse" and j["group"] in ("traverse","comparison"))]
    if a.trials:
        requested=[v.strip() for v in a.trials.split(",") if v.strip()]
        available={j["id"] for j in chosen}
        if not requested or len(requested)!=len(set(requested)) or not set(requested)<=available:
            p.error(f"Unknown/duplicate/phase-incompatible trial. Available: {sorted(available)}")
        chosen=[j for j in chosen if j["id"] in requested]
    if a.plan_only:
        print(json.dumps(chosen,indent=2));print(f"Planned {len(chosen)} trials. No simulation started.")
        return
    if not a.exclusive:p.error("Use --exclusive only after closing unrelated ROS/Gazebo sessions")
    if not shutil.which("ros2"):p.error("Source the workspace install/setup.bash first")
    installed=ws/"install/erc_missions/lib/erc_missions/mission.py"
    if not installed.is_file() or "nearest_live_costmap_feasible" not in installed.read_text():
        p.error("Adaptive clamp patch not detected in installed mission.py; build/source it first")
    for name in ("kill_stack.sh","clean_dds_shm.sh"):
        if not (ws/"tools"/name).is_file():p.error(f"Missing tools/{name}")
    with (ws/".erc_validation.lock").open("a") as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:p.error("Another validation runner is active")
        if root.exists() and not a.resume:p.error("Output already exists. Use --resume or a new output folder.")
        root.mkdir(parents=True,exist_ok=True)
        mp=root/"manifest.json"
        if mp.exists():
            if json.loads(mp.read_text())!=manifest:p.error("Source/config or manifest changed. Use a new output folder.")
        else:
            if any(root.iterdir()):p.error("Output folder not empty and no manifest exists")
            write_json(mp,manifest)
        say(root,f"Suite phase={a.phase}; {len(chosen)} scheduled trials")
        try:
            for spec in chosen:
                if make_manifest(pkg,nav_params)!=manifest:
                    raise RuntimeError("Source/config changed during validation; stop and use a new output folder")
                run_one(ws,pkg,root,spec,a.wall_timeout_minutes,nav_params)
                s=summarize(root,jobs)
                say(root,f"Progress {s['attempted']}/{len(jobs)} saved; random boundary {s['random_boundary_passes']}/10; traverse physical {s['traverse_passes']}/5; strict Nav2 {s['traverse_nav2_passes']}/5")
        finally:
            summarize(root,jobs)
        say(root,"Selected phase finished. Review summary.json and summary.csv; failed trials have not been discarded.")

if __name__=="__main__":
    main()
