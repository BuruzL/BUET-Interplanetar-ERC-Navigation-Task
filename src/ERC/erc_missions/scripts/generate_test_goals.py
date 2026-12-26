#!/usr/bin/env python3
"""Create deterministic random test goals (some intentionally outside yard)."""
import argparse,math
import numpy as np
import yaml
from erc_geometry import load_boundary,contains
from pathlib import Path
if __name__=='__main__':
    root=Path(__file__).resolve().parent.parent
    p=argparse.ArgumentParser();p.add_argument('--seed',type=int,required=True);p.add_argument('--boundary',default=root/'config/erc_yard_boundary.json')
    p.add_argument('--output',required=True);p.add_argument('--count',type=int,default=4)
    a=p.parse_args();m,s=load_boundary(a.boundary);rng=np.random.default_rng(a.seed)
    lo,hi=m.min(0)-3,m.max(0)+3;goals=[]
    for i in range(a.count):
        want_inside=i%3!=2
        while True:
            q=rng.uniform(lo,hi)
            if contains(s,q)==want_inside:break
        h=rng.uniform(-math.pi,math.pi);goals.append(dict(name=f'R{i+1}',x=float(q[0]),y=float(q[1]),qz=math.sin(h/2),qw=math.cos(h/2)))
    Path(a.output).write_text(yaml.safe_dump(dict(frame_id='map',waypoints=goals,leg_timeout_sec=150.,retries=1,mission_timeout_sec=1200.),sort_keys=False))
