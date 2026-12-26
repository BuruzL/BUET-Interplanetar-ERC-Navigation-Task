#!/usr/bin/env python3
"""Check aggregate acceptance evidence from plot_routes.py JSON outputs."""
import argparse,json
from pathlib import Path

def boundary_pass(s):
    return (s['truth_samples']>0 and s['outside_main_samples']==0 and
            s.get('truth_coverage_s',0)>=max(0,s['duration_s']-2))

def traverse_pass(s):
    return (s['status']=='completed' and s['waypoints_within_0_5m']==4 and
            s['return_within_0_5m'] and s['duration_s']<1200 and
            s['localization_rms_m'] is not None and s['localization_rms_m']<=.3
            and boundary_pass(s))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--mode',choices=['boundary','traverse','comparison'],required=True)
    p.add_argument('reports',nargs='+',type=Path);a=p.parse_args()
    ds=[json.loads(f.read_text()) for f in a.reports]
    if a.mode=='comparison':
        if len(ds)!=2:p.error('Give correction-on then correction-off report')
        x,y=[s['localization_rms_m'] for s in ds]
        print(f'Correction on: {x} m; off: {y} m')
        if x is None or y is None:raise SystemExit('Missing RMS data')
        print(f'Off/on RMS ratio: {y/max(x,1e-9):.2f}. Compare matched start/route.')
    else:
        test=boundary_pass if a.mode=='boundary' else traverse_pass
        ok=[test(s) for s in ds]
        for f,v in zip(a.reports,ok):print(f'{f}: {"PASS" if v else "FAIL"}')
        required=10 if a.mode=='boundary' else 4
        total=10 if a.mode=='boundary' else 5
        result=len(ok)==total and sum(ok)>=required
        print(f'{sum(ok)}/{len(ok)} passed; expected {required}/{total}. Overall: {"PASS" if result else "FAIL"}')
        raise SystemExit(0 if result else 1)
