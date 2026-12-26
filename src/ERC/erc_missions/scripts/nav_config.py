#!/usr/bin/env python3
"""Derive ERC-specific Nav2 config without changing other competitions."""
import argparse,math
from pathlib import Path
import yaml

def generate(source,mask,output):
    d=yaml.safe_load(Path(source).read_text()); m=yaml.safe_load(Path(mask).read_text())
    from PIL import Image
    w,h=Image.open(Path(mask).parent/m['image']).size
    for name in ('global_costmap','local_costmap'):
        p=d[name][name]['ros__parameters']
        p['filters']=['keepout_filter']
        p['keepout_filter']={'plugin':'nav2_costmap_2d::KeepoutFilter','enabled':True,'filter_info_topic':'/erc/keepout_filter_info'}
        p['initial_transform_timeout']=1200.0
        if name=='global_costmap':
            p.update(origin_x=m['origin'][0],origin_y=m['origin'][1],
                     width=math.ceil(w*m['resolution']),height=math.ceil(h*m['resolution']),
                     track_unknown_space=False,rolling_window=False)
            p['ground_consistency']['auto_grow']=False
    d['planner_server']['ros__parameters']['GridBased'].update(cost_travel_multiplier=12.0,tolerance=.15)
    d['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']=.20
    # Use map for local filter, avoiding a moving correction's mismatch.
    # The sensor evidence still comes from ground segmentation.
    d['local_costmap']['local_costmap']['ros__parameters']['global_frame']='map'
    d['behavior_server']['ros__parameters']['global_frame']='map'
    Path(output).write_text(yaml.safe_dump(d,sort_keys=False))
if __name__=='__main__':
    root=Path(__file__).resolve().parent.parent
    p=argparse.ArgumentParser();p.add_argument('--source',default=root.parent.parent/'core/rover_bringup/config/nav2_params_ground.yaml')
    p.add_argument('--mask',default=root/'config/erc_keepout.yaml');p.add_argument('--output',default=root/'config/nav2_erc.yaml')
    a=p.parse_args();generate(a.source,a.mask,a.output)
