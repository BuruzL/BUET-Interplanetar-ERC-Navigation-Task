#!/usr/bin/env python3
"""Rasterize polygons to Nav2's scale-mode PGM occupancy mask."""
import argparse,json
from pathlib import Path
import numpy as np
from PIL import Image
import yaml
from erc_geometry import path

def generate(boundary,output,res=.05,padding=3.0):
    d=json.loads(Path(boundary).read_text()); main=np.array(d['main_polygon']); safe=np.array(d['safety_polygon'])
    lo=np.floor((main.min(0)-padding)/res)*res; hi=np.ceil((main.max(0)+padding)/res)*res
    w,h=np.rint((hi-lo)/res).astype(int)
    x=lo[0]+(np.arange(w)+.5)*res; y=lo[1]+(np.arange(h)+.5)*res
    X,Y=np.meshgrid(x,y); points=np.c_[X.ravel(),Y.ravel()]
    mask=np.zeros(len(points),np.uint8)
    # scale mode: 0 black = lethal; 3 = ~99% occupied (not lethal);
    # 255 white = free. Costs at raster cell centers.
    mask[path(main).contains_points(points)]=4
    mask[path(safe).contains_points(points)]=255
    pgm=Path(output).with_suffix('.pgm')
    Image.fromarray(np.flipud(mask.reshape(h,w))).save(pgm)
    cfg=dict(image=pgm.name,mode='scale',resolution=res,origin=[float(lo[0]),float(lo[1]),0.0],
             negate=0,occupied_thresh=.999,free_thresh=.001)
    Path(output).write_text(yaml.safe_dump(cfg,sort_keys=False))
    print(f'{pgm}: {w} x {h}, origin {lo}, extent {hi}')
if __name__=='__main__':
    root=Path(__file__).resolve().parent.parent
    p=argparse.ArgumentParser(); p.add_argument('--boundary',type=Path,default=root/'config/erc_yard_boundary.json')
    p.add_argument('--output',type=Path,default=root/'config/erc_keepout.yaml')
    p.add_argument('--resolution',type=float,default=.05); p.add_argument('--padding',type=float,default=3.)
    a=p.parse_args(); generate(a.boundary,a.output,a.resolution,a.padding)
