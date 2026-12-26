#!/usr/bin/env python3
"""Extract the world-space open collision mesh outline; erode conservatively."""
import argparse,json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.ndimage import distance_transform_edt,label
from erc_geometry import obj_read,xml_pose,mesh_boundary,path,area,rings_from_edges

def grid_polygon(cells,origin,res):
    # Boundary of union of occupied raster cells; use integer grid vertices.
    from collections import Counter
    counts=Counter()
    for j,i in zip(*np.where(cells)):
        r=[(i,j),(i+1,j),(i+1,j+1),(i,j+1)]
        for a,b in zip(r,r[1:]+r[:1]): counts[tuple(sorted((a,b)))]+=1
    edges=[e for e,c in counts.items() if c==1]
    coords={p:np.array(origin)+res*np.array(p) for e in edges for p in e}
    rings=rings_from_edges(edges,coords)
    q=max(rings,key=lambda x:abs(area(x)))
    return q if area(q)>0 else q[::-1]

def extract(world,model_dir,margin=.8,res=.05):
    if margin<.73: raise ValueError('Margin must be >= 0.73 m (0.43 half-width + 0.30 error)')
    inc=next(i for i in ET.parse(world).findall('.//world/include') if i.findtext('uri')=='model://erc_yard')
    model=ET.parse(model_dir/'model.sdf').find('model')
    link=next(l for l in model.findall('link') if l.find('collision/geometry/mesh') is not None)
    coll=link.find('collision'); mesh=coll.find('geometry/mesh')
    uri=mesh.findtext('uri'); file=model_dir/uri.split('model://erc_yard/',1)[1]
    v,f=obj_read(file)
    scale=np.array(mesh.findtext('scale','1 1 1').split(),float)
    T=xml_pose(inc)@xml_pose(model)@xml_pose(link)@xml_pose(coll)
    v=(T[:3,:3]@(v*scale).T).T+T[:3,3]
    main=mesh_boundary(v,f)
    lo=np.floor((main.min(0)-2*res)/res)*res
    hi=np.ceil((main.max(0)+2*res)/res)*res
    xs=np.arange(lo[0]+res/2,hi[0],res); ys=np.arange(lo[1]+res/2,hi[1],res)
    X,Y=np.meshgrid(xs,ys)
    interior=path(main).contains_points(np.c_[X.ravel(),Y.ravel()]).reshape(X.shape)
    # Add 2.5 cells conservatively: raster centers and cell corners
    # may each differ from the continuous boundary by half a diagonal.
    safe=distance_transform_edt(interior)*res >= margin+2.5*res
    labels,n=label(safe)
    if n!=1: raise ValueError(f'Erosion produced {n} safety components; review margin')
    safety=grid_polygon(safe,lo,res)
    return dict(frame_id='map',source=str(uri),margin_m=margin,erosion_resolution_m=res,
                main_polygon=main.tolist(),safety_polygon=safety.tolist())

def main():
    root=Path(__file__).resolve().parent.parent
    p=argparse.ArgumentParser(); p.add_argument('--world',type=Path,default=root/'worlds/erc_yard.sdf')
    p.add_argument('--model-dir',type=Path,default=root/'models/erc_yard')
    p.add_argument('--margin',type=float,default=.8); p.add_argument('--output',type=Path,default=root/'config/erc_yard_boundary.json')
    a=p.parse_args(); d=extract(a.world,a.model_dir,a.margin)
    a.output.write_text(json.dumps(d,indent=2)+'\n')
    print(f'{a.output}: {len(d["main_polygon"])} main and {len(d["safety_polygon"])} safety vertices')
if __name__=='__main__': main()
