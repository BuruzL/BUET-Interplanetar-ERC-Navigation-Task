#!/usr/bin/env python3
"""Extract pole transforms AND marker geometry directly from SDF and textures."""
import argparse,json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.ndimage import label
from PIL import Image
from erc_geometry import xml_pose

def extract(world, models):
    landmarks=[]
    for inc in ET.parse(world).findall('.//world/include'):
        uri=inc.findtext('uri','')
        if not uri.startswith('model://aruco_pole_textures/aruco_pole_'): continue
        ident=int(uri.rsplit('_',1)[1]); base=xml_pose(inc)
        model=ET.parse(models/uri.removeprefix('model://')/'model.sdf').find('model')
        link=model.find('link'); pole=base@xml_pose(model)@xml_pose(link)
        faces=[]
        for visual in link.findall('visual'):
            if not visual.get('name','').endswith('_panel') or not any(x in visual.get('name','') for x in ('front','back','left','right')): continue
            tex=visual.findtext('material/pbr/metal/albedo_map')
            im=np.array(Image.open(models/tex.removeprefix('model://')).convert('RGB'))
            h,w=im.shape[:2]; labels,n=label(im.max(2)<60)
            ids=np.bincount(labels.ravel()); ids[0]=0
            yy,xx=np.where(labels==ids.argmax()); x0,x1=xx.min(),xx.max()+1; y0,y1=yy.min(),yy.max()+1
            rows=6; xs=np.linspace(x0,x1,2*rows+1)[1::2].astype(int); ys=np.linspace(y0,y1,2*rows+1)[1::2].astype(int)
            bits=(im[ys[:,None],xs].mean(2)>128).astype(int)
            if bits[0].any() or bits[-1].any() or bits[:,0].any() or bits[:,-1].any(): raise ValueError('Expected black 6x6 border')
            panel=xml_pose(visual); size=np.array(visual.findtext('geometry/box/size').split(),float)
            nrm=panel[:3,3].copy(); nrm[2]=0; nrm/=np.linalg.norm(nrm)
            right=np.cross([0,0,1],nrm); down=np.array([0,0,-1])
            width=size[np.argmax(abs(right))]; height=size[2]
            marker=np.eye(4); marker[:3,:3]=np.column_stack((right,down,-nrm))
            marker[:3,3]=panel[:3,3]+nrm*size[np.argmax(abs(nrm))]/2+right*width*((x0+x1)/(2*w)-.5)+down*height*((y0+y1)/(2*h)-.5)
            faces.append(dict(name=visual.get('name'),map_T_marker=(pole@marker).tolist(),width_m=float(width*(x1-x0)/w),height_m=float(height*(y1-y0)/h)))
        landmarks.append(dict(id=ident,position=pole[:3,3].tolist(),map_T_pole=pole.tolist(),bits=bits.tolist(),faces=faces))
    if not landmarks: raise ValueError('No poles')
    return dict(frame_id='map',landmarks=sorted(landmarks,key=lambda p:p['id']))
if __name__=='__main__':
    root=Path(__file__).resolve().parent.parent
    p=argparse.ArgumentParser(); p.add_argument('--world',type=Path,default=root/'worlds/erc_yard.sdf')
    p.add_argument('--models',type=Path,default=root.parent.parent/'core/rover_simulation/models')
    p.add_argument('--output',type=Path,default=root/'config/aruco_landmarks.json')
    a=p.parse_args(); d=extract(a.world,a.models); a.output.write_text(json.dumps(d,indent=2)+'\n')
    print(f'{len(d["landmarks"])} poles, {sum(len(x["faces"]) for x in d["landmarks"])} marker faces')
