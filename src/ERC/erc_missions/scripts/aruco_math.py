"""Tag pose and robust SE(2) map/odom alignment math."""
import math
import numpy as np
from erc_geometry import planar,wrap

def candidate(map_T_marker, camera_T_marker, odom_T_camera):
    return planar(map_T_marker @ np.linalg.inv(camera_T_marker) @ np.linalg.inv(odom_T_camera))

def dist(a,b):
    return np.linalg.norm(a[:2]-b[:2]),abs(wrap(a[2]-b[2]))

def average(values,weights=None):
    a=np.asarray(values)
    if weights is None: weights=np.ones(len(a))
    m=np.average(a[:,:2],axis=0,weights=weights)
    return np.r_[m,math.atan2(np.dot(weights,np.sin(a[:,2])),np.dot(weights,np.cos(a[:,2])))]

def consensus(groups,xy_gate=.65,yaw_gate=.22):
    """Groups = (image index, pole id, list of possible transforms).
    Each independent detection contributes at most one vote per hypothesis.
    Return best and alternative non-overlapping cluster.
    """
    clusters=[]
    for _,_,choices in groups:
        for seed in choices:
            supporters=[]
            for sample,ident,opts in groups:
                good=[v for v in opts if dist(seed,v)[0]<=xy_gate and dist(seed,v)[1]<=yaw_gate]
                if good: supporters.append((sample,ident,min(good,key=lambda v:sum(dist(seed,v)))))
            if supporters:
                center=average([v for _,_,v in supporters])
                key=(len({i for _,i,_ in supporters}),len({s for s,_,_ in supporters}),len(supporters))
                clusters.append((key,center,supporters))
    clusters.sort(key=lambda i:i[0],reverse=True)
    if not clusters:return None,None
    best=clusters[0]
    alt=next((x for x in clusters[1:] if dist(x[1],best[1])[0]>xy_gate or dist(x[1],best[1])[1]>yaw_gate),None)
    return best,alt
