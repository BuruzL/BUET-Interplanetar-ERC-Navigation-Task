"""Geometry utilities independent of ROS. XY coordinates are always metres."""
import json
from collections import Counter, defaultdict
from pathlib import Path
import math
import numpy as np
from matplotlib.path import Path as MplPath

def obj_read(path):
    vertices, faces = [], []
    with open(path) as f:
        for line in f:
            a = line.split()
            if not a: continue
            if a[0] == 'v': vertices.append([float(x) for x in a[1:4]])
            elif a[0] == 'f':
                ids = [int(x.split('/')[0]) for x in a[1:]]
                ids = [i-1 if i>0 else len(vertices)+i for i in ids]
                faces.extend((ids[0], ids[j], ids[j+1]) for j in range(1,len(ids)-1))
    return np.array(vertices), np.array(faces, dtype=int)

def pose_matrix(pose):
    x,y,z,r,p,h = map(float, pose)
    cr,sr,cp,sp,ch,sh = math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(h),math.sin(h)
    T = np.eye(4)
    T[:3,:3] = [[ch*cp,ch*sp*sr-sh*cr,ch*sp*cr+sh*sr],
                [sh*cp,sh*sp*sr+ch*cr,sh*sp*cr-ch*sr],[-sp,cp*sr,cp*cr]]
    T[:3,3] = [x,y,z]
    return T

def xml_pose(node):
    if node is None: return np.eye(4)
    p = node.find('pose')
    if p is None: return np.eye(4)
    if p.get('relative_to') or p.get('rotation_format') or p.get('degrees') == 'true':
        raise ValueError('Unsupported SDF pose convention; resolve the frame explicitly.')
    return pose_matrix(p.text.split())

def area(ring):
    q=np.asarray(ring); return .5*np.sum(q[:,0]*np.roll(q[:,1],-1)-q[:,1]*np.roll(q[:,0],-1))

def simplify(ring):
    q=np.asarray(ring)
    prev=np.roll(q,1,axis=0); nxt=np.roll(q,-1,axis=0)
    a=q-prev; b=nxt-q
    keep=(abs(a[:,0]*b[:,1]-a[:,1]*b[:,0])>1e-9) | ((a*b).sum(1)<0)
    return q[keep]

def rings_from_edges(edges, coords):
    """Trace manifold exterior edges; fail on ambiguous junctions."""
    adj=defaultdict(set)
    for a,b in edges: adj[a].add(b); adj[b].add(a)
    if any(len(n)!=2 for n in adj.values()):
        raise ValueError('Boundary is not a collection of closed manifold rings')
    loops=[]
    while adj:
        start=next(iter(adj)); cur=start; ring=[]
        while True:
            ring.append(coords[cur]); nxt=next(iter(adj[cur]))
            adj[cur].remove(nxt); adj[nxt].remove(cur)
            if not adj[cur]: del adj[cur]
            cur=nxt
            if cur==start: break
        if start in adj and not adj[start]: del adj[start]
        loops.append(simplify(ring))
    return loops

def mesh_boundary(vertices,faces):
    # Weld coincident vertices from OBJ export seams.
    unique, inv=np.unique(np.round(vertices,7),axis=0,return_inverse=True)
    counts=Counter(tuple(sorted((int(a),int(b)))) for tri in inv[faces] for a,b in zip(tri,np.roll(tri,-1)) if a!=b)
    rings=rings_from_edges([e for e,n in counts.items() if n==1],unique[:,:2])
    if not rings: raise ValueError('Mesh has no open outer boundary')
    outer=max(rings,key=lambda r:abs(area(r)))
    return outer if area(outer)>0 else outer[::-1]

def path(ring):
    q=np.asarray(ring); return MplPath(np.vstack((q,q[0])),closed=True)

def contains(ring, xy):
    return bool(path(ring).contains_point(xy,radius=1e-9))

def distance_to_edges(ring,xy):
    a=np.asarray(ring); b=np.roll(a,-1,axis=0); d=b-a
    u=np.clip(np.sum((xy-a)*d,axis=1)/np.sum(d*d,axis=1),0,1)
    points=a+u[:,None]*d
    distances=np.linalg.norm(points-xy,axis=1)
    i=distances.argmin()
    return float(distances[i]), points[i]

def inside_goal(ring,xy,clearance=.15):
    """Nearest boundary point nudged inward; bounded fallback grid handles concavity."""
    xy=np.asarray(xy,float); ring=np.asarray(ring,float)
    if contains(ring,xy) and distance_to_edges(ring,xy)[0]>=clearance: return xy
    _, p=distance_to_edges(ring,xy)
    for radius in (clearance+.02,2*clearance+.02,4*clearance+.02):
        angles=np.linspace(0,2*np.pi,180,endpoint=False)
        candidates=p+radius*np.c_[np.cos(angles),np.sin(angles)]
        valid=[q for q in candidates if contains(ring,q) and distance_to_edges(ring,q)[0]>=clearance]
        if valid: return min(valid,key=lambda q:np.linalg.norm(q-xy))
    # Rare acute corner: search an interior grid.
    lo,hi=ring.min(0),ring.max(0); step=min(.1,clearance/2)
    X,Y=np.meshgrid(np.arange(lo[0],hi[0],step),np.arange(lo[1],hi[1],step))
    pts=np.c_[X.ravel(),Y.ravel()]; pts=pts[path(ring).contains_points(pts)]
    for q in pts[np.argsort(np.linalg.norm(pts-xy,axis=1))]:
        if distance_to_edges(ring,q)[0]>=clearance: return q
    raise ValueError('No valid interior goal')

def load_boundary(filename):
    d=json.loads(Path(filename).read_text()); assert d['frame_id']=='map'
    return np.array(d['main_polygon']),np.array(d['safety_polygon'])

def wrap(x): return math.atan2(math.sin(x),math.cos(x))
def planar(T): return np.array([T[0,3],T[1,3],math.atan2(T[1,0],T[0,0])])
def se2(v): return pose_matrix([v[0],v[1],0,0,0,v[2]])


def nearest_feasible_goal(main, safe, original, robot, grid, origin, resolution,
                          *, inset=.30, footprint_radius=.683, max_cost=50,
                          excluded=(), exclude_radius=.85):
    """Nearest feasible grid centre to an inadmissible request.

    grid is live Nav2 OccupancyGrid (row-major, map-aligned): unknown=-1,
    inflated inscribed=99, lethal=100. Navigation uses only estimated robot
    pose, configured geometry and sensor-derived costs; no truth input.
    Connectivity is a conservative 4-neighbour centre-cell test, not a
    guarantee of a kinematically feasible route or future terrain clearance.
    """
    from scipy.ndimage import distance_transform_edt, label
    grid = np.asarray(grid)
    original, robot, origin = map(lambda a: np.asarray(a, dtype=float),
                                  (original, robot, origin))
    if grid.ndim != 2 or resolution <= 0 or not np.isfinite([*original,*robot,*origin,resolution]).all():
        raise ValueError("Invalid costmap or coordinates")
    h, w = grid.shape
    x = origin[0] + (np.arange(w) + .5) * resolution
    y = origin[1] + (np.arange(h) + .5) * resolution
    X,Y = np.meshgrid(x,y)
    points = np.c_[X.ravel(),Y.ravel()]
    in_main = path(main).contains_points(points).reshape(h,w)
    in_safe = path(safe).contains_points(points).reshape(h,w)
    passable = in_main & (grid >= 0) & (grid < 99)
    components, _ = label(passable)
    cell = np.floor((robot-origin)/resolution).astype(int)
    ix, iy = cell
    if not (0 <= ix < w and 0 <= iy < h):
        return None
    component = components[iy,ix]
    if component == 0:
        # A transient occupied cell under the rover can occur while terrain
        # data catches up. Do not assume connectivity through an obstacle.
        return None

    # Full circumscribed disk clearance from lethal/unknown cells and map
    # edges. Half a cell diagonal covers the finite extent of raster cells.
    cell_radius = resolution * math.sqrt(2.) / 2.
    def clearance(mask):
        return distance_transform_edt(np.pad(mask,1,constant_values=False))[1:-1,1:-1]*resolution
    obstacle_clearance = clearance(in_main & (grid >= 0) & (grid < 100))
    safety_clearance = clearance(in_safe)
    valid = (in_safe & (components == component) & (grid >= 0) &
             (grid <= max_cost) &
             (obstacle_clearance >= footprint_radius + cell_radius + .10) &
             (safety_clearance >= inset + cell_radius))
    for p in excluded:
        valid &= (X-p[0])**2+(Y-p[1])**2 >= exclude_radius**2
    indices = np.flatnonzero(valid)
    if not len(indices):
        return None
    options = points[indices]
    squared = np.sum((options-original)**2,axis=1)
    for i in np.argsort(squared, kind='stable'):
        q = options[i]
        if contains(safe,q) and distance_to_edges(safe,q)[0] >= inset:
            return q
    return None
