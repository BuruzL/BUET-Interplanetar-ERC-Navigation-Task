import rclpy, numpy as np, time
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
class G(Node):
    def __init__(s):
        super().__init__('obs')
        q=QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST,depth=1)
        s.create_subscription(PointCloud2,'/livox',s.cb,q); s.done=False
    def cb(s,m):
        if s.done: return
        s.done=True
        p=pc2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=False)
        p=p[np.isfinite(p).all(axis=1)]
        r=np.linalg.norm(p,axis=1); k=p[r>0.5]; rr=r[r>0.5]
        print(f"returns {len(p)}/{m.height*m.width} ({len(p)/(m.height*m.width)*100:.0f}%), after blind {len(k)}")
        if len(k)<50: return
        print(f"range median={np.median(rr):.2f} max={rr.max():.2f}  >10m={(rr>10).mean()*100:.0f}%")
        c=k-k.mean(0); w=np.linalg.eigvalsh(c.T@c/len(c))[::-1]
        print(f"planarity l3/l1 = {w[2]/w[0]:.4f}")
        # local normal diversity: PCA normals on a k-d grid of patches
        from collections import defaultdict
        cell=defaultdict(list)
        for i,pt in enumerate(k):
            cell[(int(pt[0]//1.0),int(pt[1]//1.0))].append(pt)
        ns=[]
        for v in cell.values():
            if len(v)<8: continue
            a=np.array(v); a=a-a.mean(0)
            ww,vv=np.linalg.eigh(a.T@a/len(a))
            ns.append(vv[:,0])
        if ns:
            N=np.array(ns); H=N.T@N/len(N)
            ev=np.linalg.eigvalsh(H)[::-1]
            ex,ey,ez=np.eye(3)
            print(f"patches={len(ns)}  translation constraint: x={ex@H@ex:.4f} y={ey@H@ey:.4f} z={ez@H@ez:.4f}")
            print(f"   worst-direction eigenvalue = {ev[2]:.4f}   cond = {ev[0]/max(ev[2],1e-9):.0f}")
rclpy.init(); n=G(); t0=time.time()
while time.time()-t0<25 and not n.done: rclpy.spin_once(n,timeout_sec=0.5)
rclpy.shutdown()
