import rclpy, numpy as np, time
from rclpy.node import Node
from grid_map_msgs.msg import GridMap
LIM={'slope':30.0,'step':0.15,'roughness':0.05}
class P(Node):
    def __init__(s):
        super().__init__('th'); s.done=False
        s.create_subscription(GridMap,'/fastdem/postprocess/gridmap',s.cb,1)
    def cb(s,m):
        if s.done: return
        s.done=True
        L={k:i for i,k in enumerate(m.layers)}
        A={k:np.array(m.data[L[k]].data,dtype=np.float32) for k in LIM if k in L}
        valid=np.ones_like(next(iter(A.values())),dtype=bool)
        for v in A.values(): valid &= np.isfinite(v)
        n=valid.sum()
        print(f"cells with all three features valid: {n}")
        lethal=np.zeros(n,dtype=bool)
        for k,lim in LIM.items():
            v=A[k][valid]
            ex=v>lim
            lethal |= ex
            print(f"  {k:10s} limit={lim:<6} exceeds={ex.mean()*100:5.1f}%   "
                  f"med={np.median(v):.4f} p75={np.percentile(v,75):.4f} "
                  f"p90={np.percentile(v,90):.4f} p99={np.percentile(v,99):.4f}")
        print(f"  -> cells lethal by ANY feature: {lethal.mean()*100:.1f}%")
        # what limit would give a 10% lethal rate for each feature alone?
        print("  limit that would make each feature flag 10% of cells:")
        for k in LIM:
            print(f"     {k:10s} {np.percentile(A[k][valid],90):.4f}")
rclpy.init(); n=P(); t0=time.time()
while time.time()-t0<40 and not n.done: rclpy.spin_once(n,timeout_sec=0.5)
rclpy.shutdown()
