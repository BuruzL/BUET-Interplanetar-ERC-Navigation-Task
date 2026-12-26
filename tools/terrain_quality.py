import rclpy, numpy as np, time
from rclpy.node import Node
from grid_map_msgs.msg import GridMap
class P(Node):
    def __init__(s):
        super().__init__('slope_probe')
        s.create_subscription(GridMap,'/fastdem/mapping/gridmap',s.cb,1); s.done=False
    def cb(s,m):
        if s.done: return
        s.done=True
        L={n:i for i,n in enumerate(m.layers)}
        n=int(round(m.info.length_x/m.info.resolution))
        def lay(name):
            a=np.array(m.data[L[name]].data,dtype=np.float32)
            return a.reshape(n,n)
        e=lay('elevation'); v=lay('variance') if 'variance' in L else None
        valid=np.isfinite(e)
        print(f"grid {n}x{n} res={m.info.resolution:.2f}  valid cells={valid.sum()} ({valid.mean()*100:.2f}%)")
        if v is not None:
            vv=v[valid & np.isfinite(v)]
            if vv.size:
                print(f"variance: median={np.median(vv):.5f}  p90={np.percentile(vv,90):.5f} "
                      f"sigma_median={np.sqrt(np.median(vv)):.3f} m")
                for th in (0.0025,0.01):
                    print(f"   cells with var<= {th}: {(vv<=th).mean()*100:5.1f}%")
        for d in (1,3):
            a=e[:-d,:]; b=e[d:,:]
            ok=np.isfinite(a)&np.isfinite(b)
            if ok.sum()<100: continue
            diff=np.abs(a[ok]-b[ok])
            print(f"\n|dz| over {d} cell(s) = {d*m.info.resolution:.2f} m baseline, n={ok.sum()}")
            for p in (50,75,90,95,99):
                print(f"   p{p}: {np.percentile(diff,p):.4f} m")
            for deg in (20,30,45,60):
                th=np.tan(np.deg2rad(deg))*m.info.resolution*d
                print(f"   frac exceeding {deg}deg (th={th:.3f} m): {(diff>th).mean()*100:5.1f}%")
rclpy.init(); n=P(); t0=time.time()
while time.time()-t0<40 and not n.done: rclpy.spin_once(n,timeout_sec=0.5)
rclpy.shutdown()
