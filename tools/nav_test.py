import rclpy, math, time, subprocess
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import tf2_ros
def truth():
    try:
        o=subprocess.run(["gz","topic","-e","-t","/world/erc_yard/dynamic_pose/info","-n","1"],
                         capture_output=True,text=True,timeout=15).stdout
        i=o.find('name: "my_robot"'); seg=o[i:i+400]; v={}
        for ln in seg.splitlines():
            ln=ln.strip()
            for k in ("x:","y:","z:"):
                if ln.startswith(k) and k[0] not in v: v[k[0]]=float(ln.split()[1])
        return (v["x"],v["y"])
    except Exception: return None
class G(Node):
    def __init__(s):
        super().__init__('nav_test')
        s.buf=tf2_ros.Buffer(); s.tl=tf2_ros.TransformListener(s.buf,s)
        s.ac=ActionClient(s,NavigateToPose,'navigate_to_pose')
        s.create_subscription(Path,'/plan',s.cb,10); s.plans=[]
    def cb(s,m):
        p=[(x.pose.position.x,x.pose.position.y) for x in m.poses]
        L=sum(math.dist(p[i],p[i+1]) for i in range(len(p)-1)) if len(p)>1 else 0.0
        s.plans.append(L)
    def est(s):
        try:
            t=s.buf.lookup_transform('odom','base_footprint',rclpy.time.Time())
            return (t.transform.translation.x,t.transform.translation.y)
        except Exception: return None
rclpy.init(); n=G()
t0=time.time(); e0=None
while time.time()-t0<45:
    rclpy.spin_once(n,timeout_sec=0.2); e0=n.est()
    if e0: break
if e0 is None: print("no odom->base_footprint"); raise SystemExit
g0=truth()
print(f"START  odom=({e0[0]:+.3f},{e0[1]:+.3f})  truth=({g0[0]:+.3f},{g0[1]:+.3f})")
if not n.ac.wait_for_server(timeout_sec=30):
    print("navigate_to_pose NOT available"); raise SystemExit
print("action server: OK")
g=NavigateToPose.Goal(); p=PoseStamped(); p.header.frame_id='odom'
p.header.stamp=n.get_clock().now().to_msg()
p.pose.position.x=e0[0]+4.0; p.pose.position.y=e0[1]; p.pose.orientation.w=1.0
g.pose=p
print(f"GOAL   ({p.pose.position.x:+.2f},{p.pose.position.y:+.2f})  4.00 m ahead, odom frame")
fut=n.ac.send_goal_async(g); rclpy.spin_until_future_complete(n,fut,timeout_sec=30)
gh=fut.result()
if gh is None or not gh.accepted: print("GOAL REJECTED"); raise SystemExit
print("accepted: True")
res=gh.get_result_async(); t0=time.time()
while time.time()-t0<260 and not res.done(): rclpy.spin_once(n,timeout_sec=0.5)
e1=n.est(); g1=truth()
print(f"\nplans received: {len(n.plans)}" + (f"  first={n.plans[0]:.2f} m" if n.plans else ""))
print(f"END    odom=({e1[0]:+.3f},{e1[1]:+.3f})  truth=({g1[0]:+.3f},{g1[1]:+.3f})")
print(f"  estimated travel = {math.dist(e0,e1):.3f} m")
print(f"  actual travel    = {math.dist(g0,g1):.3f} m")
print(f"  drift over run   = {abs(math.dist(e0,e1)-math.dist(g0,g1)):.3f} m")
rclpy.shutdown()
