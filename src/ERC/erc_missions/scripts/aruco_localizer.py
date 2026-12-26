#!/usr/bin/env python3
"""ERC RGB-D ArUco absolute alignment; LiDAR/IMU odom propagates pose.
Uses registered camera depth, tag ID, and mapped landmark faces.
Never reads ground truth or spawn pose.
"""
import json,math
from collections import deque
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped,PoseStamped,Twist,PolygonStamped,Point32
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image,CameraInfo
from std_msgs.msg import Bool
from tf2_ros import Buffer,TransformListener,TransformBroadcaster,TransformException
from cv_bridge import CvBridge
from erc_geometry import load_boundary,contains,se2,planar,wrap


def tf_matrix(t):
    q=t.rotation; p=t.translation
    a=np.eye(4); a[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix(); a[:3,3]=[p.x,p.y,p.z]
    return a

def pose_matrix(p):
    q=p.orientation; a=np.eye(4); a[:3,:3]=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    a[:3,3]=[p.position.x,p.position.y,p.position.z]; return a

def fill_pose(p,T):
    p.position.x,p.position.y,p.position.z=map(float,T[:3,3])
    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,Rotation.from_matrix(T[:3,:3]).as_quat())

def detect(gray,patterns):
    # Read all 4x4 codes from the actual artwork (including black border),
    # avoiding a guessed OpenCV dictionary. Match only exact codes/rotations.
    results=[]; seen=[]
    for block in (11,31):
        binary=cv2.adaptiveThreshold(gray,255,cv2.ADAPTIVE_THRESH_GAUSSIAN_C,cv2.THRESH_BINARY_INV,block,5)
        contours,_=cv2.findContours(binary,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            if abs(cv2.contourArea(c))<65:continue
            approx=cv2.approxPolyDP(c,.035*cv2.arcLength(c,True),True)
            if len(approx)!=4 or not cv2.isContourConvex(approx):continue
            q=approx.reshape(4,2).astype(np.float32)
            center=q.mean(0); q=q[np.argsort(np.arctan2(q[:,1]-center[1],q[:,0]-center[0]))]
            q=np.roll(q,-int(np.argmin(q.sum(1))),axis=0)
            if min(np.linalg.norm(q-np.roll(q,1,axis=0),axis=1))<8:continue
            if any(np.linalg.norm(center-p)<4 for p in seen):continue
            M=cv2.getPerspectiveTransform(q,np.array([[0,0],[59,0],[59,59],[0,59]],np.float32))
            tile=cv2.warpPerspective(gray,M,(60,60))
            _,bw=cv2.threshold(tile,0,255,cv2.THRESH_BINARY+cv2.THRESH_OTSU)
            code=np.array([[bw[i*10+3:i*10+7,j*10+3:j*10+7].mean()>127 for j in range(6)] for i in range(6)],int)
            if code[0].any() or code[-1].any() or code[:,0].any() or code[:,-1].any():continue
            match=[(ident,k) for ident,bits in patterns.items() for k in range(4) if np.array_equal(np.rot90(code,k),bits)]
            if len(match)!=1:continue
            ident,k=match[0]; q=np.roll(q,-k,axis=0).copy()
            try: cv2.cornerSubPix(gray,q,(2,2),(-1,-1),(cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,15,.01))
            except cv2.error: pass
            seen.append(center); results.append((ident,q))
    return results

def alignment_matrix(p):
    T=se2(p[:3]); T[2,3]=p[3]
    return T

def face_points(face):
    w,h=face['width_m'],face['height_m']
    obj=np.array([[-w/2,-h/2,0],[w/2,-h/2,0],[w/2,h/2,0],[-w/2,h/2,0]])
    T=np.array(face['map_T_marker'])
    return (T[:3,:3]@obj.T).T+T[:3,3],T[:3,2]

def project_face(p,obs,face):
    """World marker corners -> odom camera -> rectified image pixels."""
    _,_,Toc,K,D,_=obs[:6]
    world,normal=face
    T=alignment_matrix(p)@Toc
    camera=(world-T[:3,3])@T[:3,:3]
    # Marker normal points into the printed panel; only visible front faces.
    visible=bool(np.all(camera[:,2]>.15) and np.dot(normal,world.mean(0)-T[:3,3])>0)
    z=np.maximum(camera[:,2],.05); x=camera[:,0]/z; y=camera[:,1]/z
    d=np.zeros(8); dd=np.ravel(D); d[:min(8,len(dd))]=dd[:8]
    r2=x*x+y*y
    ratio=(1+d[0]*r2+d[1]*r2*r2+d[4]*r2*r2*r2)/np.maximum(.01,1+d[5]*r2+d[6]*r2*r2+d[7]*r2*r2*r2)
    xx=x*ratio+2*d[2]*x*y+d[3]*(r2+2*x*x)
    yy=y*ratio+d[2]*(r2+2*y*y)+2*d[3]*x*y
    uv=np.column_stack((K[0,0]*xx+K[0,1]*yy+K[0,2],K[1,1]*yy+K[1,2]))
    return uv,visible

def marker_depth(q,depth,K,D):
    """Sample only the inner region of the detected marker in registered depth."""
    if depth.ndim!=2:return None
    q=np.asarray(q,np.float32)
    H=cv2.getPerspectiveTransform(np.array([[-1,-1],[1,-1],[1,1],[-1,1]],np.float32),q)
    uv=cv2.perspectiveTransform(np.array([[[0.,0.]]],np.float32),H)[0,0]
    x,y=np.round(uv).astype(int)
    h,w=depth.shape
    if x<2 or y<2 or x>=w-2 or y>=h-2:return None
    patch=depth[y-1:y+2,x-1:x+2].astype(float)
    z=patch[np.isfinite(patch)&(patch>.25)&(patch<18.)]
    if len(z)<5:return None
    med=float(np.median(z))
    if np.count_nonzero(abs(z-med)<.15)<5:return None
    if not np.isfinite(depth[y,x]) or abs(depth[y,x]-med)>.15:return None
    # A distant background pixel cannot plausibly be the detected marker:
    # its projective footprint would be much too large or small at that depth.
    ray=cv2.undistortPoints(uv.reshape(1,1,2).astype(float),K,D)[0,0]
    return np.array([ray[0]*med,ray[1]*med,med])

def _pose_from_pairs(src,dst):
    """2-D rotation/translation and vertical offset, with no known spawn pose."""
    a=src[:,:2];b=dst[:,:2]
    ac=a-a.mean(0);bc=b-b.mean(0)
    yaw=math.atan2(np.sum(ac[:,0]*bc[:,1]-ac[:,1]*bc[:,0]),np.sum(ac*bc))
    c,s=math.cos(yaw),math.sin(yaw)
    R=np.array([[c,-s],[s,c]])
    t=b.mean(0)-R@a.mean(0)
    return np.array([t[0],t[1],yaw,np.median(dst[:,2]-src[:,2])])

def depth_fit(observations,faces,prior=None):
    """Fit odom-to-map from actual measured 3-D marker centers.
    Select world face using geometry + image corners, then robustly align
    measured 3-D points. The single-marker case preserves odometry heading.
    Obs: (id,corners,odom_T_optical,K,D,frame,stamp,point_optical).
    """
    obs=list(observations)
    if not obs:return None
    ids=sorted({o[0] for o in obs})
    if prior is None and len(ids)<2:return None
    known={i:np.mean([f[0].mean(0) for f in faces[i]],axis=0) for i in ids}
    local=[o[2][:3,:3]@o[7]+o[2][:3,3] for o in obs]
    med={i:np.median([p for o,p in zip(obs,local) if o[0]==i],axis=0) for i in ids}
    seeds=[]
    if prior is not None:seeds.append(np.array(prior,float))
    for j,i in enumerate(ids):
        for k in ids[j+1:]:
            a,b=med[i],med[k];c,d=known[i],known[k]
            if min(np.linalg.norm(a[:2]-b[:2]),np.linalg.norm(c[:2]-d[:2]))<1.5:continue
            if abs(np.linalg.norm(a[:2]-b[:2])-np.linalg.norm(c[:2]-d[:2]))>.65:continue
            seeds.append(_pose_from_pairs(np.array([a,b]),np.array([c,d])))
            # Same ID is printed on four faces. Test the exact face-center
            # pairs as well as the approximate pole center; this avoids
            # a biased initialization at a close, obliquely viewed pole.
            for f in faces[i]:
                for g in faces[k]:
                    fc,gc=f[0].mean(0),g[0].mean(0)
                    if abs(np.linalg.norm(a[:2]-b[:2])-np.linalg.norm(fc[:2]-gc[:2]))<.35:
                        seeds.append(_pose_from_pairs(np.array([a,b]),np.array([fc,gc])))
    if not seeds:return None
    def choose(p,gate):
        T=alignment_matrix(p);out=[]
        for o,v in zip(obs,local):
            pred=T[:3,:3]@v+T[:3,3]
            opts=[]
            for f in faces[o[0]]:
                uv,visible=project_face(p,o,f)
                if not visible:continue
                err=np.linalg.norm(pred-f[0].mean(0))
                pix=np.sqrt(np.mean((uv-o[1])**2))
                # Metric and image terms only choose the correct visible face.
                # Metric measurements, not apparent tag size, determine pose.
                opts.append((err+.006*min(pix,25.),err,pix,f))
            if opts:
                _,err,pix,f=min(opts,key=lambda e:e[0])
                if err<=gate:out.append((o,v,f,err,pix))
        return out
    single=len(ids)==1
    def solve(p,match):
        if not match:return p
        a=np.array([v for _,v,_,_,_ in match])
        b=np.array([f[0].mean(0) for _,_,f,_,_ in match])
        def residual(v):
            if single:v=np.array([v[0],v[1],prior[2],v[2]])
            T=alignment_matrix(v)
            r=[]
            for o,local_point,f,*_ in match:
                camera=T@o[2]
                predicted=(f[0].mean(0)-camera[:3,3])@camera[:3,:3]
                # The optical ray is well constrained by the center pixel,
                # while axial depth is noisier. Keep both metric constraints.
                err=predicted-o[7]
                r.extend(err*np.array([2.5,2.5,1.]))
                uv,_=project_face(v,o,f)
                r.extend(((uv-o[1])*.003).ravel())
            r=np.asarray(r)
            # Weak yaw prior prevents noisy updates while observing one pole
            # or closely spaced landmarks; only multi-pole fits change yaw.
            if prior is not None and not single:r=np.r_[r,.20*wrap(v[2]-prior[2])]
            return r
        try:
            v=p[[0,1,3]] if single else p
            x=least_squares(residual,v,loss='soft_l1',f_scale=.055,max_nfev=30).x
            return np.array([x[0],x[1],prior[2],x[2]]) if single else x
        except (ValueError,np.linalg.LinAlgError):return p
    def quality(p):
        m=choose(p,.6)
        return (-len({o[0] for o,*_ in m}),-len(m),
                np.mean([e+.009*px for _,_,_,e,px in m]) if m else float('inf'))
    # Only refine a few promising hypotheses; avoid stalling the ROS executor.
    seeds.sort(key=quality)
    unique=[]
    for p in seeds:
        if not any(np.linalg.norm(p[:2]-q[:2])<.035 and abs(wrap(p[2]-q[2]))<.008 for q in unique):
            unique.append(p)
        if len(unique)>=4:break
    fits=[]
    for p in unique:
        matches=choose(p,.8)
        if not matches:continue
        p=solve(p,matches)
        for gate in (.35,.18,.18):
            matches=choose(p,gate)
            if not matches:break
            p=solve(p,matches)
        matches=choose(p,.18)
        if not matches:continue
        used={o[0] for o,_,_,_,_ in matches}
        counts={i:sum(o[0]==i for o,_,_,_,_ in matches) for i in used}
        frames={o[5] for o,_,_,_,_ in matches}
        metric=float(np.sqrt(np.mean([e**2 for _,_,_,e,_ in matches])))
        pixel=float(np.sqrt(np.mean([e**2 for _,_,_,_,e in matches])))
        if metric>.12 or pixel>5:continue
        if prior is None:
            if len(used)<2 or sum(c>=2 for c in counts.values())<2 or len(frames)<3:continue
            if max(np.linalg.norm(known[a][:2]-known[b][:2]) for a in used for b in used)<1.5:continue
        else:
            # A rejected landmark must not leave a free yaw in an otherwise
            # single-landmark fit. Never allow a large uncorroborated jump.
            if len(used)==1 and not single:continue
            if np.linalg.norm(p[:2]-prior[:2])>(.5 if len(used)==1 else 1.5):continue
            if abs(wrap(p[2]-prior[2]))>.30:continue
        p[2]=wrap(p[2])
        fits.append((p,used,frames,metric,pixel,len(matches)))
    if not fits:return None
    fits.sort(key=lambda f:(-len(f[1]),-f[5],f[3]+.009*f[4]))
    best=fits[0]
    if prior is None:
        for f in fits[1:]:
            if len(f[1])==len(best[1]) and f[5]>=best[5]-1 and f[3]<best[3]+.04 and np.linalg.norm(f[0][:2]-best[0][:2])>.4:
                return None
    return best

class Localizer(Node):
    def __init__(self):
        super().__init__('erc_aruco_localizer')
        for k,v in dict(landmarks_file='',boundary_file='',correction_enabled=True,
                        scan_speed=.23,scan_timeout_sec=130.,scan_enabled=True).items(): self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        self.landmarks={x['id']:x for x in json.load(open(p('landmarks_file')))['landmarks']}
        self.patterns={i:np.array(x['bits']) for i,x in self.landmarks.items()}
        self.faces={i:[face_points(f) for f in x['faces']] for i,x in self.landmarks.items()}
        self.main,self.safe=load_boundary(p('boundary_file'))
        self.camera=None;self.bridge=CvBridge();self.pending=deque(maxlen=20);self.depths=deque(maxlen=12)
        self.observations=deque(maxlen=60);self.recent=deque(maxlen=20);self.start_msg=None
        self.index=0;self.alignment=None;self.start_odom=None;self.scan_started=None;self.scan_timeout_logged=False
        self.buffer=Buffer(cache_time=Duration(seconds=20));self.listener=TransformListener(self.buffer,self)
        self.tf=TransformBroadcaster(self)
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ready=self.create_publisher(Bool,'/erc/localized',latched)
        self.start=self.create_publisher(PoseStamped,'/erc/start_pose',latched)
        self.polygons=[(self.main,self.create_publisher(PolygonStamped,'/erc/main_polygon',latched)),
                       (self.safe,self.create_publisher(PolygonStamped,'/erc/safety_polygon',latched))]
        self.create_timer(1.,self.publish_polygons)
        self.filtered=self.create_publisher(Odometry,'/odometry/filtered',10)
        self.cmd=self.create_publisher(Twist,'/cmd_vel_mission',10)
        self.create_subscription(CameraInfo,'/sim/zed2i/optical/camera_info',self.info,qos_profile_sensor_data)
        self.create_subscription(Image,'/sim/zed2i/optical/image_rect',self.image,qos_profile_sensor_data)
        self.create_subscription(Image,'/zed2i/zed_node/depth/depth_registered',self.depth,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odometry/local',self.odom,qos_profile_sensor_data)
        self.create_timer(.1,self.tick)
        self.ready.publish(Bool(data=False))
    def publish_polygons(self):
        self.ready.publish(Bool(data=self.alignment is not None))
        if self.start_msg is not None:self.start.publish(self.start_msg)
        for ring,pub in self.polygons:
            msg=PolygonStamped();msg.header.frame_id="map";msg.header.stamp=self.get_clock().now().to_msg()
            msg.polygon.points=[Point32(x=float(x),y=float(y),z=.06) for x,y in ring]
            pub.publish(msg)
    def info(self,msg):
        self.camera=(np.array(msg.k).reshape(3,3),np.array(msg.d),msg.width,msg.height)
    def depth(self,msg):
        if self.alignment is not None and not self.get_parameter('correction_enabled').value:return
        if msg.encoding not in ('32FC1','16UC1'):
            self.get_logger().error('Unsupported registered depth encoding: '+msg.encoding,throttle_duration_sec=10.)
            return
        try:
            arr=self.bridge.imgmsg_to_cv2(msg,desired_encoding='passthrough')
            if msg.encoding=='16UC1':arr=arr.astype(np.float32)*.001
        except Exception as e:
            self.get_logger().warn('Depth conversion failed: '+str(e),throttle_duration_sec=10.)
            return
        self.depths.append((Time.from_msg(msg.header.stamp).nanoseconds,arr))
    def image(self,msg):
        if self.camera is None:return
        if self.alignment is not None and not self.get_parameter('correction_enabled').value:return
        gray=self.bridge.imgmsg_to_cv2(msg,desired_encoding='mono8')
        detections=detect(gray,self.patterns)
        if detections:
            self.get_logger().info('Visible marker IDs: '+str(sorted({i for i,_ in detections})),throttle_duration_sec=5.)
            self.pending.append((msg.header.stamp,msg.header.frame_id,detections,self.camera))
    def process(self,stamp,frame,detections,cal):
        ns=Time.from_msg(stamp).nanoseconds
        if not self.depths:return False
        depth_ns,depth=min(self.depths,key=lambda d:abs(d[0]-ns))
        if abs(depth_ns-ns)>80_000_000:return False
        K,D,w,h=cal
        if depth.shape!=(h,w):
            self.get_logger().error(f'RGB/depth registration shape mismatch: {w}x{h} vs {depth.shape}',throttle_duration_sec=10.)
            return True
        try:Toc=tf_matrix(self.buffer.lookup_transform('odom',frame,Time.from_msg(stamp)).transform)
        except TransformException:return False
        self.index+=1
        new=[]
        for ident,q in detections:
            pt=marker_depth(q,depth,K,D)
            if pt is None:
                self.get_logger().warn(f'ArUco {ident}: invalid depth at marker center',throttle_duration_sec=5.)
                continue
            # Reject an obviously background measurement via conservative
            # angular size consistency, allowing oblique viewing.
            face=self.landmarks[ident]['faces'][0]
            predicted=max(face['width_m']*K[0,0],face['height_m']*K[1,1])/pt[2]
            observed=max(np.linalg.norm(q-np.roll(q,1,axis=0),axis=1))
            if observed>predicted*1.7 or observed<predicted*.40:continue
            self.get_logger().info(f'RGB-D marker {ident}: optical depth {pt[2]:.3f} m',throttle_duration_sec=3.)
            new.append((ident,q.astype(float),Toc,K,D,self.index,ns/1e9,pt))
        if not new:return True
        if self.alignment is None:
            self.observations.extend(new)
            self.observations=deque([o for o in self.observations if ns/1e9-o[6]<=40.],maxlen=60)
            ids={o[0] for o in self.observations}
            if len(ids)<2 or len(self.observations)<4:return True
            fit=depth_fit(self.observations,self.faces)
            if fit:
                pos=(alignment_matrix(fit[0])@self.start_odom)[:2,3]
                if contains(self.main,pos):
                    self.alignment=fit[0];self.recent.clear()
                    self.cmd.publish(Twist());self.publish_tf()
                    start=PoseStamped();start.header.frame_id='map';start.header.stamp=self.scan_started.to_msg()
                    fill_pose(start.pose,alignment_matrix(self.alignment)@self.start_odom)
                    self.start_msg=start;self.start.publish(start);self.ready.publish(Bool(data=True))
                    self.get_logger().info(f'Localized RGB-D: poles {sorted(fit[1])}, metric RMS {fit[3]:.3f} m, reprojection {fit[4]:.2f} px, start ({start.pose.position.x:.3f}, {start.pose.position.y:.3f})')
            else:self.get_logger().info(f'RGB-D gathering consistent geometry: poles {sorted(ids)}, observations {len(self.observations)}',throttle_duration_sec=4.)
        elif self.get_parameter('correction_enabled').value:
            self.recent.extend(new)
            self.recent=deque([o for o in self.recent if ns/1e9-o[6]<=8.],maxlen=20)
            fit=depth_fit(self.recent,self.faces,prior=self.alignment.copy())
            # A stale or rejected older marker must not suppress the current
            # single-marker update. Use only individually supported readings.
            if fit is None:fit=depth_fit(new,self.faces,prior=self.alignment.copy())
            if fit:
                gain=.45 if len(fit[1])>=2 else .25
                delta=fit[0]-self.alignment;delta[2]=wrap(delta[2])
                self.alignment+=gain*delta;self.alignment[2]=wrap(self.alignment[2])
        return True
    def publish_tf(self):
        if self.alignment is None:return
        x,y,yaw,z=self.alignment
        t=TransformStamped();t.header.stamp=self.get_clock().now().to_msg();t.header.frame_id='map';t.child_frame_id='odom'
        t.transform.translation.x=float(x);t.transform.translation.y=float(y);t.transform.translation.z=float(z)
        t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2);self.tf.sendTransform(t)
    def tick(self):
        now=self.get_clock().now()
        if self.start_odom is None:
            try:self.start_odom=tf_matrix(self.buffer.lookup_transform('odom','base_footprint',Time()).transform)
            except TransformException:return
            self.scan_started=now
        for _ in range(len(self.pending)):
            item=self.pending.popleft()
            if (now-Time.from_msg(item[0])).nanoseconds>8e9:
                self.get_logger().warn('Dropped stale image: synchronized depth or TF unavailable',throttle_duration_sec=5.)
                continue
            if not self.process(*item):self.pending.append(item)
        if self.alignment is None:
            elapsed=(now-self.scan_started).nanoseconds/1e9
            if elapsed<self.get_parameter('scan_timeout_sec').value and self.get_parameter('scan_enabled').value:
                cmd=Twist();cmd.angular.z=self.get_parameter('scan_speed').value;self.cmd.publish(cmd)
            elif not self.scan_timeout_logged:
                self.cmd.publish(Twist());self.scan_timeout_logged=True
                self.get_logger().error('Startup scan exhausted without consistent RGB-D ArUco localization; mission not started.')
        else:self.publish_tf()
    def odom(self,msg):
        if self.alignment is None:return
        output=Odometry();output.header=msg.header;output.header.frame_id='map';output.child_frame_id=msg.child_frame_id
        fill_pose(output.pose.pose,alignment_matrix(self.alignment)@pose_matrix(msg.pose.pose))
        output.pose.covariance=msg.pose.covariance;output.twist=msg.twist
        self.filtered.publish(output)

def main():
    rclpy.init();node=Localizer()
    try:rclpy.spin(node)
    finally:
        try:node.cmd.publish(Twist())
        except Exception:pass
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
