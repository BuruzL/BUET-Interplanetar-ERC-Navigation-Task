#!/usr/bin/env python3
"""Autonomous ERC waypoint action client, timeout/retry and band recovery."""
import json,math,time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry,OccupancyGrid
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from erc_geometry import load_boundary,contains,inside_goal,distance_to_edges,nearest_feasible_goal

def yaw_quaternion(q):
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    return math.sin(yaw/2),math.cos(yaw/2)

class Mission(Node):
    def __init__(self):
        super().__init__('erc_mission')
        self.declare_parameter('waypoints_file','');self.declare_parameter('boundary_file','')
        self.declare_parameter('startup_timeout_sec',300.)
        self.declare_parameter('clamp_inset_m',.30)
        self.declare_parameter('clamp_retry_inset_m',.60)
        self.declare_parameter('clamp_stall_sec',22.)
        self.declare_parameter('clamp_exclude_radius_m',.85)
        c=yaml.safe_load(open(self.get_parameter('waypoints_file').value))
        if c['frame_id']!='map':raise ValueError('Waypoints must be map frame')
        self.goals=c['waypoints']; self.leg_timeout=c['leg_timeout_sec'];self.retries=c['retries'];self.limit=c['mission_timeout_sec']
        self.main,self.safe=load_boundary(self.get_parameter('boundary_file').value)
        self.action=ActionClient(self,NavigateToPose,'navigate_to_pose')
        latched=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.events=self.create_publisher(String,'/erc/mission_events',latched)
        self.create_subscription(PoseStamped,'/erc/start_pose',self.start,latched)
        self.create_subscription(Odometry,'/odometry/filtered',self.odometry,qos_profile_sensor_data)
        self.pose=None;self.started=None;self.start_time=self.now();self.index=0;self.attempt=0
        self.goal_handle=None;self.send_future=None;self.result_future=None;self.cancel_future=None
        self.recovery=False;self.cancel_reason=None;self.active=None;self.seq=0;self.done=False
        self.timeout_at=None;self.last_pose_time=None;self.last_poly=-1.;self.ready=False;self.skipped=0;self.costmaps=set();self.lifecycle=self.create_client(GetState,"/bt_navigator/get_state");self.lifecycle_future=None
        self.live_grids={}
        self.failed_clamps=[]
        self.recovery_failures=[]
        self.recovery_required=False
        self.best_goal_distance=float('inf')
        self.last_goal_progress=0.
        self.last_clamp_wait=-100.
        self.next_clamp_search=0.
        for topic in ('/global_costmap/costmap','/local_costmap/costmap','/erc/keepout_mask'):
            self.create_subscription(OccupancyGrid,topic,lambda msg,t=topic:self.on_costmap(t,msg),latched)
        self.create_timer(.2,self.tick)
    def now(self):return self.get_clock().now().nanoseconds/1e9
    def event(self,kind,**kw):
        d=dict(event=kind,t=self.now(),**kw)
        self.events.publish(String(data=json.dumps(d)));self.get_logger().info(json.dumps(d))
    def odometry(self,msg):
        if msg.header.frame_id=='map':
            self.pose=msg.pose.pose;self.last_pose_time=self.now()
    def start(self,msg):
        if self.ready:return
        p=msg.pose
        qz,qw=yaw_quaternion(p.orientation)
        self.goals.append(dict(name='START',x=p.position.x,y=p.position.y,qz=qz,qw=qw))
        self.ready=True
        self.scan_time=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.event('localized_start',xy=[p.position.x,p.position.y],started_at=self.scan_time)
    def on_costmap(self,topic,msg):
        if msg.header.frame_id != 'map':
            return
        self.costmaps.add(topic)
        if topic != '/erc/keepout_mask':
            self.live_grids[topic]=(self.now(),msg)

    def grid_data(self,msg):
        q=msg.info.origin.orientation
        if abs(q.x)+abs(q.y)+abs(q.z)>1e-6 or abs(abs(q.w)-1.)>1e-6:
            raise ValueError('Expected map-aligned costmaps')
        return (np.asarray(msg.data,dtype=np.int16).reshape(msg.info.height,msg.info.width),
                np.array([msg.info.origin.position.x,msg.info.origin.position.y]),float(msg.info.resolution))

    def clamp_candidate(self,original,recovery):
        now=self.now()
        global_entry=self.live_grids.get('/global_costmap/costmap')
        if global_entry is None or now-global_entry[0]>4.:
            return None
        grid,origin,res=self.grid_data(global_entry[1])
        grid=grid.copy()
        local_entry=self.live_grids.get('/local_costmap/costmap')
        if local_entry is not None and now-local_entry[0]<=3.:
            local,lo,lr=self.grid_data(local_entry[1])
            # Project the rolling local grid onto global cell centres.
            # Preserve known local obstacles even when the global map lags.
            ix=np.floor((origin[0]+(np.arange(grid.shape[1])+.5)*res-lo[0])/lr).astype(int)
            iy=np.floor((origin[1]+(np.arange(grid.shape[0])+.5)*res-lo[1])/lr).astype(int)
            xs=np.flatnonzero((ix>=0)&(ix<local.shape[1]))
            ys=np.flatnonzero((iy>=0)&(iy<local.shape[0]))
            if len(xs) and len(ys):
                view=np.ix_(ys,xs)
                grid[view]=np.maximum(grid[view], local[np.ix_(iy[ys],ix[xs])])
        excluded=self.recovery_failures if recovery else self.failed_clamps
        inset=float(self.get_parameter('clamp_retry_inset_m' if excluded else 'clamp_inset_m').value)
        # A 0.90 m inward target gives margin for the 0.40 m
        # recovery acceptance gate before restarting a normal leg.
        if recovery:inset=max(inset,.90)
        pos=[self.pose.position.x,self.pose.position.y]
        return nearest_feasible_goal(self.main,self.safe,original,pos,grid,origin,res,
                  inset=inset,excluded=excluded,
                  exclude_radius=float(self.get_parameter('clamp_exclude_radius_m').value))

    def dispatch(self,g,recovery=False):
        original=np.array([g['x'],g['y']])
        # Normal in-yard competition waypoints retain their exact positions
        # and orientations; only boundary clamps/recovery use live costs.
        clamped=recovery or not contains(self.safe,original)
        if clamped:
            now=self.now()
            if now < self.next_clamp_search:return
            self.next_clamp_search=now+1.
            xy=self.clamp_candidate(original,recovery)
            if xy is None:
                if now-self.last_clamp_wait>=5.:
                    self.event('clamp_waiting_for_feasible_goal',name=g['name'],requested=original.tolist())
                    self.last_clamp_wait=now
                return
            self.event('goal_clamped',name=g['name'],requested=original.tolist(),target=xy.tolist(),
                       selection='nearest_live_costmap_feasible',attempt=self.attempt,recovery=recovery)
        else:xy=original
        msg=NavigateToPose.Goal();msg.pose.header.frame_id='map';msg.pose.header.stamp=self.get_clock().now().to_msg()
        msg.pose.pose.position.x=float(xy[0]);msg.pose.pose.position.y=float(xy[1])
        qz,qw=g['qz'],g['qw'];norm=math.hypot(qz,qw)
        if norm<1e-6:qz,qw,norm=0.,1.,1.
        msg.pose.pose.orientation.z=float(qz/norm);msg.pose.pose.orientation.w=float(qw/norm)
        self.seq+=1; self.recovery=recovery;self.active=dict(seq=self.seq,name=g['name'],target=xy.tolist(),requested=original.tolist(),leg_index=self.index,attempt=self.attempt,recovery=recovery)
        self.event('leg_start',**self.active)
        self.best_goal_distance=float('inf');self.last_goal_progress=self.now()
        self.timeout_at=self.now()+(60 if recovery else self.leg_timeout)
        self.send_future=self.action.send_goal_async(msg)
        self.cancel_reason=None
    def cancel(self,reason):
        if self.cancel_reason is not None:return
        self.cancel_reason=reason
        if self.goal_handle is not None:self.cancel_future=self.goal_handle.cancel_goal_async()
    def finish_leg(self,status):
        active=self.active; reason=self.cancel_reason
        if self.pose is not None:xy=[self.pose.position.x,self.pose.position.y]
        else:xy=None
        self.event('leg_end',**active,status=status if reason is None else reason,estimated_xy=xy)
        self.send_future=self.result_future=self.goal_handle=self.cancel_future=None;self.active=None;self.cancel_reason=None
        if reason=='mission_timeout':self.finish('mission_timeout');return
        if reason=='boundary_recovery':return
        success=(status=='succeeded' and reason is None)
        if not success and (active['recovery'] or np.linalg.norm(np.array(active['target'])-active['requested'])>1e-5):
            (self.recovery_failures if active['recovery'] else self.failed_clamps).append(active['target'])
            self.event('clamp_candidate_failed',name=active['name'],target=active['target'],reason=reason or status)
        if success and active['recovery']:
            self.recovery_failures.clear()
        if self.recovery:
            self.recovery=False
            # Recovery is repeated automatically if still outside the safety
            # polygon; it never consumes the waypoint's retry budget.
            return
        if status=='succeeded' and reason is None:
            self.index+=1;self.attempt=0;self.failed_clamps.clear()
        elif self.attempt<self.retries:self.attempt+=1
        else:
            self.skipped+=1
            self.event('waypoint_skipped',name=active['name'],leg_index=self.index)
            self.index+=1;self.attempt=0;self.failed_clamps.clear()
    def finish(self,status):
        self.event('mission_end',status=status);self.done=True
    def tick(self):
        now=self.now()
        if self.done:return
        if self.started is None:
            if now-self.start_time>self.get_parameter('startup_timeout_sec').value:self.finish('startup_timeout');return
            if not self.ready or self.pose is None or not self.action.server_is_ready() or len(self.costmaps)!=3:return
            if not self.lifecycle.service_is_ready():return
            if self.lifecycle_future is None:
                self.lifecycle_future=self.lifecycle.call_async(GetState.Request());return
            if not self.lifecycle_future.done():return
            active=self.lifecycle_future.result().current_state.label=='active'
            self.lifecycle_future=None
            if not active:return
            # Costmaps and filter must be active before sending any Nav2 goal.
            self.started=self.scan_time;self.event('mission_start')
        if self.send_future is not None and self.goal_handle is None:
            if not self.send_future.done():
                # Mark timeout; cancellation is issued once goal handle arrives.
                if now>=self.timeout_at or now-self.started>=self.limit:self.cancel_reason='mission_timeout' if now-self.started>=self.limit else 'timeout'
                return
            try:self.goal_handle=self.send_future.result()
            except Exception:self.finish_leg('send_failed');return
            if not self.goal_handle.accepted:self.finish_leg('rejected');return
            self.result_future=self.goal_handle.get_result_async()
            if self.cancel_reason:self.cancel_future=self.goal_handle.cancel_goal_async()
        if self.active is not None:
            if self.result_future is not None and self.result_future.done():
                try:s=self.result_future.result().status
                except Exception:s=GoalStatus.STATUS_ABORTED
                reached=(s==GoalStatus.STATUS_SUCCEEDED and self.pose is not None and
                         np.linalg.norm(np.array([self.pose.position.x,self.pose.position.y])-self.active['target'])<=.4)
                self.finish_leg('succeeded' if reached else 'failed');return
            if now-self.started>=self.limit:self.cancel('mission_timeout')
            elif now>=self.timeout_at:self.cancel('timeout')
            elif not self.recovery and self.pose is not None and not contains(self.safe,[self.pose.position.x,self.pose.position.y]):
                self.recovery_required=True
                self.cancel('boundary_recovery')
            elif self.pose is not None and self.cancel_reason is None and (
                    self.active['recovery'] or np.linalg.norm(np.array(self.active['target'])-self.active['requested'])>1e-5):
                # Stronger watchdog only for moved goals. Leave competition
                # waypoint timing/tolerances and Nav2 collision checks intact.
                d=float(np.linalg.norm(np.array([self.pose.position.x,self.pose.position.y])-self.active['target']))
                if d < self.best_goal_distance-.12:
                    self.best_goal_distance=d;self.last_goal_progress=now
                if d<=2.5 and now-self.last_goal_progress>=float(self.get_parameter('clamp_stall_sec').value):
                    self.event('clamp_stalled',name=self.active['name'],target=self.active['target'],distance=d)
                    self.cancel('clamp_stalled')
            return
        if now-self.started>=self.limit:self.finish('mission_timeout');return
        if self.index>=len(self.goals):self.finish('completed_with_skips' if self.skipped else 'completed');return
        if self.pose is None or now-self.last_pose_time>2.0:return
        x,y=self.pose.position.x,self.pose.position.y
        # Latch recovery until the estimated center is well inside.
        # Do not restart an edge-hugging leg immediately after crossing
        # the polygon by a few centimetres.
        xy=np.array([x,y])
        inside=contains(self.safe,xy)
        if not inside:self.recovery_required=True
        if self.recovery_required:
            clearance=distance_to_edges(self.safe,xy)[0] if inside else 0.
            if clearance>=.35:
                self.recovery_required=False
                self.recovery_failures.clear()
                self.event('boundary_recovery_cleared',xy=xy.tolist(),clearance_m=clearance)
            else:
                qz,qw=yaw_quaternion(self.pose.orientation)
                self.dispatch(dict(name='RECOVERY',x=x,y=y,qz=qz,qw=qw),True)
                return
        self.recovery_failures.clear()
        self.dispatch(self.goals[self.index])

def main():
    rclpy.init();n=Mission()
    try:
        while rclpy.ok() and not n.done:rclpy.spin_once(n,timeout_sec=.2)
        # Give DDS time to deliver the terminal event before launch shuts down the recorder.
        deadline=time.monotonic()+1.0
        while rclpy.ok() and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.1)
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
