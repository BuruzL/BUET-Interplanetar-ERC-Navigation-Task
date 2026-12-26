"""Offline tests for adaptive boundary clamps; no ROS or Gazebo required."""
import unittest,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from erc_geometry import nearest_feasible_goal,contains,distance_to_edges,load_boundary,path
from plot_routes import metrics

class TestAdaptiveClamp(unittest.TestCase):
    def setUp(self):
        self.main=np.array([[0.,0.],[10.,0.],[10.,10.],[0.,10.]])
        self.safe=np.array([[1.,1.],[9.,1.],[9.,9.],[1.,9.]])
        self.origin=np.array([0.,0.]);self.res=.1
        self.x,self.y=np.meshgrid((np.arange(100)+.5)*.1,(np.arange(100)+.5)*.1)
        self.grid=np.full(self.x.shape,97)
        self.grid[(self.x>1)&(self.x<9)&(self.y>1)&(self.y<9)]=0
        self.goal=[12.,5.];self.robot=[3.,5.]
    def select(self,**kwargs):
        return nearest_feasible_goal(self.main,self.safe,self.goal,self.robot,self.grid,self.origin,self.res,**kwargs)
    def test_nearest_valid(self):
        q=self.select()
        self.assertTrue(contains(self.safe,q))
        self.assertGreaterEqual(distance_to_edges(self.safe,q)[0],.3)
        self.assertAlmostEqual(q[0],8.65)
        self.assertLess(abs(q[1]-5),.11)
    def test_obstacle_and_distinct_retry(self):
        a=self.select()
        self.grid[(self.x-a[0])**2+(self.y-a[1])**2<.5**2]=100
        b=self.select()
        self.assertGreater(np.linalg.norm(b-a),1.)
        c=self.select(inset=.6,excluded=[b])
        self.assertGreaterEqual(np.linalg.norm(c-b),.85)
        self.assertGreaterEqual(distance_to_edges(self.safe,c)[0],.6)
    def test_reachable_component(self):
        self.grid[(self.x>5.0)&(self.x<5.3)]=100
        q=self.select()
        self.assertLess(q[0],5.)
    def test_band_recovery(self):
        self.robot=[.5,5.]
        self.goal=self.robot
        q=self.select(inset=.45)
        self.assertGreaterEqual(q[0],1.45)
        self.assertTrue(contains(self.safe,q))
    def test_no_candidate(self):
        self.grid[:]=100
        self.assertIsNone(self.select())
    def test_actual_notch_geometry(self):
        m,s=load_boundary(ROOT/'config/erc_yard_boundary.json')
        o=np.array([-13.3,-7.3]);res=.1
        x,y=np.meshgrid(o[0]+(np.arange(340)+.5)*res,o[1]+(np.arange(480)+.5)*res)
        pts=np.c_[x.ravel(),y.ravel()]
        grid=np.full(x.shape,100)
        grid[path(m).contains_points(pts).reshape(grid.shape)]=97
        grid[path(s).contains_points(pts).reshape(grid.shape)]=0
        goal=[0.,34.];robot=[11.,34.]
        old=np.array([-1.4578552855558997,27.747395462385317])
        grid[(x-old[0])**2+(y-old[1])**2<.45**2]=100
        a=nearest_feasible_goal(m,s,goal,robot,grid,o,res)
        b=nearest_feasible_goal(m,s,goal,robot,grid,o,res,inset=.6,excluded=[a])
        self.assertTrue(contains(s,a) and contains(s,b))
        self.assertGreater(np.linalg.norm(a-old),1.)
        self.assertGreaterEqual(np.linalg.norm(a-b),.85)
    def test_clamped_report(self):
        events=[dict(event='localized_start',xy=[3.,5.],t=1.,started_at=1.),
                dict(event='mission_start',t=1.)]
        common=dict(seq=1,name='OFF',target=[8.,5.],requested=[12.,5.],leg_index=0,attempt=0,recovery=False)
        events += [dict(event='leg_start',t=1.,**common),dict(event='leg_end',t=2.,status='succeeded',**common),
                   dict(event='mission_end',t=2.,status='completed')]
        poses=np.array([[1.,3.,5.],[2.,8.1,5.]])
        rows,_,summary,*_=metrics([(1.1,np.array([[3.,5.],[8.,5.]]))],
                                   poses,poses,events,self.main,[dict(name='OFF',x=12.,y=5.)],self.safe)
        self.assertAlmostEqual(rows[0]['error_true'],.1)
        self.assertAlmostEqual(rows[0]['error_true_requested'],3.9)
        self.assertEqual(summary['actual_targets_within_0_5m'],1)
        self.assertEqual(summary['waypoints_within_0_5m'],0)
        self.assertAlmostEqual(summary['clamped_goals'][0]['attempts'][0]['true_end_error_m'],.1)

if __name__=='__main__':unittest.main(verbosity=2)
