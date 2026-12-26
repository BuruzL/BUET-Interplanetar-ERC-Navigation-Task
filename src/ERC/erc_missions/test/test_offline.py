"""Offline unit/integration checks, no ROS or Gazebo required."""
import json,sys,unittest,tempfile
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'scripts'))
from erc_geometry import *
from aruco_math import candidate,consensus,dist
from plot_routes import metrics,render
from mesh_to_polygon import extract
CFG=ROOT/'config'

def fixture():
    w=yaml.safe_load((CFG/'waypoints.yaml').read_text())['waypoints']
    goals=[(a['name'],np.array([a['x'],a['y']])) for a in w]+[('START',np.array([0.,0.]))]
    pos=np.array([0.,0.]);t=10.;plans=[];est=[];truth=[]
    ev=[dict(event='localized_start',xy=[0.,0.],t=t,started_at=t),dict(event='mission_start',t=t)]
    for i,(name,dst) in enumerate(goals):
        x=np.linspace(pos,dst,100);time=np.linspace(t+.01,t+50,100)
        e=x+.04*np.sin(np.linspace(0,np.pi,100))[:,None]*np.array([1.,-1.])
        target=dst.tolist()
        common=dict(seq=i+1,name=name,target=target,requested=target,leg_index=i,attempt=0,recovery=False)
        ev.append(dict(event='leg_start',t=t,**common))
        plans.append((t+.1,x));plans.append((t+5.,x+1.0))
        est.extend(np.c_[time,e]);truth.extend(np.c_[time,x])
        t+=49.9
        ev.append(dict(event='leg_end',t=t,status='succeeded',estimated_xy=target,**common))
        t+=.1;pos=dst
    ev.append(dict(event='mission_end',status='synthetic_fixture',t=t))
    return plans,np.array(est),np.array(truth),ev,w

class TestERC(unittest.TestCase):
    def setUp(self):self.main,self.safe=load_boundary(CFG/'erc_yard_boundary.json')
    def test_real_irregular_outline(self):
        self.assertGreater(len(self.main),4)
        bounds=np.prod(self.main.max(0)-self.main.min(0))
        self.assertLess(area(self.main),.85*bounds)
        self.assertGreater(area(self.safe),0)
        for q in self.safe:
            self.assertTrue(contains(self.main,q))
            self.assertGreaterEqual(distance_to_edges(self.main,q)[0],.80-1e-6)
        # Source mesh and config must agree (up to ring starting index).
        v,f=obj_read(ROOT/'models/erc_yard/meshes/collision.obj')
        q=mesh_boundary(v,f)
        self.assertAlmostEqual(area(q),area(self.main),places=4)
    def test_rotation_scale_math(self):
        T=pose_matrix([3.,4.,1.,0.,0.,np.pi/2])
        q=(T@np.array([2.,0.,0.,1.]))[:3]
        np.testing.assert_allclose(q,[3.,6.,1.],atol=1e-9)
    def test_waypoints_and_clamps(self):
        w=yaml.safe_load((CFG/'waypoints.yaml').read_text())['waypoints']
        for x in w:self.assertTrue(contains(self.safe,[x['x'],x['y']]))
        for x in [[-30.,-30.],[0.,35.],[20.,15.],[-9.,0.],[30.,40.]]:
            q=inside_goal(self.safe,x,.15)
            self.assertTrue(contains(self.safe,q));self.assertGreaterEqual(distance_to_edges(self.safe,q)[0],.15-1e-9)
    def test_mask(self):
        a=np.asarray(Image.open(CFG/'erc_keepout.pgm'))
        self.assertEqual(set(np.unique(a)),{0,4,255})
        m=yaml.safe_load((CFG/'erc_keepout.yaml').read_text())
        def sample(x,y):
            i=int((x-m['origin'][0])/m['resolution']);j=int((y-m['origin'][1])/m['resolution'])
            return a[a.shape[0]-1-j,i]
        self.assertEqual(sample(0,0),255);self.assertEqual(sample(-12,0),0);self.assertEqual(sample(0,33),0)
        self.assertTrue(np.count_nonzero(a==4)>100)
    def test_landmarks(self):
        l=json.loads((CFG/'aruco_landmarks.json').read_text())['landmarks']
        self.assertEqual([x['id'] for x in l],list(range(17,32)))
        codes=set()
        for x in l:
            self.assertEqual(len(x['faces']),4)
            for k in range(4):
                key=tuple(np.rot90(x['bits'],k).ravel());self.assertNotIn(key,codes);codes.add(key)
            for f in x['faces']:
                R=np.array(f['map_T_marker'])[:3,:3];np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-8)
                self.assertAlmostEqual(np.linalg.det(R),1.,places=6)
    def test_localization_math(self):
        m=se2([2.,6.,1.2]);o=pose_matrix([1.,-2.,.64,0.,0.,.3]);tag=pose_matrix([11.,7.,.3,0.,0.,-.8])
        cam=np.linalg.inv(m@o)@tag
        np.testing.assert_allclose(candidate(tag,cam,o),[2.,6.,1.2],atol=1e-8)
        correct=np.array([2.,6.,1.2]);wrong1=np.array([-5.,6.,-.2]);wrong2=np.array([8.,1.,-.2])
        groups=[(1,17,[correct,wrong1]),(2,18,[correct+.01,wrong2]),(3,18,[correct-.01,wrong2])]
        best,alt=consensus(groups)
        self.assertEqual(best[0][0],2);self.assertLess(dist(best[1],correct)[0],.05)
    def test_nav_config(self):
        d=yaml.safe_load((CFG/'nav2_erc.yaml').read_text())
        for k in ('local_costmap','global_costmap'):
            p=d[k][k]['ros__parameters'];self.assertIn('keepout_filter',p['filters']);self.assertNotIn('static_layer',p['plugins']);self.assertIn('ground_consistency',p['plugins'])
    def test_report(self):
        plans,est,truth,ev,w=fixture()
        rows,routes,s,_,_,_=metrics(plans,est,truth,ev,self.main,w)
        self.assertEqual(len(rows),5);self.assertEqual(s['waypoints_within_0_5m'],4)
        self.assertTrue(s['return_within_0_5m']);self.assertLess(s['localization_rms_m'],.1)
        self.assertTrue(all(x['max_gap']<.1 for x in rows))
        with tempfile.TemporaryDirectory() as folder:
            out=Path(folder)/'routes.pdf';render(out,plans,est,truth,ev,CFG/'erc_yard_boundary.json',CFG/'aruco_landmarks.json',CFG/'waypoints.yaml',fixture=True)
            self.assertTrue(out.read_bytes().startswith(b'%PDF'))

if __name__=='__main__':unittest.main(verbosity=2)
