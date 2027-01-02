"""Collision checks specific to Tank Challenge's discrete height maps."""
import unittest
import json
import numpy as np
from test_engine import scene,frame
from engine import BASE,ThreatEngine
from src.risk_engine.zones.los import Terrain
from src.risk_engine.zones.trajectory import collisions,GROUND,OBJECT


class TrajectoryTests(unittest.TestCase):
    def test_clear_los_but_blocked_before_target(self):
        for is_ground in (False,True):
            e=scene()
            e.grid.fill_info['surface'][22,:]=1.2
            if is_ground:
                e.grid.heights[22,:]=1.2
            g=frame(e,130)
            p=g.flags['own_point']
            self.assertEqual(p['level'],'NONE')
            self.assertEqual(p['trajectory']['terrain' if is_ground else 'obstacle'],1)
            lay=g.layers['E']
            idx=g.ij(150,20)
            self.assertTrue(lay['visible'][idx] and lay['hittable'][idx])
            self.assertEqual(lay['trajectory_collision'][idx],GROUND if is_ground else OBJECT)
            self.assertEqual(g.level[idx],0)
            self.assertEqual(g.upper[idx],0)

    def test_some_paths_still_clear(self):
        e=scene()
        e.grid.fill_info['surface'][21,:]=1.1
        # Lower part of the target is screened. Upper part remains reachable.
        g=frame(e,60)
        self.assertEqual(g.flags['own_point']['level'],'L1')
        self.assertEqual(g.flags['own_point']['trajectory']['excluded'],0)

    def test_exact_boundary_entry_and_corner(self):
        h=np.zeros((10,10))
        ter=Terrain(h,h.astype(bool),0,0,1)
        ter.surface=h.copy()
        ter.surface[3,4]=6
        def check(x,z,tx,tz):
            return collisions(ter,x,z,2.7,np.array([tx]),np.array([tz]),np.array([0.]),57.9,9.81)[0]
        self.assertEqual(check(4.,4.,4.,1.),OBJECT)
        self.assertEqual(check(4.,4.,3.,1.),0)
        self.assertEqual(check(1.,1.,8.,8.),0)
        self.assertEqual(check(1.,1.,8.0001,8.),OBJECT)
        self.assertEqual(check(8.0001,8.,1.,1.),OBJECT)

    def test_against_independent_interval_check(self):
        rng=np.random.default_rng(84)
        for cell in [.5,1.]:
            h=rng.uniform(0,2,(30,30))
            ter=Terrain(h,h.astype(bool)&False,0,0,cell)
            ter.surface=h+rng.uniform(0,1.1,h.shape)
            sx,sz=12*cell,14.25*cell
            x,z=rng.uniform(0,30*cell,(2,250))
            slopes=rng.uniform(-.16,.3,len(x))
            got=collisions(ter,sx,sz,2.7,x,z,slopes,57.9,9.81)
            edges=cell*np.arange(1,30)
            for n,(tx,tz,s) in enumerate(zip(x,z,slopes)):
                dx,dz=tx-sx,tz-sz
                ts=np.r_[0.,1.,(edges-sx)/dx,(edges-sz)/dz]
                t=np.unique(ts[(ts>=0)&(ts<=1)])
                mid=(t[1:]+t[:-1])/2
                i,j,_=ter.idx(sx+dx*mid,sz+dz*mid)
                r=np.hypot(dx,dz)*t
                y=2.7+s*r-9.81*r*r*(1+s*s)/(2*57.9**2)
                min_y=np.minimum(y[1:],y[:-1])
                hits=np.flatnonzero(min_y<=ter.surface[i,j])
                want=0
                if len(hits):
                    k=hits[0]
                    want=GROUND if min_y[k]<=h[i[k],j[k]] else OBJECT
                self.assertEqual(got[n],want)

    def test_no_spurious_exclusion_if_trajectory_unknown(self):
        e=scene()
        e.cfg['zones']['muzzle_speed_m_s']=None
        g=frame(e,60,state='PREDICTED')
        self.assertEqual(g.flags['trajectory']['E']['checked'],0)
        self.assertEqual(g.flags['own_point']['level'],'L1')

    def test_sample_masks(self):
        e=ThreatEngine()
        row=json.loads((BASE/'sample.jsonl').read_text(encoding='utf8').splitlines()[-1])
        g=e.update(**row)
        lay=g.layers['E']
        checked=lay['trajectory_checked']
        blocked=lay['trajectory_collision']>0
        np.testing.assert_array_equal(checked,lay['visible']&lay['hittable'])
        np.testing.assert_array_equal(g.level>0,checked&~blocked)
        self.assertEqual(int(blocked.sum()),472)
        self.assertEqual(g.flags['trajectory']['E']['excluded'],472)

