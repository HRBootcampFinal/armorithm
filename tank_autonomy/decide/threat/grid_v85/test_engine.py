import unittest
import numpy as np
from engine import ThreatEngine, TerrainGrid, terrain, BASE
import json

def scene(slope=0):
    h = np.broadcast_to(-np.arange(300)[:,None]*slope,(300,300)).copy()
    return ThreatEngine(grid=TerrainGrid(0,0,1.,300,300,h,np.zeros_like(h,bool),'interface',
                                         fill_info={'surface':h.copy()}))

def frame(engine,d=60,yaw=0,**kwargs):
    info = dict(time=1.,playerPos=dict(x=150,y=0,z=20),
                stereoCameraLeftPos=dict(x=150,y=2.7-20*engine.grid.heights[0,0],z=20),
                stereoCameraLeftRot=dict(x=0,y=yaw,z=0))
    info['stereoCameraLeftPos']['y'] = engine.grid.heights[20,150]+2.7
    obs = dict(pos=[150,engine.grid.heights[20+int(d),150]+1.5,20+d],turret=0,turret_sigma=2)
    obs.update(kwargs)
    return engine.update(info,[1080,1920],obs)

class EngineTests(unittest.TestCase):
    def test_flat(self):
        g = frame(scene())
        self.assertAlmostEqual(g.flags['range_circle']['E']['radius_exact_m'],130.585,delta=.1)
        self.assertEqual(g.param_version,'8.5')
        self.assertTrue(g.flags['observation']['all_met'])
        self.assertEqual(g.flags['sectors']['E']['l2_half_deg'],60)
        self.assertEqual(g.flags['sectors']['E']['l1_half_deg'],4)
        self.assertEqual(g.level_at(150,20)['level'],'L1')
        self.assertEqual(g.level_at(150,220)['level'],'NONE')

    def test_dynamic(self):
        # Level platform, then falling ground. The platform permits full elevation.
        e = scene()
        e.grid.heights[:] = -.15*np.maximum(0,np.arange(300)[:,None]-36)
        e.grid.fill_info['surface'][:] = e.grid.heights
        g = frame(e,d=10)
        self.assertGreater(g.flags['range_circle']['E']['radius_exact_m'],190)
        X,Z = g.centers()
        self.assertTrue(np.any((g.lower>0)&(np.hypot(X-150,Z-30)>190)))
        self.assertTrue(np.all(g.lower[~g.layers['E']['hittable']]==0))

    def test_uniform_downhill(self):
        g = frame(scene(.08),d=10)
        X,Z = g.centers()
        distances = np.hypot(X-150,Z-30)
        farthest = distances[g.layers['E']['hittable']].max()
        # Symmetric outer centers on the 0.5 m lattice.
        np.testing.assert_array_equal(X[(distances==farthest)&g.layers['E']['hittable']&(Z==162.25)],
                                      [149.25,150.75])
        self.assertAlmostEqual(farthest,np.hypot(.75,132.25))
        self.assertAlmostEqual(g.flags['range_circle']['E']['radius_exact_m'],farthest)
        self.assertAlmostEqual(g.flags['tilt_slope']['E']['uphill_az_deg'],180)

    def test_pitch_against_normal(self):
        from src.risk_engine.zones.threat import pitch_limits
        tu = scene().tu
        az = np.array([35,125,215,305,359,0,360])
        lo,hi = pitch_limits(az,8,{'uphill_az_deg':35},tu)
        np.testing.assert_allclose(lo[[0,2]],[3,-13])
        np.testing.assert_allclose(hi[[0,2]],[18,2])
        for angles,target in [(lo,-5),(hi,10)]:
            a = np.radians(angles)
            s = np.radians(8)
            dot = np.sin(a)*np.cos(s)-np.cos(a)*np.sin(s)*np.cos(np.radians(az-35))
            np.testing.assert_allclose(np.degrees(np.arcsin(dot)),target,atol=1e-9)

    def test_53(self):
        row = next(r for r in map(json.loads,(BASE/'sample.jsonl').read_text(encoding='utf8').splitlines()) if r['n']==53)
        g = ThreatEngine().update(**row)
        self.assertEqual(g.flags['range_circle']['E']['pitch_limits_deg'],[-9.71,5.37])
        self.assertEqual(g.level.shape,(600,600))
        self.assertEqual(g.flags['own_point']['level'],'NONE')
        self.assertTrue(all(g.counts()[k]>0 for k in ['L1','L2','L3']))
        self.assertTrue(np.all(g.level[~g.layers['E']['hittable']]==0))

    def test_no_distance_split(self):
        for d in [149,150,151]:
            g = frame(scene(.06),d)
            self.assertTrue(g.flags['observation']['all_met'])
            self.assertFalse(g.flags['sectors']['E']['direction_uncertain'])
        self.assertFalse(frame(scene(),140).flags['observation']['in_own_range'])

    def test_fov(self):
        g = frame(scene(),yaw=90)
        self.assertFalse(g.flags['observation']['in_camera'])
        self.assertFalse(g.flags['sectors']['E']['direction_uncertain'])
        np.testing.assert_array_equal(g.level,frame(scene()).level)

    def test_narrow_l1(self):
        for d in [30,60]:
            g=frame(scene(),d,turret_sigma=.2)
            self.assertEqual(g.flags['own_point']['level'],'L1')
            self.assertEqual(g.flags['own_cell']['level'],'L1')
            self.assertEqual(g.flags['sectors']['E']['l1_half_deg'],.4)

    def test_own_is_not_cell(self):
        for cell in [1.,2.]:
            e=scene()
            e.cfg['zones']['cell_m']=cell
            ax=np.arange(cell/2,300,cell)
            e.X,e.Z=np.meshgrid(ax,ax)
            g=frame(e,60,turret=-.6,turret_sigma=.2)
            self.assertEqual(g.flags['own_cell']['level'],'L1')
            self.assertEqual(g.flags['own_point']['level'],'L2')

    def test_hourglass(self):
        for yaw in [0,90]:
            g=frame(scene(),yaw=yaw,turret=None)
            self.assertTrue(g.flags['observation']['axis_assumed'])
            self.assertTrue(g.flags['sectors']['E']['center_is_assumed'])
            self.assertEqual(g.level_at(150,140)['level'],'L1')
            g=frame(scene(),yaw=yaw,turret=90,muzzle_status='AXIS_ONLY')
            self.assertFalse(g.flags['observation']['axis_assumed'])
            self.assertEqual(g.level_at(90,80)['level'],'L1')
            self.assertEqual(g.level_at(210,80)['level'],'L1')

    def test_unusable(self):
        for kw in [dict(turret=float('nan')),dict(turret_sigma=float('inf')),
                   dict(turret_sigma=-1),dict(turret=None,turret_sigma=None)]:
            self.assertEqual(frame(scene(),**kw).flags['own_point']['level'],'J_HOLD')

    def test_sector_wrap(self):
        from src.risk_engine.zones.threat import sector_overlap
        dx,dz=np.array([.5,2.,0.]),np.array([60.,60.,-60.])
        brg=np.degrees(np.arctan2(dx,dz))%360
        np.testing.assert_array_equal(sector_overlap(dx,dz,brg,359.9,.15,1),[True,False,False])

    def test_wall(self):
        e = scene()
        e.grid.fill_info['surface'][50:55,:] = 12
        g = frame(e)
        self.assertFalse(g.flags['observation']['clear_los'])
        self.assertEqual(g.level_at(150,20)['level'],'NONE')
        self.assertEqual(g.flags['own_point']['level'],'NONE')
        self.assertAlmostEqual(g.flags['range_circle']['E']['radius_m'],130.585,delta=.1)

    def test_missing(self):
        g = frame(scene(),pos=None)
        self.assertEqual(g.counts()['J_HOLD'],g.level.size)
        self.assertFalse(g.flags['observation']['all_met'])

    def test_prediction(self):
        g = frame(scene(),state='PREDICTED',turret=None,pos_cov=[1,0,1])
        self.assertTrue(g.flags['sectors']['E']['center_is_assumed'])
        self.assertEqual(g.flags['sectors']['E']['center_deg'],180)
        self.assertFalse(g.flags['observation']['all_met'])

    def test_release(self):
        for name in ['shortdist','longdist']:
            e = ThreatEngine(name)
            self.assertAlmostEqual(e.grid.cell_m*e.grid.nx,300)
            self.assertAlmostEqual(e.grid.heights[int(60/e.grid.cell_m),int(110/e.grid.cell_m)],9.42,delta=.5)
            g = e.update(**json.loads((BASE/'sample.jsonl').read_text().splitlines()[0]))
            self.assertGreater(g.counts()['L1'],0)
            self.assertAlmostEqual(g.flags['sectors']['E']['center_deg'],254.21,delta=.1)

if __name__=='__main__':
    unittest.main()
