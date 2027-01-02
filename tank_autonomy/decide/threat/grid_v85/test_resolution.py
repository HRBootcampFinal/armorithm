import unittest
import numpy as np
from engine import BASE, ThreatEngine

class ResolutionTests(unittest.TestCase):
    def test_centers_and_extent(self):
        for name in ('shortdist','longdist'):
            e=ThreatEngine(name)
            self.assertEqual(e.cfg['zones']['cell_m'],0.5)
            self.assertEqual(e.grid.cell_m,0.5)
            self.assertEqual(e.grid.heights.shape,(600,600))
            self.assertEqual(e.X.shape,e.grid.heights.shape)
            self.assertEqual(e.Z.shape,e.grid.heights.shape)
            np.testing.assert_array_equal(e.X[0],np.arange(.25,300,.5))
            np.testing.assert_array_equal(e.Z[:,0],np.arange(.25,300,.5))
            self.assertEqual((e.X[120,220],e.Z[120,220]),(110.25,60.25))

    def test_longdist_source(self):
        d=BASE/'data/dsm_05m_longdist'
        dem,dsm=(np.load(d/(k+'.npy')) for k in ('dem','dsm'))
        grid=ThreatEngine('longdist').grid
        np.testing.assert_array_equal(grid.heights,dem)
        valid=grid.fill_info['coverage']
        self.assertEqual((~valid).sum(),124)
        np.testing.assert_array_equal(valid,np.isfinite(dsm))
        np.testing.assert_array_equal(grid.fill_info['surface'],np.fmax(dem,dsm))
