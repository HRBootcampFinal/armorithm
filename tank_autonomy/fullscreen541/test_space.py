import tempfile,unittest
from unittest.mock import patch
from pathlib import Path
from space_input import Edge
import recorder,zone

class Fake(recorder.Session):
    scenario='close_noaim'
    expected='NEAR'
    def connection(self,t):return 'ACTIVE'
    def record_frame(self,*args):pass

class Test(unittest.TestCase):
    def test_keys(self):
        e=Edge()
        self.assertEqual([e.sample(True,x) for x in [False,True,True,True,False,True]],[False,True,False,False,False,True])
        self.assertFalse(e.sample(False))
        self.assertFalse(e.sample(True,True))
        self.assertFalse(e.sample(True,False))
        self.assertTrue(e.sample(True,True))
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.folder=self.root/'run_trial'
        self.s=Fake(self.folder,'TEST','Simulation',.5,'test')
        self.addCleanup(self.s.close)
        self.t=100
        clock=patch.object(recorder.time,'perf_counter',lambda:self.t)
        clock.start()
        self.addCleanup(clock.stop)
        self.s.receive('/init',None)
        self.frame(1)
        self.frame(2)
    def frame(self,i):
        self.s.receive('/info',dict(time=i,playerPos=dict(x=5,y=10,z=8),enemyPos=dict(x=5,y=10,z=108),**dict.fromkeys(recorder.ANGLES,1)))
    def hit(self):
        self.s.receive('/update_bullet',dict(x=5,y=9,z=94,hit='terrain'))
    def test_pair(self):
        self.assertTrue(self.s.mark())
        self.t+=.5
        self.frame(3)
        self.hit()
        self.t+=.1
        self.assertTrue(self.s.mark())
        self.frame(4)
        self.hit()
        self.assertEqual([r['snapshot_time'] for r in zone.read(self.folder/'marks.csv')],['2','3'])
        with patch.multiple(zone,LOGS=self.root,REVIEW=self.root/'review.csv'):
            zone.scan(True)
            self.assertEqual([r['source'] for r in zone.read(zone.REVIEW)],['MARK','MARK'])
    def test_overlap(self):
        self.s.mark()
        self.t+=.1
        self.assertFalse(self.s.mark())
        self.hit()
        self.assertEqual(zone.read(self.folder/'events.csv')[0]['association'],'AMBIGUOUS')
        self.assertEqual(len(zone.read(self.folder/'marks.csv')),2)
        self.t+=7
        self.frame(3)
        self.assertTrue(self.s.mark())
    def test_reset(self):
        self.s.mark()
        self.s.receive('/init',None)
        self.hit()
        self.assertEqual(zone.read(self.folder/'events.csv')[0]['association'],'UNLINKED')
    def test_timeout(self):
        self.s.mark()
        self.t+=7
        self.hit()
        self.assertEqual(zone.read(self.folder/'events.csv')[0]['association'],'UNLINKED')
if __name__=='__main__':unittest.main()
