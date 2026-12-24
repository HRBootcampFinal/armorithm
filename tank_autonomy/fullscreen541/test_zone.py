import tempfile,unittest,json,math
from pathlib import Path
from unittest.mock import patch
import zone as z
class Test(unittest.TestCase):
    def test_boundaries(self):
        self.assertEqual([z.band(x) for x in [0,1,79.99,80,149.99,150]],[None,'near','near','mid','mid',None])
    def test_episodes(self):
        t=('a',1,[1,0,1],[5,0,5])
        self.assertEqual(z.cells([t]*20,'near')[0]['n'],1)
    def test_rotation(self):
        self.assertAlmostEqual(z.project({'a':[1,0,1,0],'c':[1,0,5]},[20,0,10,90])[0],24)
    def test_health(self):
        pools=dict(near=[],mid=[])
        h=dict(paired=True,sides={'5000':dict(latest=[10,0,10,20,1],age_s=.1),'5100':dict(latest=[98,4,10,90,1],age_s=.2)})
        self.assertEqual(z.snapshot(pools,h)['band'],'mid')
        h['sides']['5100']['age_s']=2
        self.assertIn('reason',z.snapshot(pools,h))
    def test_manual(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            with patch.multiple(z,LOGS=root,REVIEW=root/'review.csv'):
                for i in range(2):
                    d=root/('run_'+str(i));d.mkdir()
                    (d/'run_meta.json').write_text(json.dumps({'init_response':{'trackingMode':False}}))
                    frames=[];gt=[];events=[];marks=[]
                    for t in range(1,7):
                        frames.append(dict(episode=1,sim_time=t,t_recv=t,quality='Q_OK',x=i,y=0,z=t,playerTurretX=0,playerTurretY=0))
                        gt.append(dict(episode=1,sim_time=t,t_recv=t,ex=i,ey=0,ez=t+100))
                        marks.append(dict(episode=1,t_mark=t+.1,snapshot_time=t))
                        events.append(dict(episode=1,event_index=t,last_info_time=t,t_recv=t+.5,hit='terrain',association='CANDIDATE_ONLY',mark_recv=t+.1,x=i,y=0,z=t+85))
                    for n,rows in [('inputs',frames),('evaluation_gt',gt),('events',events),('marks',marks)]:z.write(d/(n+'.csv'),rows)
                self.assertFalse(z.scan(True)[0])
                rows=z.read(z.REVIEW)
                for r in rows:r['approve']='Y'
                z.write(z.REVIEW,rows)
                data,_=z.scan()
                self.assertEqual(len(data),12)
                self.assertEqual(z.validate(z.model(data))[1]['n'],12)
                self.assertEqual(z.validate(z.model(data))[1]['mae'],0)
if __name__=='__main__':unittest.main()
