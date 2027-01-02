import json
import unittest
from engine import BASE, ThreatEngine
from perception import select_cw
from test_engine import frame, scene


class CWIntegration(unittest.TestCase):
    def test_distance_independent(self):
        for known in (True, False):
            results = []
            for d in [1,149.9,150,150.1,250]:
                r = dict(angle=dict(known=known,rel=-12,sigma=1.7,pitch=0.1),
                         turret=210,turret_sigma=9)
                select_cw(r,d)
                results.append((r['muzzle_status'],r['turret'],r['turret_sigma']))
            expected = ('KNOWN',348,1.7) if known else ('UNKNOWN',None,None)
            self.assertEqual(results,[expected]*len(results))

    def test_missing_and_invalid(self):
        for a in [None,{},dict(known=True,rel=3,sigma=float('nan')),
                  dict(known=True,rel=float('inf'),sigma=2),dict(known=True,rel=10,sigma=-1)]:
            r={'angle':a}
            select_cw(r,30)
            self.assertEqual(r['muzzle_status'],'INVALID')
            self.assertIsNone(r['turret_sigma'])

    def test_rejected_direction_never_used(self):
        g=frame(scene(),angle=dict(known=False,rel=90,sigma=4),far=True,turret=90)
        sec=g.flags['sectors']['E']
        self.assertTrue(sec['center_is_assumed'])
        self.assertEqual(sec['center_deg'],180)
        self.assertEqual(sec['back_center_deg'],0)
        self.assertIsNone(sec['l1_half_deg'])
        self.assertEqual(g.flags['own_point']['level'],'J_HOLD')
        self.assertEqual(g.flags['own_point']['lower'],'L2')

    def test_samples(self):
        e=ThreatEngine()
        rows=list(map(json.loads,(BASE/'sample.jsonl').read_text(encoding='utf8').splitlines()))
        self.assertEqual(len(rows),9)
        for row in rows:
            o=row['obs']
            self.assertEqual(o['turret_from'],'CW')
            self.assertEqual(o['turret_sigma'],o['cw_sigma_raw'])
            g=e.update(**row)
            if row['n']==41:
                self.assertEqual(g.counts()['J_HOLD'],360000)
                continue
            self.assertAlmostEqual(g.flags['sectors']['E']['l1_half_deg'],2*o['cw_sigma_raw'],delta=.00051)
            if row['n']==49:
                self.assertEqual(g.flags['own_point']['level'],'NONE')
                self.assertEqual(g.flags['own_cell']['level'],'L3')
            if row['n']==53:
                self.assertEqual(g.counts()['L1'],356)
                self.assertAlmostEqual(o['turret_sigma'],1.23118,places=4)

