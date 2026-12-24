from watch import Watch
import unittest,zone
class Test(unittest.TestCase):
    def setUp(self):
        self.a=[20,5,20,0,0]
        self.b=[20,5,120]
        self.w=Watch([zone.event(i,'r',1,'MARK',self.a,self.b,[20+i,5,118],'terrain') for i in range(10)])
    def test_hold(self):
        self.w.update(1,self.a,self.b)
        q=self.w.mark(1.2)
        self.assertEqual(q['blue']['center'],[24.5,118])
        self.assertEqual(q['blue']['r80'],3.5)
        self.w.update(2,[60,5,20,30,0],self.b)
        self.assertEqual(self.w.view(2)['a'],self.a)
        self.w.result(2.1,[20,5,118])
        self.assertIn('c',self.w.view(9))
        self.assertNotIn('c',self.w.view(12))
    def test_limits(self):
        for d in [79.99,80,149.99,150]:
            self.w.update(0,self.a,[20,5,d+20])
            self.assertEqual('blue' in self.w.current(.1),80<=d<150)
    def test_empty(self):
        w=Watch([]);w.update(1,self.a,self.b)
        self.assertNotIn('center',w.current(1.1)['blue'])
        self.assertNotIn('blue',w.current(2))
if __name__=='__main__':unittest.main()
