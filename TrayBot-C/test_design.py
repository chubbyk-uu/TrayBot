"""CPU regression tests. Supply an absolute path via python -m unittest discover as needed."""
import unittest,math
import numpy as np
from geometry import read,assemble,gap,rotate,sweep
from check_design import evaluate

class RevisionB(unittest.TestCase):
    def setUp(self):
        self.c=read('traybot.json')
    def test_height(self):
        for h in (630,777,830,1030):
            b,o,L,f=assemble(self.c,h,'fixed_mass')
            self.assertEqual(o,h-90);self.assertEqual(L,h-500)
            self.assertEqual(b['mast'][2][2]+o-L/2,310)
            self.assertEqual(b['mast'][2][2]+L/2,-100)
            self.assertAlmostEqual(sum(z[1] for z in b.values()),14.9)
            self.assertAlmostEqual(assemble(self.c,h,'linear_density')[0]['mast'][1],2.2*L/330)
            for i,z in b.items():
                for j,q in b.items():
                    if i<j and z[0]==q[0]:
                        self.assertLessEqual(min((z[3]+q[3])/2-abs(z[2]-q[2])),1e-9)
    def test_invalid(self):
        for h in (629,1031,float('nan')):
            with self.assertRaises(ValueError):assemble(self.c,h,'fixed_mass')
    def test_rotation_sign(self):
        a=np.array([.2])
        self.assertLess(rotate(1,a)[0,2,0],0)
        self.assertGreater(rotate(0,a)[0,2,1],0)
        self.assertTrue(np.allclose((rotate(1,a)@rotate(0,a))[0,:,2],
            [math.sin(.2)*math.cos(.2),-math.sin(.2),math.cos(.2)**2]))
    def test_reproduce_original_overlap(self):
        a=np.deg2rad([25.,30.])
        F=('F',0,np.array([0,0,-40]),np.array([120,120,40]))
        T=('T',0,np.array([0,0,24]),np.array([424,424,12]))
        self.assertTrue(np.allclose(gap(F,T,rotate(1,a)@rotate(0,a)),[-13.910552901,-22.98076211]))
    def test_RB_mount(self):
        c=self.c;b,o,L,f=assemble(c,830,'fixed_mass')
        rows=sweep(c,b,f); self.assertEqual(len(rows),238)
        self.assertGreater(min(i['between_grid_bound_mm'] for i in rows),4.27)
        # Deliberate negative test: oversized motor would hit the plate.
        b['M1'][3][2]=70
        a=np.deg2rad([-30.])
        self.assertLess(gap(b['M1'],b['deck'],rotate(1,a)@rotate(0,a))[0],0)
    def test_baseline(self):
        p,_=evaluate(self.c,830,'fixed_mass')
        self.assertAlmostEqual(p['loaded_kg'],15)
        self.assertAlmostEqual(p['cg_z_mm'],357.741333,places=4)
        self.assertLess(p['motor']['gimbal']['M1_Nm'],4/1.2)
        self.assertAlmostEqual(p['sphere_I'],.000025)
if __name__=='__main__':unittest.main()
