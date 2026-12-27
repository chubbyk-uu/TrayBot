"""CPU regression tests. Supply an absolute path via python -m unittest discover as needed."""
import unittest,math
import numpy as np
from geometry import read,assemble,gap,rotate,sweep,hardware
from check_design import evaluate

class RevisionB(unittest.TestCase):
    def setUp(self):
        self.c=read('traybot.json')
    def test_output_protection(self):
        import contextlib, io, tempfile
        from pathlib import Path
        from unittest.mock import patch
        import check_design
        config = Path(check_design.HOME) / 'traybot.json'
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            (base/'results').mkdir()
            (base/'alias').symlink_to(base/'results')
            (base/'run').mkdir()
            for target in [base/'run', base/'results'/'new', base/'alias'/'new']:
                with patch.object(check_design, 'HOME', base), patch(
                    'sys.argv', ['check_design.py', '--config', str(config), '--out', str(target)]
                ), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as exc:
                    check_design.main()
                self.assertEqual(exc.exception.code, 2)
            self.assertEqual(list((base/'results').iterdir()), [])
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
    def test_chassis(self):
        for name,clearance in [('d220',85),('d250',100),('d280',115)]:
            c=hardware(self.c,name)
            for h in [630,780,1030]:
                b,o,L,_=assemble(c,h,'linear_density')
                case,main=b['axle_case'],b['drive_pack']
                self.assertAlmostEqual(o+case[2][2]-case[3][2]/2,clearance)
                self.assertAlmostEqual(case[2][2]+case[3][2]/2,main[2][2]-main[3][2]/2)
                self.assertAlmostEqual(main[1]+case[1],7.5)
                self.assertGreater(L,0)
                self.assertAlmostEqual(b['deck'][2][2]+o+b['deck'][3][2]/2,h)
        self.assertEqual(self.c['wheel_radius'],.11)
        with self.assertRaises(ValueError):
            assemble(dict(c,track=.39),830,'fixed_mass')
        with self.assertRaises(ValueError):
            assemble(dict(c,wheel_radius=.18),830,'fixed_mass')
    def test_invalid(self):
        for h in (629,1031,float('nan')):
            with self.assertRaises(ValueError):assemble(self.c,h,'fixed_mass')
    def test_joint_targets(self):
        tray = self.c['tray']
        self.assertEqual((tray['soft_deg'], tray['hard_deg']), (20, 30))
        for key in ('pitch_target_deg', 'roll_target_deg'):
            self.assertEqual(tray.pop(key), 25)
            assemble(self.c, 830, 'fixed_mass')
            for angle in (19, 30, 31, float('nan')):
                tray[key] = angle
                with self.assertRaises(ValueError):
                    assemble(self.c, 830, 'fixed_mass')
            del tray[key]
    def test_d250_continuous_ratings(self):
        for nm in (6,7,8):
            c=hardware(self.c,'d250',nm)
            motor=c['wheel_motor']
            self.assertEqual((motor['continuous'],motor['peak'],motor['peak_duration']),(nm,nm,0))
            self.assertEqual(c['tray_motor_each']['continuous'],4)
            assemble(c,830,'fixed_mass')
        for name,nm in [('base',6),('d280',7),('d250',9),('d250',5)]:
            with self.assertRaises(ValueError):hardware(self.c,name,nm)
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
