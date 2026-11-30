"""Curved wheel tips, full-depth standard teeth, and hob root clearance."""
import math
import unittest

from gear_math import worm_dimensions, worm_surface_data
from worm_envelope import worm_set_size, WheelSpaceCutter, fit_space_cutter, bezier_patch
import test_native_splines as native


def penetration(model, point, phi, profile):
    x, y, w = point
    x *= model.hand
    psi = model.q*phi
    yy = math.cos(psi)*y + math.sin(psi)*x - model.center
    zz = math.sin(psi)*y - math.cos(psi)*x
    radius = math.hypot(w, yy)
    eta = (math.atan2(yy,w) - model.kappa*zz - phi + math.pi/2 - profile['phase']) % (2*profile['half_pitch'])
    f, end = profile['flank'], profile['fall_start']
    fraction = eta/f if eta<f else 1 if eta<end else 1-(eta-end)/f if eta<end+f else 0
    return profile['root'] + (profile['tip']-profile['root'])*fraction - radius


class ThroatTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        d, _, _ = worm_set_size(.5, 1, 20, axis_distance=8)
        cls.model = WheelSpaceCutter(module=.5, starts=1, teeth=20, diameter=d,
                                    face=5, throated=True, rim_diameter=12, standard=True)
        cls.grids, cls.steps, cls.error = fit_space_cutter(cls.model)

    def test_standard_worm_dimensions_pressure_and_pitch_thickness(self):
        for starts in (1, 3, 6):
            p = worm_dimensions(.5, starts, 8, math.radians(20), standard=True)
            self.assertAlmostEqual(2*p['tip'], 9)
            self.assertAlmostEqual(2*p['root'], 6.75)
            slope = p['flank']/(p['tip']-p['root'])
            kappa = 2*math.pi/p['lead']
            self.assertAlmostEqual(slope/kappa, math.tan(math.radians(20))/math.cos(p['lead_angle']))
            left = p['phase'] + slope*(4-p['root'])
            right = p['phase'] + p['fall_start'] + p['flank'] - slope*(4-p['root'])
            self.assertAlmostEqual((right-left)/kappa, p['pitch']/2)

    def test_actual_worm_and_cutter_are_distinct(self):
        m = self.model
        actual = m.actual_worm
        self.assertAlmostEqual(actual['tip']-actual['root'], 2.25*.5)
        self.assertAlmostEqual(m.d['tip']-actual['tip'], .25*.5)
        self.assertAlmostEqual(m.throat-m.floor(0), 2.25*.5)
        for r in (actual['root'], m.diameter/2, actual['tip']):
            for side in (0,1):
                def flank(p):
                    slope = p['flank']/(p['tip']-p['root'])
                    return p['phase']+slope*(r-p['root']) if not side else p['phase']+p['fall_start']+p['flank']-slope*(r-p['root'])
                self.assertAlmostEqual(flank(actual),flank(m.d))

    def test_rim_throat_width_and_root_clearance(self):
        m = self.model
        self.assertEqual(m.blank_face,5)
        self.assertAlmostEqual(m.center,8)
        self.assertAlmostEqual(2*m.blank_radius(2.5),12)
        self.assertAlmostEqual(2*m.blank_radius(0),11.035320925368369,places=8)
        self.assertLess(m.blank_radius(0),m.blank_radius(1))
        for j in range(1001):
            w = m.blank_face*(j/1000-.5)
            radius = m.blank_radius(w)
            self.assertAlmostEqual(radius,m.blank_radius(-w))
            # The nearest point around each tip ring to the worm axis still
            # clears the root cylinder by at least the requested clearance.
            self.assertGreaterEqual(math.hypot(w,m.center-radius)-m.actual_worm['root'], .125-1e-12)

    def test_roof_and_caps_stay_outside_blank(self):
        m = self.model
        for j in range(1001):
            w = m.face*(j/1000-.5)
            self.assertGreater(m.roof(w),m.blank_radius(w))
            self.assertGreater(m.roof(w),m.floor(w))
            self.assertGreater(math.hypot(w,m.center-m.roof(w)),m.actual_worm['root'])
        self.assertTrue(m.face>m.blank_face or m.floor(m.face/2)>m.outer)

    def test_fitted_surface_seams_accuracy_and_interference(self):
        m = self.model
        us_by_part,vs = self.steps
        worst_error=worst_actual=worst_hob=0
        self.assertLess(self.error,.00025)
        for part,grid in enumerate(self.grids):
            us = us_by_part[part]
            following=self.grids[(part+1)%4]
            self.assertLess(max(math.dist(a,b) for a,b in zip(grid[-1],following[0])),1e-9)
            for i,(u0,u1) in enumerate(zip(us,us[1:])):
                for j,(v0,v1) in enumerate(zip(vs,vs[1:])):
                    point=bezier_patch(grid,i,j,.37,.61)
                    expected=m.point(part,u0+.37*(u1-u0),v0+.61*(v1-v0))
                    worst_error=max(worst_error,math.dist(point,expected))
                    rho=math.hypot(*point[:2])
                    if part==3:
                        self.assertGreater(rho,m.blank_radius(point[2]))
                    if abs(point[2])>m.blank_face/2 or not m.floor(point[2])<rho<=m.blank_radius(point[2]):
                        continue
                    angle=math.atan2(point[1],point[0])
                    limit=math.acos(m.floor(point[2])/rho)
                    a=(math.pi/2-angle-limit)/m.q
                    b=(math.pi/2-angle+limit)/m.q
                    for k in range(129):
                        phi=a+(b-a)*k/128
                        worst_actual=max(worst_actual,penetration(m,point,phi,m.actual_worm))
                        worst_hob=max(worst_hob,penetration(m,point,phi,m.d))
        self.assertLess(worst_error,.0005)
        self.assertLess(worst_actual,.0005)
        self.assertLess(worst_hob,.0005)
        print(f'Throated wheel: fit {worst_error:.8f} mm, actual worm {worst_actual:.8f} mm, hob {worst_hob:.8f} mm')

    def test_standard_worm_native_surfaces_and_handedness(self):
        checker=native.NativeSplineTests()
        for left in (False,True):
            patches=worm_surface_data(.5,1,self.model.diameter,math.radians(20),5,left,standard=True)
            for i,p in enumerate(patches):
                checker.compare(p['grid'],p['u_knots'],p['v_knots'])
                following=patches[(i+1)%len(patches)]['grid'][0]
                self.assertLess(max(math.dist(a,b) for a,b in zip(p['grid'][-1],following)),1e-9)
        left=WheelSpaceCutter(module=.5,starts=1,teeth=20,diameter=self.model.diameter,
                              face=5,throated=True,rim_diameter=12,standard=True,left_handed=True)
        for part in range(4):
            a,b=self.model.point(part,.37,.61),left.point(part,.37,.61)
            self.assertEqual(b,(-a[0],a[1],a[2]))

    def test_left_hand_fitted_cutter_uses_matching_rims(self):
        m = WheelSpaceCutter(module=.5,starts=1,teeth=20,diameter=self.model.diameter,
                             face=5,throated=True,rim_diameter=12,standard=True,left_handed=True)
        grids,nodes,error = fit_space_cutter(m)
        self.assertLess(error,.000125)
        self.assertEqual(nodes,self.steps)
        for part,(grid,original) in enumerate(zip(grids,self.grids)):
            neighbor = grids[(part+1)%4]
            self.assertEqual(len(grid[-1]),len(neighbor[0]))
            self.assertLess(max(math.dist(a,b) for a,b in zip(grid[-1],neighbor[0])),1e-9)
            for row,right_row in zip(grid,original):
                for point,(x,y,z) in zip(row,right_row):
                    self.assertLess(math.dist(point,(-x,y,z)),1e-9)

    def test_nonuniform_compaction_preserves_surface(self):
        us_by_part,vs=self.steps
        def knots(nodes,multiplicity):
            return [0]*4+[x for x in nodes[1:-1] for _ in range(multiplicity)]+[1]*4
        for us,grid in zip(us_by_part,self.grids):
            reduced=[native.compact(row) for row in native.compact(grid)]
            for u in (0,.019,.17,.391,.731,1,*us):
                for v in (0,.029,.271,.513,.891,1):
                    old=native.surface(grid,knots(us,3),knots(vs,3),u,v)
                    new=native.surface(reduced,knots(us,2),knots(vs,2),u,v)
                    self.assertLess(math.dist(old,new),1e-9)

    def test_curved_regression_variants(self):
        cases = [(.57,18,1,8,None,-.14), (.3,33,1,8,None,0), (1,20,3,None,12,0)]
        for module,teeth,starts,axis,diameter,shift in cases:
            diameter,_,_=worm_set_size(module,starts,teeth,diameter=diameter,
                                        axis_distance=axis,wheel_shift=shift)
            m=WheelSpaceCutter(module=module,starts=starts,teeth=teeth,diameter=diameter,
                              face=5,wheel_shift=shift,throated=True,standard=True)
            grids,(us_by_part,vs),error=fit_space_cutter(m)
            self.assertLess(error,.000125)
            self.assertEqual(m.blank_face,5)
            if axis is not None:
                self.assertAlmostEqual(m.center,axis)
            worst_hob = 0
            for part,grid in enumerate(grids):
                us = us_by_part[part]
                following=grids[(part+1)%4]
                self.assertLess(max(math.dist(a,b) for a,b in zip(grid[-1],following[0])),1e-9)
                for row in grid:
                    self.assertAlmostEqual(row[0][2],-m.face/2,places=10)
                    self.assertAlmostEqual(row[-1][2],m.face/2,places=10)
                for i,(u0,u1) in enumerate(zip(us,us[1:])):
                    for j,(v0,v1) in enumerate(zip(vs,vs[1:])):
                        point=bezier_patch(grid,i,j,.37,.61)
                        self.assertLess(math.dist(point,m.point(part,u0+.37*(u1-u0),v0+.61*(v1-v0))),.0005)
                        if part==3:
                            self.assertGreater(math.hypot(*point[:2]),m.blank_radius(point[2]))
                        rho = math.hypot(*point[:2])
                        if part < 3 and i%3 == 0 and j%3 == 0 and abs(point[2]) <= m.blank_face/2 and m.floor(point[2]) < rho <= m.blank_radius(point[2]):
                            angle = math.atan2(point[1],point[0])
                            limit = math.acos(m.floor(point[2])/rho)
                            a = (math.pi/2-angle-limit)/m.q
                            b = (math.pi/2-angle+limit)/m.q
                            for k in range(129):
                                worst_hob = max(worst_hob,penetration(m,point,a+(b-a)*k/128,m.d))
            self.assertLess(worst_hob,.0005)
            for j in range(257):
                w=m.face*(j/256-.5)
                self.assertGreater(m.roof(w),m.floor(w))
                self.assertGreater(m.roof(w),m.blank_radius(w))

    def test_narrow_blank_reports_reachable_rim(self):
        m=WheelSpaceCutter(module=.5,starts=1,teeth=20,diameter=self.model.diameter,
                          face=1,throated=True,standard=True,rim_diameter=12)
        self.assertLess(2*m.blank_radius(.5),12)
        self.assertGreater(m.blank_radius(.5),m.throat)

    def test_invalid_rim_or_clearance_is_rejected(self):
        for rim in (10,16,20):
            with self.assertRaises(ValueError):
                WheelSpaceCutter(module=.5,starts=1,teeth=20,diameter=self.model.diameter,
                                  throated=True,standard=True,rim_diameter=rim)
        with self.assertRaisesRegex(ValueError,'tip land'):
            WheelSpaceCutter(standard=True,pressure_angle=math.radians(20),clearance=.5,head=1)


if __name__=='__main__':
    unittest.main()
