"""Direct section contacts must bound the actual swept worm, including folds."""
import math
import unittest

from worm_envelope import WheelSpaceCutter, worm_set_size


def model(module=.5, teeth=20, starts=1, diameter=None, axis=8,
          shift=0, pressure=20, left=False):
    diameter, _, _ = worm_set_size(module, starts, teeth, diameter=diameter,
                                   axis_distance=axis, wheel_shift=shift)
    return WheelSpaceCutter(module=module, teeth=teeth, starts=starts,
                           diameter=diameter, face=5, wheel_shift=shift,
                           pressure_angle=math.radians(pressure),
                           standard=True, throated=True, left_handed=left)


class DirectContactTests(unittest.TestCase):
    def test_direct_contacts_satisfy_independent_meshing_equation(self):
        for m in (model(), model(1,20,3,12,None), model(.57,18,shift=-.14)):
            for w in (-1.5,0,1.5):
                for side in (0,1):
                    for t in (.1,.3,.7,.9):
                        x = m.d['root']+(m.d['tip']-m.d['root'])*t
                        at = m.contact_radius(x,w,side)
                        rho = math.sqrt(at[0])
                        # Existing swept-motion derivative is independently
                        # parameterized along the worm axis, not rack radius.
                        self.assertLess(abs(m.angular_derivative(rho,w,at[2],side)),1e-10)
                        eps = 1e-6
                        numeric = (m.contact_radius(x+eps,w,side)[0]-
                                   m.contact_radius(x-eps,w,side)[0])/(2*eps)
                        self.assertLess(abs(numeric-at[1]),1e-6*max(1,abs(at[1])))

    def test_global_bounds_include_tip_and_flank_motion(self):
        cases = (model(), model(.3,33), model(1,20,3,12,None),
                 model(.57,18,shift=-.14), model(1,20,6,24,None),
                 model(1,20,3,12,None,.25,25), model(left=True))
        for m in cases:
            for j in range(25):
                w = m.face*(j/24-.5)
                for i in range(25):
                    rho = m.floor(w)+(m.roof(w)-m.floor(w))*i/24
                    actual = m.angles(rho,w)
                    previous = m.swept_angles(rho,w)
                    # Direct branch discovery may find a narrow extremum the
                    # older 16-bin search missed, but must not lose its bounds.
                    self.assertGreaterEqual(actual[0]+1e-9,previous[0])
                    self.assertLessEqual(actual[1]-1e-9,previous[1])
                    limit = math.sqrt(max(0,rho*rho-m.floor(w)**2))
                    for k in range(65):
                        axial = limit*(2*k/64-1)
                        for side in (0,1):
                            angle = m.angular_value(rho,w,axial,side)[0]
                            if side == 0:
                                self.assertLessEqual(angle,actual[0]+1e-9)
                            else:
                                self.assertGreaterEqual(angle,actual[1]-1e-9)

    def test_narrow_midplane_branch_matches_dense_sweep(self):
        # Two nearby stationary roots were inside one old search bin.
        m = model()
        rho,w = 4.713966525311172,0
        optimum = m.angles(rho,w)[0]
        old = m.swept_angles(rho,w)[0]
        limit = math.sqrt(rho*rho-m.floor(w)**2)
        dense = max(m.angular_value(rho,w,limit*(2*i/20000-1),0)[0]
                    for i in range(20001))
        self.assertLess(abs(optimum-dense)*rho,1e-8)
        self.assertGreater((optimum-old)*rho,3e-6)

    def test_pole_uses_swept_solver_without_changing_dimensions(self):
        m = model()
        w = m.face/2
        self.assertIsNone(m.contact_section(w,1))
        for t in (0,.2,.5,.9,1):
            rho = m.floor(w)+(m.roof(w)-m.floor(w))*t
            self.assertEqual(m.angles(rho,w),m.swept_angles(rho,w))
        self.assertEqual(m.blank_face,5)
        self.assertAlmostEqual(m.center,8)

    def test_reflection_matches_explicit_negative_sections_with_backlash(self):
        m = WheelSpaceCutter(module=.5, starts=1, teeth=20, diameter=6,
                             standard=True, throated=True, backlash=.03)
        paths = set()
        for w in (-m.face/2, -1.25, -.3, 0):
            for t in (0, .17, .5, .93, 1):
                rho = m.floor(w) + t*(m.roof(w)-m.floor(w))
                expected = m.direct_angles(rho, w)
                paths.add(expected is None)
                if expected is None:
                    expected = m.swept_angles(rho, w)
                for result, reference in zip(m.angles(rho, w), expected):
                    self.assertAlmostEqual(result, reference, places=10)
        self.assertEqual(paths, {False, True})

    def test_section_cache_does_not_mix_different_designs(self):
        a,b = model(),model(shift=.2)
        for m in (a,b,a):
            for w in (-1,0,1):
                rho = (m.floor(w)+m.blank_radius(w))/2
                for direct,old in zip(m.angles(rho,w),m.swept_angles(rho,w)):
                    self.assertLess(abs(direct-old)*rho,1e-8)
        self.assertNotEqual(a.contact_section(0,0),b.contact_section(0,0))


if __name__ == '__main__':
    unittest.main()
