"""Numerical checks of the developed-back-cone cutter. Lengths are in mm."""
import cmath
import math
from pathlib import Path
import unittest

from gear_math import bevel_cutter_flank, bevel_pair
from smooth_spline import fit_equation, value


class BackCone:
    """Independent reference using the unwrapped cone in polar coordinates."""

    def __init__(self, teeth, angle_deg, module=1, pressure=20, clearance=.25):
        self.teeth = teeth
        delta = math.radians(angle_deg)
        self.s, self.c = math.sin(delta), math.cos(delta)
        self.pitch = teeth * module / 2
        self.distance = self.pitch / self.s
        self.vpitch = self.pitch / self.c
        self.alpha = math.radians(pressure)
        self.vbase = self.vpitch * math.cos(self.alpha)
        self.root = self.vpitch - module * (1 + clearance)
        self.tip = self.vpitch + module
        self.roof = self.tip + .1 * module

    def angle(self, radius):
        # Unwind the base circle. The change of polar angle from pitch sets
        # the half-width of the tooth space on the developed back cone.
        def polar_angle(r):
            t = math.sqrt(max(0, (r / self.vbase)**2 - 1))
            return cmath.phase((1 - 1j*t) * cmath.exp(1j*t))
        return math.pi/(2*self.teeth) + (polar_angle(radius) - polar_angle(self.vpitch))/self.c

    def heel(self, radius, angle):
        height = radius - self.vpitch
        radial = self.pitch + height*self.c
        return (radial*math.cos(angle), radial*math.sin(angle),
                self.distance*self.c - height*self.s)

    def chart(self, point):
        x, y, z = point
        return complex(x*self.c-z*self.s, y)*self.distance/(x*self.s+z*self.c)

    def back_to_heel(self, xy):
        x = self.distance*self.s + xy.real*self.c
        y = xy.imag
        z = self.distance*self.c - xy.real*self.s
        k = self.distance/(math.hypot(x, y)*self.s + z*self.c)
        return (k*x, k*y, k*z)


class BevelTests(unittest.TestCase):
    def test_cone_normal_heights_and_land(self):
        p = BackCone(20, 45)
        for rv, expected_d, expected_z in ((p.tip, 21.4142135624, 9.2928932188),
                                           (p.root, 18.232233047, 10.8838834765)):
            x,y,z = p.heel(rv, p.angle(rv))
            self.assertAlmostEqual(2*math.hypot(x,y), expected_d, places=8)
            self.assertAlmostEqual(z, expected_z, places=8)
        for teeth, angle in [(8, 35), (20, 45), (40, 63.43494882), (80, 85)]:
            p = BackCone(teeth, angle)
            self.assertGreater(p.angle(p.root), 0)
            self.assertLess(p.angle(p.tip), math.pi/teeth)
            self.assertAlmostEqual(p.angle(p.vpitch), math.pi/(2*teeth))

    def test_cutter_planes_enclose_heel_and_toe(self):
        for z,delta in ((10,5),(20,45),(40,63.43494882),(20,85)):
            p = BackCone(z,delta)
            for face_fraction in (.05, .7, .949):
                toe = 1-face_fraction
                low = .99*toe*(1-p.roof*p.c*p.s*(1-math.cos(p.angle(p.roof)))/p.distance)
                for i in range(51):
                    r = p.root + (p.roof-p.root)*i/50
                    for side in (-1,0,1):
                        pt = p.heel(r, side*p.angle(r))
                        self.assertLess(math.dist(p.back_to_heel(p.chart(pt)), pt), 2e-12)
                        station = (pt[0]*p.s + pt[2]*p.c)/p.distance
                        self.assertLess(low, toe*station)
                        self.assertGreater(1.01, station)

    def test_one_smooth_curve_tracks_the_back_cone_involute(self):
        # Use the numerical counterpart of the production fitter, starting at
        # the UI minimum. Check it against an independently developed helix-free
        # involute, including the entire interval next to the base circle.
        for z,delta in ((20,45),(20,26.56505118),(40,63.43494882),(20,85)):
            p = BackCone(z,delta)
            lo = max(0, (p.root/p.vbase)**2-1)
            hi = (p.roof/p.vbase)**2-1
            def heel(t):
                rv = p.vbase*math.sqrt(1+lo+(hi-lo)*t)
                return p.heel(rv, p.angle(rv))
            def equation(t):
                return bevel_cutter_flank(z, math.radians(delta), 1, p.alpha, .25, t)
            for count in (4, 12):
                curve = fit_equation(equation, [i/(count-1) for i in range(count)], .0005)
                for i in range(257):
                    t = i/256
                    self.assertLess(abs(equation(t)[0] - p.chart(heel(t))), 1e-12)
                    self.assertLess(math.dist(p.back_to_heel(value(curve,t)), heel(t)), .0005)
            for t in (0, .2, .7, 1):
                h = 1e-6
                a, b = max(0,t-h), min(1,t+h)
                fd = (p.chart(heel(b))-p.chart(heel(a)))/(b-a)
                # At the involute base the squared-roll second derivative
                # is singular. Extrapolate the one-sided O(sqrt(h)) error.
                if t == 0 and lo == 0:
                    finer = (p.chart(heel(h/4)) - p.chart(heel(0))) / (h/4)
                    fd = 2*finer - fd
                self.assertLess(abs(fd - equation(t)[1]), 1e-5)

    def test_pair_shares_heel_and_toe_pitch_points(self):
        for z1,z2,shaft in ((20,20,90),(20,40,90),(18,36,75)):
            pair = bevel_pair(z1,z2,math.radians(shaft))
            for z,delta in ((z1,pair['delta1']),(z2,pair['delta2'])):
                p = BackCone(z,math.degrees(delta))
                toe = 1-5/p.distance
                self.assertAlmostEqual(p.distance,pair['cone'])
                self.assertAlmostEqual(p.distance*toe,pair['cone2']-5)
                self.assertGreater(p.root*p.c*toe,0)
            self.assertLess(math.dist(pair['pinion_point'],pair['gear_point']),1e-10)

    def test_fine_pitch_blank_keeps_short_toe_web(self):
        p = BackCone(4, 5, module=.1, clearance=1)
        web = (p.root - min(p.root/2, .025))*p.c
        toe_web = web * (1 - 1.9/p.distance)
        self.assertGreater(toe_web, 0)
        self.assertLess(toe_web, .0001)
        source = (Path(__file__).parents[1] / 'featurescript/bevel.fs').read_text()
        self.assertNotIn('drawLoop(', source)
        self.assertIn('skLineSegment(sk, "blank" ~ edge', source)

    def test_standalone_and_pair_use_the_smooth_space_cutter(self):
        source = (Path(__file__).parents[1] / 'featurescript/bevel.fs').read_text()
        self.assertEqual(source.count('= buildStraightBevel('), 3)
        self.assertIn('skFitSpline(sk, name,', source)
        self.assertIn('bevelSpaceCutter(context, id + "space", cone)', source)
        self.assertNotIn('involuteProfile(', source)
