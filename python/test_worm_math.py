"""Worm regressions against the equations in Getriebe.scad v2.3.

These checks are independent of FreeCAD and do not execute the Onshape kernel.
Run with python3 -m unittest discover -s python -p test_worm_math.py -v.
"""
import math
import unittest

import gear_math as g


class WormTests(unittest.TestCase):
    def test_openscad_dimensions_and_flanks(self):
        # Reference: schnecke's r, rf, a, tau_max, and gamma, in degrees.
        for module, starts, angle_deg in [(1, 1, 10), (1, 2, 10), (2, 6, 30), (0.1, 1, 15)]:
            with self.subTest(module=module, starts=starts, angle=angle_deg):
                r = module * starts / (2 * math.sin(math.radians(angle_deg)))
                root = r - module - module / 6
                a = module * starts / (90 * math.tan(math.radians(20)))
                tau = 180 / starts * math.tan(math.radians(20))
                dims = g.worm_dimensions(module, starts, 2 * r, math.radians(20), clearance=1 / 6)
                self.assertAlmostEqual(dims['root'], root)
                self.assertAlmostEqual(dims['tip'], root + a * tau)
                self.assertAlmostEqual(math.degrees(dims['lead_angle']), angle_deg)
                # SCAD extrusion twist is negative for a right-handed helix.
                # In Cartesian coordinates it produces a positive rotation.
                scad_twist = -math.degrees(7.3 / (r * math.tan(math.radians(angle_deg))))
                self.assertAlmostEqual(2 * math.pi * 7.3 / dims['lead'], -math.radians(scad_twist))
                pts, _ = g.worm_transverse(module, starts, 2 * r, math.radians(20), clearance=1 / 6)
                self.assertEqual(pts[0], pts[-1])
                # Compare EVERY rising/falling flank sample with SCAD's
                # Archimedean spiral, independent of the profile interpolation.
                phase = -(180 / starts + tau) / 2
                for k in range(starts):
                    for section in (0, 2):
                        for j in range(16):
                            if section == 0:
                                theta = tau * j / 16
                                radius = root + a * theta
                            else:
                                theta = 180 / starts + tau * j / 16
                                radius = root + a * (180 / starts + tau - theta)
                            theta = math.radians(theta + phase + 360 * k / starts)
                            got = pts[k * 64 + section * 16 + j]
                            self.assertAlmostEqual(got[0], radius * math.cos(theta))
                            self.assertAlmostEqual(got[1], radius * math.sin(theta))

    def test_profile_symmetry_and_configurable_radii(self):
        for starts in (1, 2, 6):
            for clearance, head in ((0.25, 0), (1 / 6, 0), (0.4, -0.3), (0, 0.5)):
                pts, _ = g.worm_transverse(1, starts, 20, math.radians(20), clearance, head)
                self.assertAlmostEqual(min(math.hypot(*p) for p in pts), 9 - clearance)
                self.assertAlmostEqual(max(math.hypot(*p) for p in pts), 11 - clearance + head)
                # Tooth crest centered on X; adjacent starts are rotated copies.
                crest = pts[24]
                self.assertAlmostEqual(crest[1], 0)
                if starts > 1:
                    expected = g.rot(pts[:64], 2 * math.pi / starts)
                    self.assertLess(max(g.dist(a, b) for a, b in zip(expected, pts[64:128])), 1e-12)

    def test_equation_surfaces_error_seams_and_length(self):
        # Independent de Boor evaluation checks the actual tensor control grid,
        # rather than merely checking the equations used to choose its controls.
        def spline(control, knots, t):
            p = 3
            n = len(control) - 1
            k = n if t == 1 else next(i for i in range(p, n + 1) if knots[i] <= t < knots[i + 1])
            d = [list(control[j]) for j in range(k - p, k + 1)]
            for r in range(1, p + 1):
                for j in range(p, r - 1, -1):
                    lo = knots[j + k - p]
                    hi = knots[j + 1 + k - r]
                    a = (t - lo) / (hi - lo)
                    d[j] = [(1 - a) * x + a * y for x, y in zip(d[j - 1], d[j])]
            return d[p]

        worst = 0
        for starts, diameter, height in ((1, 12, 5 + 2 * math.pi), (1, 12, 0.2), (2, 12, 50), (6, 20, 15)):
            for left in (False, True):
                patches = g.worm_surface_data(1, starts, diameter, math.radians(20), height, left)
                self.assertEqual(len(patches), 4 * starts)
                for i, patch in enumerate(patches):
                    # Internal knots must be G1 for opCreateBSplineSurface.
                    for curve in (patch['curve'], patch['rotation']):
                        for join in range(3, len(curve) - 1, 3):
                            incoming = curve[join] - curve[join - 1]
                            outgoing = curve[join + 1] - curve[join]
                            self.assertLess(abs(incoming - outgoing), 1e-10)
                    grid = patch['grid']
                    self.assertEqual(len(patch['u_knots']), len(grid) + 4)
                    self.assertEqual(len(patch['v_knots']), len(grid[0]) + 4)
                    # Shared boundaries agree at every V control point.
                    following = patches[(i + 1) % len(patches)]['grid'][0]
                    self.assertLess(max(math.dist(a, b) for a, b in zip(grid[-1], following)), 1e-10)
                    for u in (0, 0.037, 0.29, 0.63, 0.973, 1):
                        for v in (0, 0.019, 0.33, 0.51, 0.987, 1):
                            along_v = [spline(row, patch['v_knots'], v) for row in grid]
                            actual = spline(along_v, patch['u_knots'], u)
                            radius = patch['r0'] + patch['dr'] * u
                            theta = patch['theta0'] + patch['span'] * u + patch['twist'] * v
                            expected = (radius * math.cos(theta), radius * math.sin(theta), height * v)
                            error = math.dist(actual, expected)
                            worst = max(worst, error)
                            self.assertLess(error, 0.001)
                            self.assertAlmostEqual(actual[2], height * v, places=10)
        print(f"Maximum sampled surface error: {worst:.6f} mm")

    def test_surface_complexity_and_turn_limit(self):
        short = g.worm_surface_data(1, 1, 12, math.radians(20), 5 + 2 * math.pi)
        long = g.worm_surface_data(1, 1, 12, math.radians(20), 50)
        # The side face and operation count stays fixed as length grows.
        self.assertEqual(len(short), 4)
        self.assertEqual(len(long), 4)
        short_points = sum(len(p['grid']) * len(p['grid'][0]) for p in short)
        long_points = sum(len(p['grid']) * len(p['grid'][0]) for p in long)
        self.assertGreater(long_points, short_points)
        with self.assertRaisesRegex(ValueError, 'too many turns'):
            g.worm_surface_data(0.1, 1, 12, math.radians(20), 500)

    def test_worm_center_phase_and_handedness(self):
        for starts in (1, 2, 6):
            for left in (False, True):
                length, phase = g.worm_center_phase(1, starts, 20, 8, left)
                lead = math.pi * 20 * math.tan(math.asin(starts / 20))
                sign = -1 if left else 1
                self.assertAlmostEqual(phase + sign * math.pi * length / lead, -math.pi / 2)

    def test_invalid_geometry(self):
        for diameter in (5.9, 6):
            with self.assertRaises(ValueError):
                g.worm_dimensions(1, 6, diameter, math.radians(20))
        with self.assertRaises(ValueError):
            g.worm_dimensions(1, 1, 2.5, math.radians(20))
        with self.assertRaises(ValueError):
            g.worm_dimensions(1, 1, 12, math.radians(45), head=1)
        with self.assertRaises(ValueError):
            g.worm_dimensions(1, 1, 12, math.radians(45))


if __name__ == '__main__':
    unittest.main()
