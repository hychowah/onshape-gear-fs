"""Normal wheel profile shift: sizing, generated surfaces, and interference."""
import math
import unittest

from worm_envelope import (WormEnvelope, WheelSpaceCutter, worm_set_size,
                           fit_envelope, fit_space_cutter, bezier_patch, check_envelope)
from test_worm_wide import worm_penetration


class WheelShiftTests(unittest.TestCase):
    def test_published_normal_module_dimensions(self):
        # KHK Table 4.24: mn=3, z1=2, z2=30, d1=44, xn2=-0.1414.
        # These checks cover its reference dimensions, not its flank form.
        diameter, radius, center = worm_set_size(3, 2, 30, diameter=44, wheel_shift=-.1414)
        self.assertEqual(diameter, 44)
        self.assertAlmostEqual(2 * radius, 90.8486, places=4)
        self.assertAlmostEqual(center, 67.000, places=3)

    def test_size_modes_and_reference_pitch(self):
        for module, starts, teeth, diameter in ((.3, 1, 33, 6.087958066416931),
                                                (1, 1, 20, 12), (1, 3, 20, 12), (1, 6, 20, 24)):
            base = worm_set_size(module, starts, teeth, diameter=diameter)
            for shift in (-.5, -.25, 0, .25, .5):
                direct = worm_set_size(module, starts, teeth, diameter=diameter, wheel_shift=shift)
                self.assertEqual(direct[:2], base[:2])
                self.assertAlmostEqual(direct[2] - base[2], module * shift)
                inverse = worm_set_size(module, starts, teeth, axis_distance=direct[2], wheel_shift=shift)
                for a, b in zip(direct, inverse):
                    self.assertAlmostEqual(a, b, places=11)
                lead = math.pi * diameter * math.tan(math.asin(module * starts / diameter))
                self.assertAlmostEqual(lead * teeth / starts, 2 * math.pi * direct[1])
        diameters = [worm_set_size(.3, 1, 33, axis_distance=8, wheel_shift=x)[0]
                     for x in (-.5, 0, .5)]
        self.assertGreater(diameters[0], diameters[1])
        self.assertGreater(diameters[1], diameters[2])

    def test_shifted_blank_and_worm_geometry(self):
        for constructor in (WormEnvelope, WheelSpaceCutter):
            base = constructor()
            for shift in (-.25, .25):
                model = constructor(wheel_shift=shift)
                self.assertEqual(model.d, base.d)
                self.assertEqual(model.q, base.q)
                self.assertEqual(model.kappa, base.kappa)
                self.assertEqual(model.pitch_radius, base.pitch_radius)
                self.assertAlmostEqual(model.center - base.center, shift * model.module)
                self.assertAlmostEqual(model.outer - base.outer, shift * model.module)
                self.assertAlmostEqual(model.center - model.d['root'] - model.outer,
                                       base.center - base.d['root'] - base.outer)

    def test_zero_shift_keeps_existing_fit(self):
        for constructor, fit in ((WormEnvelope, fit_envelope), (WheelSpaceCutter, fit_space_cutter)):
            self.assertEqual(fit(constructor()), fit(constructor(wheel_shift=0)))

    def test_shifted_wide_cutter_accuracy_and_swept_clearance(self):
        worst_fit = worst_penetration = 0
        for shift in (-.25, .25):
            diameter, _, _ = worm_set_size(.3, 1, 33, axis_distance=8, wheel_shift=shift)
            m = WheelSpaceCutter(module=.3, starts=1, teeth=33, diameter=diameter,
                                face=5, wheel_shift=shift)
            left = WheelSpaceCutter(module=.3, starts=1, teeth=33, diameter=diameter,
                                   face=5, wheel_shift=shift, left_handed=True)
            grids, steps, error = fit_space_cutter(m)
            self.assertAlmostEqual(m.center, 8)
            self.assertEqual(m.blank_face, 5)
            self.assertLess(error, .00025)
            for part, grid in enumerate(grids):
                following = grids[(part + 1) % 4]
                self.assertLess(max(math.dist(a, b) for a, b in zip(grid[-1], following[0])), 1e-9)
                right_pt, left_pt = m.point(part, .37, .61), left.point(part, .37, .61)
                self.assertEqual(left_pt, (-right_pt[0], right_pt[1], right_pt[2]))
                for row in grid:
                    self.assertAlmostEqual(row[0][2], -m.face / 2, places=10)
                    self.assertAlmostEqual(row[-1][2], m.face / 2, places=10)
                for i in range(steps):
                    for j in range(steps):
                        point = bezier_patch(grid, i, j, .37, .61)
                        exact = m.point(part, (i + .37) / steps, (j + .61) / steps)
                        worst_fit = max(worst_fit, math.dist(point, exact))
                        rho = math.hypot(*point[:2])
                        floor = m.floor(point[2])
                        if part == 3 or not floor < rho <= m.outer:
                            continue
                        angle = math.atan2(point[1], point[0])
                        limit = math.acos(floor / rho)
                        pa = (math.pi / 2 - angle - limit) / m.q
                        pb = (math.pi / 2 - angle + limit) / m.q
                        for k in range(129):
                            worst_penetration = max(worst_penetration,
                                worm_penetration(m, point, pa + (pb - pa) * k / 128))
        self.assertLess(worst_fit, .0005)
        self.assertLess(worst_penetration, .0005)
        print(f'Shifted wide-wheel fit error: {worst_fit:.8f} mm; swept penetration: {worst_penetration:.8f} mm')

    def test_shifted_local_contact_and_fit(self):
        for shift in (.25, .5):
            m = WormEnvelope(wheel_shift=shift)
            grids, steps, error = fit_envelope(m)
            self.assertEqual(len(grids), 6)
            self.assertLess(error, .0005)
            for axial in (-2.5, 0, 2.5):
                row = m.slice(axial)
                for side in (0, 1):
                    r = (row['top'][side] + m.d['tip']) / 2
                    _, z, _ = m.contact(r, axial, side)
                    theta = -math.acos(axial / r)
                    c, s = math.cos(theta), math.sin(theta)
                    b = (1 if side == 0 else -1) * m.d['flank'] / (m.d['tip'] - m.d['root'])
                    tangent_r = (c - r*s*b, s + r*c*b, 0)
                    tangent_z = (-r*s*m.kappa, r*c*m.kappa, 1)
                    normal = (tangent_r[1], -tangent_r[0],
                              tangent_r[0]*tangent_z[1] - tangent_r[1]*tangent_z[0])
                    velocity = (-r*s, r*c + m.q*z, -m.q*(r*s + m.center))
                    self.assertAlmostEqual(sum(a*b for a,b in zip(normal, velocity)), 0, places=10)
            for part, grid in enumerate(grids):
                for i in range(steps):
                    for j in range(steps):
                        fitted = bezier_patch(grid, i, j, .2113, .7887)
                        target = m.point(part, (i + .2113) / steps, (j + .7887) / steps)
                        self.assertLess(math.dist(fitted, target), .001)

    def test_shift_does_not_bypass_invalid_geometry(self):
        with self.assertRaisesRegex(ValueError, 'Axis distance'):
            worm_set_size(.6, 1, 24, axis_distance=8, clearance=.5, wheel_shift=.25)
        for constructor in (WormEnvelope, WheelSpaceCutter):
            with self.assertRaisesRegex(ValueError, 'positive wheel root'):
                constructor(teeth=4, wheel_shift=-1.5)
        with self.assertRaisesRegex(ValueError, 'undercut or self-interfering'):
            check_envelope(WormEnvelope(wheel_shift=-.25))


if __name__ == '__main__':
    unittest.main()
