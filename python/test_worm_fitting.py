"""Shifted 18-tooth wheel: valid sizing, but the former 32-step fit failed."""
import math
import unittest

from worm_envelope import (worm_set_size, WheelSpaceCutter, fit_space_cutter,
                           envelope_grid, bezier_patch)
from test_worm_wide import worm_penetration


class ShiftedFitLimitTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        diameter, _, _ = worm_set_size(.57, 1, 18, axis_distance=8, wheel_shift=-.14)
        cls.model = WheelSpaceCutter(module=.57, starts=1, teeth=18,
                                    diameter=diameter, face=5, wheel_shift=-.14)
        cls.grids, cls.steps, cls.error = fit_space_cutter(cls.model)

    def test_refines_failure_without_changing_parameters_or_tolerance(self):
        m = self.model
        self.assertEqual(m.module, .57)
        self.assertEqual(m.teeth, 18)
        self.assertEqual(m.blank_face, 5)
        self.assertEqual(m.wheel_shift, -.14)
        self.assertAlmostEqual(m.center, 8)
        self.assertAlmostEqual(m.diameter, 5.850556899436743)
        self.assertAlmostEqual(2*m.d['root'], 4.425556899436743)
        self.assertAlmostEqual(2*m.d['tip'], 6.705556899436743)
        coarse = envelope_grid(m, 0, 32)
        error = math.dist(bezier_patch(coarse, 15, 16, .5, .5),
                          m.point(0, 15.5/32, 16.5/32))
        self.assertGreater(error, .00025)
        self.assertEqual(self.steps, 64)
        self.assertEqual(len(self.grids), 4)
        self.assertLess(self.error, .00025)

    def test_off_grid_accuracy_and_closed_boundaries(self):
        m, n = self.model, self.steps
        worst = 0
        for part, grid in enumerate(self.grids):
            following = self.grids[(part+1) % 4]
            self.assertLess(max(math.dist(a,b) for a,b in zip(grid[-1], following[0])), 1e-9)
            for row in grid:
                self.assertAlmostEqual(row[0][2], -m.face/2, places=10)
                self.assertAlmostEqual(row[-1][2], m.face/2, places=10)
            for i in range(n):
                for j in range(n):
                    for u,v in ((.2113,.7887),(.7887,.2113)):
                        fitted = bezier_patch(grid,i,j,u,v)
                        exact = m.point(part,(i+u)/n,(j+v)/n)
                        worst = max(worst,math.dist(fitted,exact))
        self.assertLess(worst,.0005)
        print(f'18-tooth shifted cutter off-grid error: {worst:.8f} mm')

    def test_retained_boundary_clears_swept_worm(self):
        m, n = self.model, self.steps
        worst = 0
        for part in (0,1,2):
            grid = self.grids[part]
            for i in range(n):
                for j in range(n):
                    point = bezier_patch(grid,i,j,.37,.61)
                    rho = math.hypot(*point[:2])
                    floor = m.floor(point[2])
                    if not floor < rho <= m.outer:
                        continue
                    angle = math.atan2(point[1],point[0])
                    limit = math.acos(floor/rho)
                    pa = (math.pi/2-angle-limit)/m.q
                    pb = (math.pi/2-angle+limit)/m.q
                    for k in range(129):
                        worst = max(worst,worm_penetration(m,point,pa+(pb-pa)*k/128))
        self.assertLess(worst,.0005)
        print(f'18-tooth shifted cutter swept penetration: {worst:.8f} mm')


if __name__ == '__main__':
    unittest.main()
