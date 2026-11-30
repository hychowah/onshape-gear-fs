"""Performance changes must retain the accepted cutter and rejection checks."""
import math
import unittest
from unittest.mock import patch

import worm_envelope as w


def exhaustive_fit(model):
    """Reference fitting schedule: finish every patch at every resolution."""
    for i in range(33):
        axial = model.face * (i / 32 - .5)
        if model.floor(axial) < model.outer:
            a, b = model.angles(model.outer, axial)
            if a - b >= 2 * math.pi / model.teeth - 1e-5:
                raise ValueError('Generated tooth spaces remove the wheel top lands')
    for steps in (4, 8, 16, 32):
        grids = w.envelope_grids(model, steps)
        error = max(math.dist(w.bezier_patch(grid, i, j, .5, .5),
                             model.point(part, (i + .5) / steps, (j + .5) / steps))
                    for part, grid in enumerate(grids)
                    for i in range(steps) for j in range(steps))
        if error < .00025:
            return grids, steps, error
    raise ValueError('Wide-wheel cutting surfaces exceed approximation tolerance')


class FullValueCutter(w.WheelSpaceCutter):
    """Old root evaluation computes the full angle and derivative together."""
    def angular_derivative(self, *args):
        return self.angular_value(*args)[1]


class FitPerformanceTests(unittest.TestCase):
    def test_same_accepted_cutter_with_less_work(self):
        diameter, _, _ = w.worm_set_size(.3, 1, 33, axis_distance=8)
        for params in (
            dict(module=.3, starts=1, teeth=33, diameter=diameter, face=5),
            dict(module=1, starts=3, teeth=20, diameter=12, face=8, left_handed=True),
        ):
            with self.subTest(params=params):
                old, new = FullValueCutter(**params), w.WheelSpaceCutter(**params)
                with patch.object(old, 'angular_value', wraps=old.angular_value) as old_values, \
                     patch.object(w, 'envelope_node', wraps=w.envelope_node) as old_nodes:
                    expected = exhaustive_fit(old)
                with patch.object(new, 'angular_value', wraps=new.angular_value) as new_values, \
                     patch.object(w, 'envelope_node', wraps=w.envelope_node) as new_nodes:
                    actual = w.fit_space_cutter(new)
                self.assertEqual(actual, expected)
                self.assertEqual(len(actual[0]), 4)
                self.assertLess(new_values.call_count, old_values.call_count * .6)
                self.assertLess(new_nodes.call_count, old_nodes.call_count)

    def test_derivative_matches_full_value(self):
        m = w.WheelSpaceCutter()
        for axial in (-m.face / 2, 0, m.face / 2):
            floor = m.floor(axial)
            for t in (0, .13, .7, 1):
                rho = math.sqrt(floor**2 + (m.roof(axial)**2 - floor**2) * t*t)
                zmax = math.sqrt(max(0, rho*rho - floor*floor))
                for fraction in (-1, -.31, 0, .72, 1):
                    for side in (0, 1):
                        args = rho, axial, fraction * zmax, side
                        self.assertEqual(m.angular_derivative(*args), m.angular_value(*args)[1])

    def test_failed_later_patch_cannot_accept_partial_fit(self):
        # Simulate a bad later patch at every level. Early rejection must not
        # turn the previous good patches into a partially accepted cutter.
        m = w.WheelSpaceCutter()
        original = w.envelope_grid
        def bad_patch(model, part, steps, node_cache=None):
            grid = original(model, part, steps, node_cache)
            return [[(x + 1, y, z) for x, y, z in row] for row in grid] if part == 3 else grid
        with patch.object(w, 'envelope_grid', side_effect=bad_patch):
            with self.assertRaisesRegex(ValueError, 'approximation tolerance'):
                w.fit_space_cutter(m)


if __name__ == '__main__':
    unittest.main()
