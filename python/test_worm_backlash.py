"""Circumferential backlash measured at the wheel pitch circle."""
import math
import unittest

from test_worm_throat import penetration
from worm_envelope import WheelSpaceCutter, WormEnvelope, check_envelope, fit_space_cutter, worm_set_size


class WormBacklashTests(unittest.TestCase):
    def test_pitch_circle_flanks_engage_at_opposite_ends_of_play(self):
        travel = .08
        for left in (False, True):
            model = WheelSpaceCutter(starts=1, standard=True, throated=True,
                                     left_handed=left, backlash=travel)
            worm = model.actual_worm
            # At the unshifted pitch point the worm radius is d/2, axial z=0.
            # Test each wheel flank against the physical worm at its contact phase.
            radius = model.pitch_radius
            run = (model.diameter/2-worm['root'])*worm['flank']/(worm['tip']-worm['root'])
            phases = [worm['phase']+run, worm['phase']+worm['fall_start']+worm['flank']-run]
            for side, angle in enumerate(model.angles(radius, 0)):
                direction = -1 if side == 0 else 1
                def depth(fraction):
                    at = angle + direction*fraction*travel/(2*radius)
                    point = model.hand*radius*math.cos(at), radius*math.sin(at), 0
                    return penetration(model, point, -phases[side], worm)
                self.assertLess(depth(0), 0)
                self.assertAlmostEqual(depth(1), 0, places=10)
                self.assertGreater(depth(1.1), 0)

    def test_bounded_space_widens_equally_with_shift_and_multiple_starts(self):
        for standard in (False, True):
            for curved in (False, True):
                params = dict(starts=3, standard=standard, throated=curved, wheel_shift=.25)
                nominal = WheelSpaceCutter(**params)
                widened = WheelSpaceCutter(**params, backlash=.06)
                self.assertEqual(nominal.actual_worm, widened.actual_worm)
                self.assertEqual(nominal.center, widened.center)
                for w in (-1, 0, 1):
                    self.assertEqual(nominal.blank_radius(w), widened.blank_radius(w))
                    rho = (nominal.floor(w)+nominal.blank_radius(w))/2
                    high, low = widened.angles(rho, w)
                    a, b = nominal.angles(rho, w)
                    self.assertAlmostEqual((high-a)*nominal.pitch_radius, .03)
                    self.assertAlmostEqual((b-low)*nominal.pitch_radius, .03)

    def test_narrow_legacy_wheel_and_land_limits(self):
        nominal = WormEnvelope(face=3)
        widened = WormEnvelope(face=3, backlash=.06)
        check_envelope(widened)
        for part, sign in ((0, 1), (4, -1)):
            a = nominal.point(part, .4, .35)
            b = widened.point(part, .4, .35)
            delta = math.atan2(b[1], b[0])-math.atan2(a[1], a[0])
            self.assertAlmostEqual(delta*nominal.pitch_radius, sign*.03)
        for model in (WheelSpaceCutter, WormEnvelope):
            with self.assertRaisesRegex(ValueError, 'land'):
                model(backlash=5)

    def test_tip_land_is_checked_on_the_finished_generating_hob(self):
        params = dict(module=1, starts=1, teeth=40, diameter=12, face=2,
                      pressure_angle=math.radians(30), head=.15, standard=True, throated=True)
        with self.assertRaisesRegex(ValueError, 'no tip land'):
            WheelSpaceCutter(**params)
        tool = WheelSpaceCutter(**params, backlash=.06)
        self.assertGreater(tool.d['fall_start'], tool.d['flank'])
        self.assertLess(fit_space_cutter(tool)[2], .000125)

    def test_top_land_at_custom_rim_shoulder(self):
        diameter, _, _ = worm_set_size(.5, 1, 20, axis_distance=8)
        params = dict(module=.5, starts=1, diameter=diameter, standard=True,
                      throated=True, rim_diameter=12)
        grids, _, error = fit_space_cutter(WheelSpaceCutter(**params, backlash=.03))
        self.assertEqual(len(grids), 4)
        self.assertLess(error, .000125)
        with self.assertRaisesRegex(ValueError, 'top lands'):
            fit_space_cutter(WheelSpaceCutter(**params, backlash=.05))
