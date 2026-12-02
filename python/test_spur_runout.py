"""Check the cutter exit against an independent tooth-space cross-section."""
import cmath
import math
from pathlib import Path
import unittest

from smooth_spline import involute_curves, value


class SpurRunoutTests(unittest.TestCase):
    def test_exit_includes_flanks_and_off_axis_root_land(self):
        for teeth, shift, backlash, undercut, tip in (
            (20, 0, 0, False, 0), (12, 0, 0, True, .38), (16, .2, .05, True, 0),
        ):
            with self.subTest(teeth=teeth):
                curves = involute_curves(module=1, teeth=teeth, pressure_angle=math.radians(20),
                                         shift=shift, backlash=backlash, undercut=undercut,
                                         cutter_tip_coefficient=tip)
                half_pitch = math.pi/teeth
                rotation = cmath.exp(1j*half_pitch)
                boundary = []
                on_first_flank = True
                for curve in curves:
                    if on_first_flank and curve.get('equation', {}).get('kind') == 'arc':
                        on_first_flank = False
                        rotation = rotation.conjugate()
                        continue
                    boundary.extend(value(curve, i/128)*rotation for i in range(129))
                tip_r = teeth/2 + 1 + shift
                root_r = teeth/2 - 1.25 + shift
                # Each point travels along +X at fixed Y. The latest crossing
                # of the OD over all points provides a separate exit oracle.
                expected = max(math.sqrt(tip_r**2-p.imag**2)-p.real for p in boundary)
                travel = tip_r-root_r
                self.assertGreater(expected, travel+1e-6)
                for _ in range(32):
                    remaining = tip_r-min(abs(p+travel) for p in boundary)
                    if remaining <= 1e-7:
                        travel += max(0, remaining)/math.cos(half_pitch)
                        break
                    travel += remaining
                self.assertAlmostEqual(travel, expected, delta=2e-7)
                for fraction in (0, .5, .99):
                    self.assertLess(min(abs(p+travel*fraction**2) for p in boundary), tip_r)
                self.assertGreaterEqual(min(abs(p+travel) for p in boundary), tip_r-1e-12)

    def test_runout_uses_the_shared_profile_and_keeps_the_gear_body(self):
        fragments = Path(__file__).parents[1]/'featurescript'
        involute = (fragments/'involute.fs').read_text()
        self.assertIn('if (!internal && definition.toothRunout == true)', involute)
        self.assertIn('if (helix != 0)', involute)
        self.assertIn('"length" : definition.runoutLength, "shaft" : definition.plainShaftLength', involute)
        solids = (fragments/'solids.fs').read_text()
        self.assertIn('if (stations[0].runout is map)', solids)
        self.assertIn('spurRunoutSolid(context, id, stations[0], circles)', solids)
        source = (fragments/'spur_runout.fs').read_text()
        for operation in ('involuteSmoothCurves(p)', 'sketchSpurCurve(sk,', 'evDistance(context,',
                          '"keepProfileOrientation" : true', '"endDepth" : width + length + st.runout.shaft',
                          'qCreatedBy(id + "solid", EntityType.BODY)', 'BooleanOperationType.SUBTRACTION'):
            self.assertIn(operation, source)
