"""Check the periodic spring sheet before Onshape thickens and trims it."""
import cmath
import math
from pathlib import Path
import re
import unittest

from smooth_spline import basis


ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "wave_spring.fs").read_text()
COUNT = int(re.search(r"const count = (\d+);", SOURCE)[1])
STEP = math.tau / COUNT


def sheet(radius, height, thickness, index, fraction):
    # Evaluate a span with the Cox-de Boor basis, wrapping the control indices.
    weights = basis(range(-3, 5), fraction)
    xy = 0j
    z = 0
    for offset, w in enumerate(weights, -1):
        a = ((index + offset) % COUNT) * STEP
        xy += w * radius * cmath.exp(1j * a) * 3 / (2 + math.cos(STEP))
        z += w * (height - (height - thickness) * 3 * math.cos(3 * a) / (2 + math.cos(3 * STEP))) / 2
    return xy, z


class WaveSpringTests(unittest.TestCase):
    def test_independent_feature_studios(self):
        self.assertTrue(SOURCE.startswith("FeatureScript "))
        self.assertIn('"onshape/std/common.fs"', SOURCE)
        self.assertIn("export const bearingWaveSpring", SOURCE)
        self.assertNotIn("bearingWaveSpring", (ROOT / "gear.fs").read_text())

    def test_strip_is_centered_on_the_sized_sheet(self):
        source = " ".join(SOURCE.split())
        self.assertIn("springMidSurface(inner, outer, height, t)", source)
        thicken = source.split("opThicken(", 1)[1].split("});", 1)[0]
        self.assertIn('qCreatedBy(id + "wave", EntityType.BODY)', thicken)
        for side in ("thickness1", "thickness2"):
            self.assertRegex(thicken, rf'"{side}"\s*:\s*t\s*/\s*2\s*(?:,|$)')

    def test_seating_and_free_height(self):
        for height, t in ((0.9, 0.3), (2, 0.3), (2, 0.5), (0.6, 0.5), (3, 1), (60, 20)):
            for k in range(6):
                # At each extremum the normal offset is entirely axial.
                radius = max(10, 10 * t)
                xy, z = sheet(radius, height, t, k * COUNT // 6, 0)
                self.assertAlmostEqual(abs(xy), radius)
                self.assertAlmostEqual(z + (k % 2 - 0.5) * t, (k % 2) * height)

    def test_wave_error_and_trim_allowance(self):
        for inner, outer, height, t in ((10, 13, 2, 0.3), (10, 13, 0.6, 0.5),
                                         (2.5, 4.5, 3, 1), (499, 500, 0.03, 0.01)):
            amplitude = (height - t) / 2
            for i in range(COUNT):
                for f in (0, 0.13, 0.35, 0.5, 0.81, 0.99):
                    a, z = sheet(inner - 0.2 * t, height, t, i, f)
                    b, _ = sheet(outer + 0.2 * t, height, t, i, f)
                    expected = height / 2 - amplitude * math.cos(3 * cmath.phase(a))
                    self.assertLess(abs(z - expected), 4e-6 * amplitude)
                    # The radial ruling makes any normal displacement tangential
                    # in XY. Even a full half-thickness shift must clear the bore.
                    self.assertLess(math.hypot(abs(a), t / 2), inner)
                    self.assertGreater(abs(b), outer)
