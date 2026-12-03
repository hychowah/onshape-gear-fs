"""Independent line-of-action checks using the modeled tooth endpoints."""
import math
from pathlib import Path
import unittest

from spur_profile import spur_cell, point


ALPHA = math.radians(20)
BASE_PITCH = math.pi * math.cos(ALPHA)


def working_radii(teeth, generated=False, internal=False, shift=0, cutter_tip=.38):
    cell, size, _ = spur_cell(1, teeth, ALPHA, shift=shift,
                              head=.25 if internal else 0,
                              clearance=-.4 if internal else .25,
                              undercut=generated, cutter_tip_coefficient=cutter_tip)
    flank = [piece for piece in cell if not piece.get("mirror")
             and piece.get("equation", {}).get("kind") == "involute"]
    return size.base_d / 2, abs(point(flank[0], 0)), abs(point(flank[-1], 1))


def sampled_ratio(planet, mate, center, internal):
    # Start at the working pitch point and trace the common tangent in world
    # coordinates. Count points inside both working annuli on the active
    # branches. This reference never solves for a tangent/annulus intersection.
    planet_base, p_min, p_max = planet
    mate_base, m_min, m_max = mate
    cos_a = (mate_base + (-planet_base if internal else planet_base)) / center
    if cos_a > 1:
        return 0
    pitch_x = planet_base / cos_a
    direction = complex(math.sqrt(1 - cos_a**2), cos_a)
    mate_x = -center if internal else center
    step = BASE_PITCH / 4000
    active = 0
    for i in range(-16000, 16001):
        pt = pitch_x + i * step * direction
        planet_roll = (pt * direction.conjugate()).real
        mate_roll = ((pt - mate_x) * direction.conjugate()).real
        if (planet_roll >= 0 and (mate_roll >= 0 if internal else mate_roll <= 0)
                and p_min <= abs(pt) <= p_max and m_min <= abs(pt - mate_x) <= m_max):
            active += 1
    return active * step / BASE_PITCH


class PlanetaryMeshTests(unittest.TestCase):
    def test_nominal_pair_and_generated_root_cutoff(self):
        for sun, planet, cut, external, internal in (
                (18, 24, False, 1.56583, 1.44384),
                (18, 24, True, 1.56583, 1.44384),
                (10, 10, False, 1.15855, 1.26402),
                (10, 10, True, .81593, 1.09271)):
            p = working_radii(planet, cut)
            s = working_radii(sun, cut)
            r = working_radii(sun + 2 * planet, internal=True)
            orbit = (sun + planet) / 2
            with self.subTest(sun=sun, planet=planet, generated=cut):
                self.assertAlmostEqual(sampled_ratio(p, s, orbit, False), external, delta=.0003)
                self.assertAlmostEqual(sampled_ratio(p, r, orbit, True), internal, delta=.0003)

    def test_independent_sun_and_planet_cutters(self):
        ring = working_radii(30, internal=True)
        for sun_tip, planet_tip, ring_ratio in ((0, .38, 1.09271), (.38, 0, 1.01273)):
            with self.subTest(sun_tip=sun_tip, planet_tip=planet_tip):
                sun = working_radii(10, generated=True, cutter_tip=sun_tip)
                planet = working_radii(10, generated=True, cutter_tip=planet_tip)
                self.assertAlmostEqual(sampled_ratio(planet, sun, 10, False), .73595, delta=.0003)
                self.assertAlmostEqual(sampled_ratio(planet, ring, 10, True), ring_ratio, delta=.0003)

    def test_ring_at_actual_carrier_radius(self):
        p = working_radii(24, True)
        r = working_radii(66, internal=True, shift=.15)
        self.assertGreater(abs(sampled_ratio(p, r, 21, True) -
                               sampled_ratio(p, r, 21.15, True)), .02)
        self.assertEqual(sampled_ratio(p, r, 17, True), 0)

    def test_both_dialogs_use_shared_roots_and_placed_orbit(self):
        source = (Path(__file__).resolve().parents[1] / "gear.fs").read_text()
        self.assertEqual(source.count("planetaryRootParameters(definition);"), 2)
        # Both feature entry points must initialize the same root controls.
        self.assertIn('"Editing Logic Function" : "planetaryEditLogic"', source)
        self.assertRegex(source, r'if\s*\(definition\.gearType == GearType\.PLANETARY\)\s+'
                                 r'return planetaryEditLogic\(')
        for gear in ("sun", "planet"):
            profile = source.split(f"const {gear}Built = planetaryProfile(", 1)[1].split(";", 1)[0]
            self.assertIn(f"module * definition.{gear}CutterTip", profile)
        self.assertIn("planetaryMesh(planetBuilt.flank, ringTooth.flank, sunDist, basePitch, true)", source)
        self.assertIn("shiftedPlace(place, sunDist, orbit, spinDeg)", source)
