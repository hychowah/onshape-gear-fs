"""Finished ring-root arcs and an independent Cartesian sweep of the planet tips."""
import cmath
import math
import unittest
from pathlib import Path

from smooth_spline import involute_curves, value
from spur_profile import point, spur_cell


ALPHA = math.radians(20)


def ring_cell(radius, teeth=66, module=1, shift=0):
    return spur_cell(module, teeth, ALPHA, shift=shift, head=.25, clearance=-.4,
                     ring_root_fillet=radius)[0]


def tip_hits_by_phase(ring, planet, orbit, ring_teeth, planet_teeth, carrier_start):
    # Roll every planet top land past a fixed ring. Classify Cartesian points
    # against the actual fillet disk in the nearest tooth-space frame.
    fillet = next(piece for piece in ring if 'center' in piece)
    center = fillet['center']
    radius = fillet['radius']
    inner = abs(point(fillet, 0))
    outer = abs(point(fillet, 1))
    land = next(piece for piece in planet if piece['kind'] == 'arc')
    tips = [point(land, i / 8) * cmath.exp(2j * math.pi * tooth / planet_teeth)
            for tooth in range(planet_teeth) for i in range(9)]
    ring_pitch = 2 * math.pi / ring_teeth
    ring_angle = math.pi * (planet_teeth + 1) / ring_teeth
    hits = []
    for step in range(257):
        theta = carrier_start + ring_pitch * step / 256
        origin = orbit * cmath.exp(1j * theta)
        spin = (1 - ring_teeth / planet_teeth) * theta + math.pi * (planet_teeth + 1) / planet_teeth
        rotation = cmath.exp(1j * spin)
        hit = False
        for tip in tips:
            world = origin + rotation * tip
            r = abs(world)
            if r < inner:
                continue
            angle = abs(math.remainder(cmath.phase(world) - ring_angle, ring_pitch))
            if (r > outer or (angle > -cmath.phase(center) and
                              abs(r * cmath.exp(-1j * angle) - center) > radius + 1e-9)):
                hit = True
                break
        hits.append(hit)
    return hits


def bounded_tip_clearance(ring, planet, orbit, ring_teeth, planet_teeth):
    """Numerical counterpart of the FeatureScript monotone-interval test."""
    if orbit <= 0:
        raise ValueError('Planet carrier radius must be positive')
    arc = next(piece for piece in ring if 'center' in piece)
    land = next(piece for piece in planet if piece['kind'] == 'arc')
    join_radius = abs(point(arc, 0))
    root_radius = abs(point(arc, 1))
    b = land['radius']
    if orbit + b > root_radius:
        return False
    if orbit + b < join_radius:
        return True
    k = planet_teeth / ring_teeth
    pitch = 2 * math.pi / ring_teeth
    tip_half_width = k * land['span'] / 2
    center = abs(arc['center'])

    def eta(r):
        cosine = (r*r - orbit*orbit - b*b) / (2*orbit*b)
        return math.acos(max(-1, min(cosine, 1)))

    def section(angle):
        tip = orbit + b * cmath.exp(1j*angle)
        phase = cmath.phase(tip) - k*angle
        r = abs(tip)
        chord2 = max(0, arc['radius']**2 - (r-center)**2)
        width = -cmath.phase(arc['center']) + 2*math.asin(math.sqrt(chord2/(4*r*center)))
        return phase, abs(math.remainder(phase, pitch)) + tip_half_width, width

    ends = [0, eta(join_radius)]
    if 2*k != 1:
        critical = (b*b-orbit*orbit) / (2*k-1)
        if join_radius**2 < critical < (orbit+b)**2:
            ends.insert(1, eta(math.sqrt(critical)))
    pending = [(lo, hi, 0) for lo, hi in zip(ends, ends[1:])]
    while pending:
        lo, hi, depth = pending.pop()
        phase0, reach0, width0 = section(lo)
        phase1, reach1, width1 = section(hi)
        if reach0 > width0 + 1e-9/root_radius or reach1 > width1 + 1e-9/root_radius:
            return False
        upper = max(reach0, reach1)
        if round(phase0/pitch) != round(phase1/pitch):
            upper = pitch/2 + tip_half_width
        if upper > width0 + 1e-9/root_radius:
            if depth == 24:
                raise ArithmeticError('Unresolved clearance')
            mid = (lo+hi)/2
            pending.extend(((lo, mid, depth+1), (mid, hi, depth+1)))
    return True


class PlanetaryRingTests(unittest.TestCase):
    def test_radius_joins_land_and_involute_tangentially(self):
        for module, teeth, shift in ((.3, 30, .1), (1, 66, 0), (3, 50, -.2)):
            radius = .2 * module
            cell = ring_cell(radius, teeth, module, shift)
            indices = [i for i, piece in enumerate(cell) if 'center' in piece]
            self.assertEqual(len(indices), 2)
            for i in indices:
                arc = cell[i]
                for end, neighbor, neighbor_end in ((0, cell[i-1], 1), (1, cell[i+1], 0)):
                    p = point(arc, end)
                    self.assertAlmostEqual(abs(p - arc['center']), radius, places=10)
                    self.assertLess(abs(p - point(neighbor, neighbor_end)), 1e-10)
                    tangent = 1j * (p - arc['center'])
                    h = 1e-6
                    other = point(neighbor, min(1, neighbor_end+h)) - point(neighbor, max(0, neighbor_end-h))
                    self.assertLess(abs(tangent/abs(tangent) - other/abs(other)), 2e-6)
            self.assertLess(abs(point(cell[indices[0]], .37).conjugate()
                                - point(cell[indices[1]], .63)), 1e-11)
            curves = involute_curves(module=module, teeth=teeth, pressure_angle=ALPHA, head=.25,
                                     clearance=-.4, shift=shift, ring_root_fillet=radius)
            for curve in curves:
                arc = curve.get('equation', {})
                if 'center' in arc:
                    self.assertLess(max(abs(value(curve, j/31) - point(arc, j/31))
                                        for j in range(32)), min(.0005, module*.0005))

    def test_fillet_center_on_base_circle(self):
        alpha = math.radians(10)
        base = 15 * math.cos(alpha)
        radius = 15.25 - base
        cell, _, _ = spur_cell(1, 30, alpha, shift=-1, head=.25, clearance=-.4,
                               ring_root_fillet=radius)
        arc = next(piece for piece in cell if 'center' in piece)
        self.assertAlmostEqual(abs(arc['center']), base)
        flank = next(piece['equation'] for piece in cell if piece.get('equation', {}).get('kind') == 'involute')
        self.assertAlmostEqual(base * math.sqrt(flank['end']), radius)

    def test_zero_radius_and_excessive_radius(self):
        original = spur_cell(1, 66, ALPHA, head=.25, clearance=-.4)[0]
        self.assertEqual(original, ring_cell(0))
        with self.assertRaisesRegex(ValueError, 'root land'):
            ring_cell(.5)
        with self.assertRaisesRegex(ValueError, 'working flank'):
            ring_cell(4)

    def test_tip_land_through_one_mesh_cycle_at_placed_orbit(self):
        ring = ring_cell(.4)
        planet = spur_cell(1, 24, ALPHA, undercut=True, cutter_tip_coefficient=.38)[0]
        # Manual sun shifts +.03 and +.05 move the planet past the ring's
        # nominal 21 mm center distance. Both tip circles enter the fillet band.
        with self.assertRaisesRegex(ValueError, 'carrier radius'):
            bounded_tip_clearance(ring, planet, -68.8071, 66, 24)
        for carrier in (0, .27):
            clear = tip_hits_by_phase(ring, planet, 21.0298407493, 66, 24, carrier)
            self.assertFalse(any(clear))
            self.assertEqual(bounded_tip_clearance(ring, planet, 21.0298407493, 66, 24), not any(clear))
            collision = tip_hits_by_phase(ring, planet, 21.0495621254, 66, 24, carrier)
            self.assertTrue(any(collision))
            self.assertFalse(all(collision))
            self.assertEqual(bounded_tip_clearance(ring, planet, 21.0495621254, 66, 24), not any(collision))

    def test_feature_uses_the_trimmed_cell_and_placed_planet(self):
        source = (Path(__file__).resolve().parents[1] / 'gear.fs').read_text()
        self.assertIn('checkPlanetaryRingFillet(ringTooth, planetBuilt, sunDist)', source)
        self.assertIn('involute.end = fillet.rollSquared', source)
        self.assertIn('const ringTooth = planetaryProfile(ringProfile, false, 0)', source)
