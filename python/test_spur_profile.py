"""Spur profile accuracy, rack generation, joins and assembly regressions.

These are numerical geometry checks, not Onshape sketch/kernel tests.
"""
import cmath
import math
from pathlib import Path
import unittest

from spur_profile import bezier, equation, point, spur_cell


class SpurProfileTests(unittest.TestCase):
    def cases(self):
        for module in (0.1, 1, 30):
            for teeth in (4, 8, 20, 60, 300):
                for undercut in (False, True):
                    yield dict(module=module, teeth=teeth, pressure_angle=math.radians(20), undercut=undercut)
        for alpha in (5, 14.5, 25, 35, 45):
            for shift in (-0.3, 0, 0.4):
                for undercut in (False, True):
                    # Shorten both ends at high pressure angles so the rack
                    # cutter tip and gear tip each retain a positive land.
                    yield dict(module=1, teeth=40, pressure_angle=math.radians(alpha), shift=shift,
                               clearance=-0.5 if alpha >= 35 else 0.25,
                               head=-0.4, backlash=0.05, undercut=undercut)
        for teeth in (20, 66, 300):
            # Standalone internal and planetary ring tooth-space profiles.
            for clearance in (0, -0.4):
                yield dict(module=1, teeth=teeth, pressure_angle=math.radians(20),
                           clearance=clearance, head=0.25, backlash=-0.03)

    def test_dense_curve_error_and_involute_geometry(self):
        worst = 0
        for params in self.cases():
            cell, size, tolerance = spur_cell(**params)
            for piece in cell:
                if 'equation' not in piece:
                    continue
                curve = piece['equation']
                for j in range(201):
                    t = j / 200
                    parameter = piece['start'] + t * (piece['end'] - piece['start'])
                    actual = bezier(piece['controls'], t)
                    if curve['kind'] == 'involute':
                        # Independent polar unwinding formula: radius rb*sec(alpha),
                        # polar angle tan(alpha)-alpha, with roll = tan(alpha).
                        pressure = math.atan(math.sqrt(parameter))
                        radius = size.base_d / (2 * math.cos(pressure))
                        theta = math.tan(pressure) - pressure + curve['rotation']
                        expected = radius * cmath.exp(1j * theta)
                    else:
                        # Undo gear rotation and rack translation. The cutter
                        # corner must stay at (rf, 0) in the translating rack frame.
                        expected = (curve['radius'] + 1j * curve['radius'] * parameter) * cmath.exp(
                            1j * (curve['rotation'] - curve['ratio'] * parameter))
                    if piece.get('mirror'):
                        expected=expected.conjugate()
                    error = abs(actual - expected)
                    worst = max(worst, error)
                    self.assertLessEqual(error, tolerance, (params, curve['kind'], parameter))
        print(f'Maximum dense spur-curve deviation: {worst:.8f} mm')

    def test_continuity_arcs_and_periodic_closure(self):
        for params in self.cases():
            cell, size, tolerance = spur_cell(**params)
            scale = params['module']
            for a, b in zip(cell, cell[1:]):
                self.assertLess(abs(point(a, 1) - point(b, 0)), 1e-9 * scale)
                # Bezier spans of a single analytical branch have matching tangents.
                if a.get('equation') is b.get('equation') and 'equation' in a:
                    da = a['controls'][-1] - a['controls'][-2]
                    db = b['controls'][1] - b['controls'][0]
                    self.assertLess(abs((da / abs(da)) - (db / abs(db))), 1e-8)
            step = 2 * math.pi / params['teeth']
            self.assertLess(abs(point(cell[-1], 1) - point(cell[0], 0) * cmath.exp(1j * step)), 1e-9 * scale)
            arcs = [c for c in cell if c['kind'] == 'arc']
            self.assertEqual(len(arcs), 2)
            self.assertAlmostEqual(arcs[0]['radius'], size.tip_d / 2)
            self.assertAlmostEqual(arcs[1]['radius'], size.root_d / 2)
            for arc in arcs:
                self.assertGreater(arc['span'], 0)
                for j in range(21):
                    self.assertAlmostEqual(abs(point(arc, j / 20)), arc['radius'], places=9)

    def test_pitch_tooth_thickness_and_backlash(self):
        for n in (8, 20, 60):
            for shift in (-0.3, 0, 0.4):
                for backlash in (-0.03, 0, 0.05):
                    alpha = math.radians(20)
                    cell, size, _ = spur_cell(1, n, alpha, shift=shift, backlash=backlash)
                    curve = next(p['equation'] for p in cell if p.get('equation', {}).get('kind') == 'involute')
                    pitch_point, _ = equation(curve, math.tan(alpha) ** 2)
                    tooth_thickness = -2 * cmath.phase(pitch_point) * size.pitch_d / 2
                    expected = math.pi / 2 + 2 * shift * math.tan(alpha) - backlash
                    self.assertAlmostEqual(tooth_thickness, expected, places=11)

    def test_tooth_cell_has_no_self_intersections(self):
        def cross(a, b):
            return (a.conjugate() * b).imag

        for params in self.cases():
            cell, _, _ = spur_cell(**params)
            outline = [point(piece, j / 12) for piece in cell for j in range(12)]
            # Close the cell through the axis; repeated cells share these radii.
            outline += [point(cell[-1], 1), 0j, outline[0]]
            segments = list(zip(outline, outline[1:]))
            for i, (a, b) in enumerate(segments):
                for j in range(i + 2, len(segments)):
                    if i == 0 and j == len(segments) - 1:
                        continue
                    c, d = segments[j]
                    if max(a.real, b.real) < min(c.real, d.real) or max(c.real, d.real) < min(a.real, b.real):
                        continue
                    if max(a.imag, b.imag) < min(c.imag, d.imag) or max(c.imag, d.imag) < min(a.imag, b.imag):
                        continue
                    crosses = (cross(b - a, c - a) * cross(b - a, d - a) < 0 and
                               cross(d - c, a - c) * cross(d - c, b - c) < 0)
                    self.assertFalse(crosses, (params, i, j))

    def test_root_join_and_rack_tangency(self):
        for n in (8, 20, 40, 60):
            cell, size, _ = spur_cell(1, n, math.radians(20), undercut=True)
            root = [p for p in cell if p.get('equation', {}).get('kind') == 'trochoid' and not p.get('mirror')][-1]
            flank = next(p for p in cell if p.get('equation', {}).get('kind') == 'involute')
            rp, dp = equation(root['equation'], root['end'])
            fp, df = equation(flank['equation'], flank['start'])
            self.assertLess(abs(rp - fp), 1e-10)
            if n >= 40:
                self.assertLess(abs(dp / abs(dp) - df / abs(df)), 1e-9)
            # Root motion obeys rack travel = gear pitch radius * rotation.
            c = root['equation']
            t = c['end'] * 0.63
            gear_rotation = c['ratio'] * t
            p, _ = equation(c, t)
            rack_frame = p * cmath.exp(1j * (gear_rotation - c['rotation'])) - 1j * size.pitch_d / 2 * gear_rotation
            self.assertLess(abs(rack_frame - size.root_d / 2), 1e-10)

    def test_rounded_rack_contact_and_undercut(self):
        from smooth_spline import involute_curves, value

        alpha = math.radians(20)
        for teeth,shift,module in ((10,0,1),(20,0,1),(12,.2,.3),(40,-.2,3)):
            params = dict(module=module,teeth=teeth,shift=shift,pressure_angle=alpha,
                          backlash=.02*module,undercut=True,cutter_tip_coefficient=.38)
            cell,size,tol = spur_cell(**params)
            root = cell[0]['equation']
            flank = next(p for p in cell if p.get('equation',{}).get('kind')=='involute')
            end,dr = equation(root,root['end'])
            start,df = equation(flank['equation'],flank['start'])
            self.assertLess(abs(end-start),1e-9*module)
            self.assertAlmostEqual(abs(point(cell[0],0)),size.root_d/2)
            if teeth >= 20:
                self.assertLess(abs(dr/abs(dr)-df/abs(df)),1e-9)
            else:
                self.assertLess(root['end'],math.pi/2-alpha)

            # Compare finished splines to a dense sweep of circles in the gear
            # frame. Minimum distance from the generated flank to the moving
            # center must equal the tool radius on both sides of the tooth.
            pitch = size.pitch_d/2
            radius = .38*module
            centers = [(size.root_d/2+radius+1j*pitch*t)*cmath.exp(1j*(root['rotation']-t))
                       for t in (i/4000 for i in range(-400,4001))]
            roots = [c for c in involute_curves(**params)
                     if c.get('equation',{}).get('equation',{}).get('kind')=='roundedRack']
            self.assertEqual(len(roots),2)
            for curve in roots:
                for i in range(81):
                    pt = value(curve,i/80)
                    if curve['equation'].get('mirror'):
                        pt = pt.conjugate()
                    gap = min(abs(pt-center) for center in centers)-radius
                    self.assertLess(abs(gap),tol)

        with self.assertRaisesRegex(ValueError,'tip land'):
            spur_cell(1,20,alpha,undercut=True,cutter_tip_coefficient=.9)

    def test_invalid_tooth_shapes_are_rejected(self):
        for params in [dict(teeth=4, shift=1.5), dict(teeth=4, shift=-1.5),
                       dict(teeth=20, backlash=2), dict(teeth=20, backlash=-3)]:
            with self.assertRaises(ValueError, msg=str(params)):
                spur_cell(module=1, pressure_angle=math.radians(20), **params)

    def test_straight_involute_call_sites_use_smooth_profiles(self):
        # Wiring regression: numerical checks alone cannot catch a spur caller
        # accidentally taking the old polygon sketch path.
        source = (Path(__file__).parents[1] / 'gear.fs').read_text()
        self.assertIn('involuteStations(pinionProfile,', source)
        self.assertIn('involuteStations(built,', source)
        for name in ('sunBuilt', 'planetBuilt', 'ringTooth'):
            self.assertIn('"spur" : ' + name + '.spur', source)
        self.assertIn('commitSpurProfile(context, id + "sk", st.spur,', source)


if __name__ == '__main__':
    unittest.main()
