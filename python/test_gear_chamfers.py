"""Check the FeatureScript wiring for end selection, placement, and bore visibility."""
from pathlib import Path
import re
import unittest


FS = Path(__file__).resolve().parents[1] / "featurescript"


class GearEndChamferTests(unittest.TestCase):
    def test_cutter_diagonal_crosses_each_rim_at_the_requested_setbacks(self):
        # The sketch's scalar and vector coordinate expressions are also valid
        # Python arithmetic. Evaluate those expressions with millimeters as the
        # length unit, then intersect the emitted triangle with the nominal part.
        source = (FS / "gear_chamfers.fs").read_text()
        sketch = source.split("function sketchEndChamfer(", 1)[1].split("skLineSegment", 1)[0]
        assignments = re.findall(r"const (\w+) = ([^;]+);", sketch)
        for radius, z, radial, axial, setback in [(11, 0, -1, 1, .25), (11, 16, -1, -1, .6),
                                                   (2, 0, 1, 1, .4), (2, 16, 1, -1, .15),
                                                   (32.4, 0, 1, 1, .30), (37, 5, -1, -1, .50)]:
            for margin in (.01, 1):
                coords = dict(radius=radius, z=z, radialSign=radial, axialSign=axial,
                              setback=setback, margin=margin, v2=complex, min=min, millimeter=1)
                for name, expression in assignments:
                    coords[name] = eval(expression, {"__builtins__": {}}, coords)
                a, c = coords['a'], coords['c']
                slope = (c.real - a.real) / (c.imag - a.imag)
                self.assertAlmostEqual(a.real + slope*(z-a.imag), radius + radial*setback)
                self.assertAlmostEqual(a.imag + (radius-a.real)/slope, z + axial*setback)
                self.assertLess((coords['b'].real-radius)*radial, 0)
                self.assertLess((coords['b'].imag-z)*axial, 0)

    def test_cut_uses_the_placed_gear_body_before_the_offset_mate(self):
        source = (FS / "involute.fs").read_text()
        build = source.index('const body = makeSolid(')
        cut = source.index('cutGearEndChamfers(context, id + "endChamfers", body, place, zSign,')
        mate = source.index('"owner" : body', cut)
        self.assertLess(build, cut)
        self.assertLess(cut, mate)
        self.assertIn('else if (definition.endChamfers == true)', source[build:cut])

    def test_far_rims_follow_full_shaft_and_hidden_bore_sizes_are_ignored(self):
        source = (FS / "gear_chamfers.fs").read_text()
        self.assertIn('length += mm(definition.runoutLength + definition.plainShaftLength)', source)
        self.assertIn('zSign * place.zAxis', source)
        for rim in ('nearBore', 'farBore'):
            self.assertIn(f'{rim} = bored ? mm(definition.{rim}Chamfer) : 0', source)
        # Each sketch triangle has its own input dimension, radius and inward direction.
        for end, z, axial in [('near', '0', '1'), ('far', 'length', '-1')]:
            for rim, role, radial in [('Tip', 'outer', '-1'), ('Bore', 'inner', '1')]:
                key = end + rim
                self.assertIn(f'"{key}", {role}.radius, {z}, {radial}, {axial}, {role}.{end}, margin', source)

    def test_ring_paths_use_internal_tip_and_as_built_outside_radii(self):
        gear = (FS / 'gear_feature.fs').read_text()
        planetary = (FS / 'planetary.fs').read_text()
        for entry in (gear, planetary):
            self.assertEqual(entry.count('ringChamferParameters(definition);'), 1)
        self.assertRegex(gear, r'if \(definition\.gearType == GearType\.INTERNAL \|\| '
                               r'definition\.gearType == GearType\.PLANETARY\)\s+ringChamferParameters\(definition\)')
        standalone = (FS / 'involute.fs').read_text()
        self.assertIn('body, place, zSign, circles[0].radius, built.size.df / 2, definition)', standalone)
        self.assertIn('ringBody, ringPlace, zSign, ringOuter, ringTooth.size.df / 2, definition)', planetary)
        source = (FS / 'gear_chamfers.fs').read_text().split('function cutRingEndChamfers(', 1)[1]
        adapter = source.split('function cutGearRims(', 1)[0]
        self.assertIn('if (definition.ringEndChamfers != true)', adapter)
        for radius, rim in [('outerRadius', 'Outside'), ('toothTipRadius', 'Tip')]:
            self.assertIn(f'"radius" : {radius}, "near" : mm(definition.nearRing{rim}), '
                          f'"far" : mm(definition.farRing{rim})', adapter)
