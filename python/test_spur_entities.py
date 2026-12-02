"""Regression for vertical spur seams caused by separate sketch spans.

Checks the curve definitions and sketch wiring; does not run Onshape.
"""
import math
from pathlib import Path
import unittest

from smooth_spline import involute_curves, analytic, value


class SpurEntityTests(unittest.TestCase):
    def test_one_entity_per_flank_independent_of_refinement(self):
        counts=[]
        for module in (.1,1,30):
            for undercut in (False,True):
                curves=involute_curves(module=module,teeth=20,pressure_angle=math.radians(20),undercut=undercut)
                flanks=[c for c in curves if c.get('equation',{}).get('kind')=='bezier'
                        and c['equation']['equation']['kind']=='involute']
                self.assertEqual(len(flanks),2)
                # Two working flanks, two lands and two root transitions;
                # refining the curves must not create extra sketch entities.
                self.assertEqual(len(curves),6)
                counts.append(sum(len(c['controls']) for c in flanks))
                for c in flanks:
                    self.assertGreater(len(c['samples']),2)
                    self.assertEqual(c['parameters'][0],0)
                    self.assertEqual(c['parameters'][-1],1)
                    for a,b in zip(c['parameters'],c['parameters'][1:]):
                        self.assertLess(a,b)
        self.assertGreater(max(counts),min(counts))

    def test_sketch_samples_and_tangents_match_profile_equations(self):
        for undercut in (False,True):
            curves=involute_curves(module=1,teeth=20,pressure_angle=math.radians(20),undercut=undercut)
            for c in curves:
                spec=c.get('equation')
                if not spec or spec['kind']=='arc':
                    continue
                for t,p in zip(c['parameters'],c['samples']):
                    self.assertLess(abs(p-analytic(spec,t)[0]),1e-12)
                    self.assertLess(abs(value(c,t)-p),1e-10)
                self.assertLess(abs(c['start_derivative']-analytic(spec,0)[1]),1e-12)
                self.assertLess(abs(c['end_derivative']-analytic(spec,1)[1]),1e-12)

    def test_spur_and_helical_paths_share_merged_curves(self):
        source=(Path(__file__).parents[1]/'gear.fs').read_text()
        spur=source.split('function commitSpurProfile(',1)[1].split('function involuteStations(',1)[0]
        self.assertIn('const cell = involuteSmoothCurves(p);',spur)
        self.assertNotIn('skBezier(',spur)
        self.assertIn('sketchSpurCurve(sk, name, curve, rotation)',spur)
        writer=source.split('function sketchSpurCurve(',1)[1].split('function commitSpurProfile(',1)[0]
        self.assertEqual(writer.count('skFitSpline('),1)
        for field in ('parameters','startDerivative','endDerivative'):
            self.assertIn('"'+field+'"',writer)
        self.assertIn('st.spur is map ? involuteSmoothCurves(st.spur)',source)


if __name__=='__main__':
    unittest.main()
