"""Regression for a 20-tooth helical gear."""
import math
import unittest

import gear_math as g
from smooth_spline import involute_curves, value, analytic
from screw_gear import screw_surfaces, spline_value


class SmoothHelicalTests(unittest.TestCase):
    def test_equation_accuracy_simple_knots_and_closed_cell(self):
        worst=0
        for teeth in (8,20,60):
            for undercut in (False,True):
                for from_tool in (False,True):
                    params=dict(module=1,teeth=teeth,pressure_angle=math.radians(20),
                                helix=math.radians(20),from_tool=from_tool,undercut=undercut)
                    curves=involute_curves(**params)
                    for curve in curves:
                        if curve['degree']==3:
                            internal=curve['knots'][4:-4]
                            self.assertEqual(len(internal),len(set(internal)))
                        if 'equation' in curve:
                            for j in range(1001):
                                t=j/1000
                                worst=max(worst,abs(value(curve,t)-analytic(curve['equation'],t)[0]))
                    for a,b in zip(curves,curves[1:]):
                        self.assertLess(abs(value(a,1)-value(b,0)),1e-9)
                    last=value(curves[-1],1)
                    first=value(curves[0],0)*complex(math.cos(2*math.pi/teeth),math.sin(2*math.pi/teeth))
                    self.assertLess(abs(last-first),1e-9)
        self.assertLess(worst,.0005)
        print(f'Helical analytical profile deviation: {worst:.8f} mm')

    def test_twenty_tooth_twist_and_surface_accuracy(self):
        # External involute, m1, z20, b5, alpha20, beta20;
        # transverse module, zero shift, no undercut and no double helix.
        params=dict(module=1,teeth=20,pressure_angle=math.radians(20))
        curves=involute_curves(**params)
        points,_=g.involute_profile(**params)
        twist=5*math.tan(math.radians(20))/10
        self.assertAlmostEqual(math.degrees(twist),10.426979145920625)
        worst=0
        for double in (False,True):
            for sign in (-1,1):
                surfaces=screw_surfaces(points,20,5,twist,double,sign,curves=curves)
                for s in surfaces:
                    curve=s['curve']
                    for u in (0,.071,.37,.81,1):
                        xy=analytic(curve['equation'],u)[0] if 'equation' in curve else value(curve,u)
                        for v in (0,.19,.61,1):
                            rows=[spline_value(row,s['v_knots'],v) for row in s['grid']]
                            actual=spline_value(rows,curve['knots'],u,curve['degree'])
                            angle=s['start']+s['span']*v
                            expected=xy*complex(math.cos(angle),math.sin(angle))
                            worst=max(worst,math.dist(actual[:2],(expected.real,expected.imag)))
                            self.assertAlmostEqual(actual[2],sign*5*(s['half']+v)/s['halves'],places=10)
                if double:
                    n=len(surfaces)//2
                    for a,b in zip(surfaces[:n],surfaces[n:]):
                        self.assertLess(max(math.dist(x[-1],y[0]) for x,y in zip(a['grid'],b['grid'])),1e-10)
        self.assertLess(worst,.001)
        print(f'Helical surface deviation: {worst:.8f} mm')


if __name__=='__main__':
    unittest.main()
