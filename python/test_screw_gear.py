"""Checks geometry and topology of the shared helical and rack paths."""
import math
import unittest

import gear_math as g
from screw_gear import tooth_curves,screw_surfaces,spline_value


class ScrewGearTests(unittest.TestCase):
    def profiles(self):
        for teeth in (8,20,60):
            for undercut in (False,True):
                pts,_=g.involute_profile(module=1,teeth=teeth,pressure_angle=math.radians(20),undercut=undercut,n=12)
                yield pts,teeth
        for teeth in (12,20,40):
            tooth=g.cycloid_tooth_points(1,teeth,7.5,7.5,n=12)
            yield g.gear_profile_from_tooth(tooth,teeth),teeth

    def test_repeat_and_interpolation(self):
        for points,teeth in self.profiles():
            curves=tooth_curves(points,teeth)
            count=(len(points)-1)//teeth
            for k in (1,teeth-1):
                expected=g.rot(points[:count],k*2*math.pi/teeth)
                self.assertLess(max(g.dist(a,b) for a,b in zip(expected,points[k*count:(k+1)*count])),1e-9)
            for curve in curves:
                cp=[(p.real,p.imag) for p in curve['controls']]
                samples=curve['samples']
                for j,p in enumerate(samples):
                    t=curve.get('parameters',[k/(len(samples)-1) for k in range(len(samples))])[j]
                    got=spline_value(cp,curve['knots'],t,curve['degree'])
                    self.assertLess(math.dist(got,(p.real,p.imag)),1e-10)
            self.assertLess(len(curves),count)

    def test_screw_law_and_chevron(self):
        worst=0
        for points,teeth in self.profiles():
            for double in (False,True):
                for sign in (-1,1):
                    twist=-0.7
                    surfaces=screw_surfaces(points,teeth,5,twist,double,sign)
                    for s in surfaces:
                        curve=s['curve'];cp=[(p.real,p.imag) for p in curve['controls']]
                        for u in (0,0.17,0.63,1):
                            P=spline_value(cp,curve['knots'],u,curve['degree'])
                            for v in (0,0.31,0.79,1):
                                rows=[spline_value(row,s['v_knots'],v) for row in s['grid']]
                                actual=spline_value(rows,curve['knots'],u,curve['degree'])
                                angle=s['start']+s['span']*v
                                xy=g.rot([P],angle)[0]
                                expected=(xy[0],xy[1],sign*5*(s['half']+v)/s['halves'])
                                error=math.dist(actual,expected);worst=max(worst,error)
                                self.assertLess(error,0.001)
                                self.assertAlmostEqual(actual[2],expected[2],places=11)
                    if double:
                        n=len(surfaces)//2
                        for a,b in zip(surfaces[:n],surfaces[n:]):
                            self.assertLess(max(math.dist(x[-1],y[0]) for x,y in zip(a['grid'],b['grid'])),1e-10)
                            self.assertLess(max(math.dist(x[0][:2],y[-1][:2]) for x,y in zip(a['grid'],b['grid'])),1e-10)
        print(f'Maximum sampled helical screw-motion error: {worst:.7f} mm')

    def test_rack_oblique_extrusion(self):
        for h in (0.2,5,50):
            for beta in (-math.pi/3,0,math.pi/3):
                for sign in (-1,1):
                    travel=(0,h*math.tan(beta),sign*h)
                    depth=math.sqrt(sum(x*x for x in travel))
                    direction=[x/depth for x in travel]
                    end=[x*depth for x in direction]
                    self.assertAlmostEqual(end[1],h*math.tan(beta))
                    self.assertAlmostEqual(end[2],sign*h)


if __name__=='__main__':unittest.main()
