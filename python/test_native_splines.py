"""Removing redundant Hermite knots must preserve the actual surfaces.

The Python equation models retain their Bezier grids for local error checks.
FeatureScript compacts those grids immediately before the CAD kernel call.
"""
import math
import unittest

import gear_math as g
from screw_gear import screw_surfaces, spline_value
from smooth_spline import involute_curves
from worm_envelope import WormEnvelope, fit_envelope, WheelSpaceCutter, fit_space_cutter, worm_set_size


def compact(points):
    return [p for i,p in enumerate(points) if i==0 or i==len(points)-1 or i%3]


def knots(spans):
    return [0]*4+[i/spans for i in range(1,spans) for _ in range(2)]+[1]*4


def surface(grid,uk,vk,u,v,degree=3):
    return spline_value([spline_value(row,vk,v) for row in grid],uk,u,degree)


class NativeSplineTests(unittest.TestCase):
    def compare(self,grid,uk,vk,compact_u=True,degree=3):
        rows=compact(grid) if compact_u else grid
        reduced=[compact(row) for row in rows]
        u_new=knots((len(grid)-1)//3) if compact_u else uk
        v_new=knots((len(grid[0])-1)//3)
        self.assertEqual(len(u_new),len(reduced)+degree+1)
        self.assertEqual(len(v_new),len(reduced[0])+4)
        self.assertLessEqual(max(v_new.count(t) for t in set(v_new) if 0<t<1) if len(v_new)>8 else 0,2)
        for u in (0,.019,.17,.391,.731,1):
            for v in (0,.029,.271,.513,.891,1):
                old=surface(grid,uk,vk,u,v,degree)
                new=surface(reduced,u_new,v_new,u,v,degree)
                self.assertLess(math.dist(old,new),1e-9)

    def test_worm_surfaces_unchanged(self):
        for p in g.worm_surface_data(.3,1,6.087958066416931,math.radians(20),5+2*math.pi*.3):
            self.compare(p['grid'],p['u_knots'],p['v_knots'])

    def test_worm_shell_boundaries(self):
        # Preconditions for sewing: every longitudinal edge has one matching
        # neighbour, leaving two planar, closed, non-folding end loops.
        # Include the reported opEnclose failure and the three-start case.
        for module,starts,diameter,face in ((.3,1,6.087958066416931,5),(1,3,12,5)):
            height=face+2*math.pi*module
            for left in (False,True):
                patches=g.worm_surface_data(module,starts,diameter,math.radians(20),height,left)
                grids=[[compact(row) for row in compact(p['grid'])] for p in patches]
                for grid,following in zip(grids,grids[1:]+grids[:1]):
                    self.assertEqual(len(grid[-1]),len(following[0]))
                    self.assertLess(max(math.dist(a,b) for a,b in zip(grid[-1],following[0])),1e-10)
                for end,z in ((0,0),(-1,height)):
                    loop=[]
                    for grid,p in zip(grids,patches):
                        controls=[row[end] for row in grid]
                        self.assertTrue(all(abs(point[2]-z)<1e-12 for point in controls))
                        loop.extend(spline_value(controls,knots(p['u_steps']),j/32) for j in range(32))
                    sweep=0
                    for a,b in zip(loop,loop[1:]+loop[:1]):
                        angle=math.atan2(a[0]*b[1]-a[1]*b[0],a[0]*b[0]+a[1]*b[1])
                        self.assertGreater(angle,0)
                        sweep+=angle
                    self.assertAlmostEqual(sweep,2*math.pi,places=10)

    def test_wheel_and_wide_cutter_unchanged(self):
        grids,n,_=fit_envelope(WormEnvelope())
        for grid in grids:
            self.compare(grid,g.worm_spline_knots(n),g.worm_spline_knots(n))
        d,_,_=worm_set_size(.3,1,33,axis_distance=8)
        grids,n,_=fit_space_cutter(WheelSpaceCutter(module=.3,starts=1,teeth=33,diameter=d,face=5))
        for grid in grids:
            self.compare(grid,g.worm_spline_knots(n),g.worm_spline_knots(n))

    def test_helical_rotation_unchanged(self):
        params=dict(module=1,teeth=20,pressure_angle=math.radians(20))
        points,_=g.involute_profile(**params)
        curves=involute_curves(**params)
        for twist in (.18198511713310117,2.1,-4):
            for p in screw_surfaces(points,20,5,twist,True,curves=curves):
                self.compare(p['grid'],p['curve']['knots'],p['v_knots'],False,p['curve']['degree'])


if __name__=='__main__':
    unittest.main()
