"""Wide-wheel clipping regression, including the fine-pitch 0.3/33/1/5/8 case."""
import math
import unittest

from worm_envelope import WheelSpaceCutter, worm_set_size, fit_space_cutter, bezier_patch


def worm_penetration(m, point, phi):
    x,y,w = point
    x *= m.hand
    psi = m.q*phi
    Y = math.cos(psi)*y + math.sin(psi)*x-m.center
    Z = math.sin(psi)*y-math.cos(psi)*x
    radius = math.hypot(w,Y)
    eta = (math.atan2(Y,w)-m.kappa*Z-phi+math.pi/2-m.phase) % (2*m.d['half_pitch'])
    f,h = m.d['flank'],m.d['half_pitch']
    fraction = eta/f if eta < f else 1 if eta < h else 1-(eta-h)/f if eta < h+f else 0
    return m.d['root']+(m.d['tip']-m.d['root'])*fraction-radius


class WideWheelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        diameter,_,_=worm_set_size(.3,1,33,axis_distance=8)
        cls.model=WheelSpaceCutter(module=.3,starts=1,teeth=33,diameter=diameter,face=5)
        cls.grids,cls.steps,cls.error=fit_space_cutter(cls.model)

    def test_requested_dimensions_and_external_caps(self):
        m=self.model
        self.assertEqual(m.blank_face,5)
        self.assertAlmostEqual(m.center,8)
        self.assertEqual(m.teeth,33)
        self.assertAlmostEqual(m.diameter,6.087958066416931)
        self.assertLess(m.face,m.blank_face)
        self.assertGreater(m.floor(m.face/2),m.outer+.01)
        self.assertGreater(m.roof(0),m.outer)
        self.assertLess(m.roof(0),m.center-m.d['root'])
        # The entire blank rim at either actual side face clears the worm's
        # circumscribed cylinder, regardless of either body's rotation.
        self.assertGreater(math.hypot(m.blank_face/2,m.center-m.outer),m.d['tip'])

    def test_fitted_surface_accuracy_and_closed_seams(self):
        m,n=self.model,self.steps
        worst=0
        for part,g in enumerate(self.grids):
            nxt=self.grids[(part+1)%4]
            self.assertLess(max(math.dist(a,b) for a,b in zip(g[-1],nxt[0])),1e-9)
            for i in range(n):
                for j in range(n):
                    for tu,tv in ((.2113,.7887),(.7887,.2113)):
                        got=bezier_patch(g,i,j,tu,tv)
                        exact=m.point(part,(i+tu)/n,(j+tv)/n)
                        worst=max(worst,math.dist(got,exact))
            for row in g:
                self.assertAlmostEqual(row[0][2],-m.face/2,places=10)
                self.assertAlmostEqual(row[-1][2],m.face/2,places=10)
        self.assertLess(worst,.0005)
        print(f'Wide-wheel off-grid surface deviation: {worst:.8f} mm')

    def test_angular_extremes_contain_dense_worm_sections(self):
        m=self.model
        for w in (-1.7,-1.2,0,.8,1.6):
            floor=m.floor(w)
            for fraction in (.01,.2,.65,1):
                rho=floor+(m.outer-floor)*fraction
                hi,lo=m.angles(rho,w)
                zmax=math.sqrt(rho*rho-floor*floor)
                for j in range(1001):
                    z=zmax*(2*j/1000-1)
                    # Independent transform from points on each actual worm
                    # flank into the wheel frame; no derivative/root solver.
                    y=math.sqrt(rho*rho-z*z)
                    radius=math.hypot(w,m.center-y)
                    theta=math.atan2(y-m.center,w)
                    for side in (0,1):
                        a=m.phase+m.d['flank']*(radius-m.d['root'])/(m.d['tip']-m.d['root'])
                        if side:
                            a=m.phase+m.d['half_pitch']+m.d['flank']-m.d['flank']*(radius-m.d['root'])/(m.d['tip']-m.d['root'])
                        phi=theta-a-m.kappa*z+math.pi/2
                        psi=m.q*phi
                        X=math.sin(psi)*y-math.cos(psi)*z
                        Y=math.cos(psi)*y+math.sin(psi)*z
                        angle=math.atan2(Y,X)
                        self.assertLessEqual(angle,hi+1e-10)
                        self.assertGreaterEqual(angle,lo-1e-10)

    def test_fitted_retained_boundary_clears_rotating_worm(self):
        m,n=self.model,self.steps
        worst=0
        for part in (0,1,2):
            grid=self.grids[part]
            for i in range(n):
                for j in range(n):
                    point=bezier_patch(grid,i,j,.37,.61)
                    rho=math.hypot(*point[:2])
                    if rho > m.outer:
                        continue
                    # Angular contact window from the worm tip cylinder.
                    floor=m.floor(point[2])
                    if rho <= floor:
                        continue
                    theta=math.atan2(point[1],point[0])
                    limit=math.acos(floor/rho)
                    pa=(math.pi/2-theta-limit)/m.q
                    pb=(math.pi/2-theta+limit)/m.q
                    for k in range(129):
                        worst=max(worst,worm_penetration(m,point,pa+(pb-pa)*k/128))
        self.assertLess(worst,.0005)
        print(f'Wide-wheel fitted boundary penetration: {worst:.8f} mm')

    def test_handedness_and_body_width_do_not_change_central_teeth(self):
        m=self.model
        for face in (5,8):
            left=WheelSpaceCutter(module=.3,starts=1,teeth=33,diameter=m.diameter,face=face,left_handed=True)
            for part in range(4):
                a,b=m.point(part,.37,.61),left.point(part,.37,.61)
                self.assertAlmostEqual(a[0],-b[0])
                self.assertEqual(a[1:],b[1:])


if __name__=='__main__':
    unittest.main()
