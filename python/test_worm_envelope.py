"""Independent contact, swept-clearance, and surface tests for the worm wheel."""
import math
import unittest

from worm_envelope import WormEnvelope, worm_set_size, fit_envelope, bezier_patch, check_envelope


class EnvelopeTests(unittest.TestCase):
    def test_pitch_and_axis_distance(self):
        for starts in (1, 2, 3, 6):
            diameter, radius, center = worm_set_size(1, starts, 20, diameter=12)
            lead = math.pi * diameter * math.tan(math.asin(starts / diameter))
            self.assertAlmostEqual(lead * 20 / starts, 2 * math.pi * radius)
            solved, r2, a2 = worm_set_size(1, starts, 20, axis_distance=center)
            self.assertAlmostEqual(solved, diameter)
            self.assertAlmostEqual(r2, radius)
            self.assertAlmostEqual(a2, center)
        with self.assertRaises(ValueError):
            worm_set_size(1, 3, 20, axis_distance=5)

    def test_equation_of_meshing(self):
        for starts in (1, 3, 6):
            model = WormEnvelope(starts=starts, diameter=24 if starts==6 else 12)
            for hand in (1, -1):
                for w in (-2.5, 0, 2.5):
                    row = model.slice(w)
                    for side in (0, 1):
                        for u in (0, 0.23, 0.71, 1):
                            r = row['top'][side] + (model.d['tip'] - row['top'][side]) * u
                            _, z, phi = model.contact(r, w, side)
                            theta = -math.acos(w / r)
                            z *= hand
                            c, s = math.cos(theta), math.sin(theta)
                            b = (1 if side == 0 else -1) * model.d['flank'] / (model.d['tip']-model.d['root'])
                            # Cross product of analytic worm surface tangents.
                            sr = (c-r*s*b, s+r*c*b, 0)
                            sz = (-hand*r*s*model.kappa, hand*r*c*model.kappa, 1)
                            normal = (sr[1], -sr[0], sr[0]*sz[1]-sr[1]*sz[0])
                            q = -hand * starts / model.teeth
                            vrel = (-r*s, r*c+q*z, -q*(r*s+model.center))
                            residual = sum(a*b for a,b in zip(normal, vrel))
                            self.assertAlmostEqual(residual, 0, places=10)

    def test_generated_boundary_does_not_enter_rotating_worm(self):
        worst = 0
        for starts in (1, 3, 6):
            model = WormEnvelope(starts=starts, diameter=24 if starts==6 else 12)
            d = model.d
            for w in (-2.5, 0, 2.5):
                for part in range(6):
                    for u in (0, 0.25, 0.5, 0.75, 1):
                        x, y, _ = model.point(part, u, w / model.face + 0.5)
                        for ip in range(129):
                            phi = -4*math.pi + 8*math.pi*ip/128
                            psi = model.q*phi
                            Y = math.cos(psi)*y + math.sin(psi)*x - model.center
                            Z = math.sin(psi)*y - math.cos(psi)*x
                            radius = math.hypot(w,Y)
                            eta = (math.atan2(Y,w) - model.kappa*Z - phi + math.pi/2 - model.phase) % (2*d['half_pitch'])
                            if eta < d['flank']:
                                limit = d['root']+(d['tip']-d['root'])*eta/d['flank']
                            elif eta < d['half_pitch']:
                                limit = d['tip']
                            elif eta < d['half_pitch']+d['flank']:
                                limit = d['tip']-(d['tip']-d['root'])*(eta-d['half_pitch'])/d['flank']
                            else:
                                limit = d['root']
                            if limit-radius > worst:
                                worst = limit-radius

        self.assertLess(worst, 0.001)
        print(f'Maximum sampled analytic wheel/worm penetration: {worst:.7f} mm')

    def test_surface_accuracy_boundaries_handedness(self):
        worst = 0
        for starts in (1, 3, 6):
            model = WormEnvelope(starts=starts, diameter=24 if starts==6 else 12)
            grids, steps, _ = fit_envelope(model)
            for part, grid in enumerate(grids):
                next_grid = grids[(part+1)%6]
                end = next_grid[0]
                if part == 5:
                    angle = -2*math.pi/model.teeth
                    c,s = math.cos(angle),math.sin(angle)
                    end = [(c*x-s*y,s*x+c*y,z) for x,y,z in end]
                self.assertLess(max(math.dist(a,b) for a,b in zip(grid[-1],end)), 1e-9)
                # Off-center points were not used by the fit acceptance check.
                for i in range(steps):
                    for j in range(steps):
                        for tu,tv in ((0.2113,0.7887),(0.7887,0.2113)):
                            got = bezier_patch(grid,i,j,tu,tv)
                            ref = model.point(part,(i+tu)/steps,(j+tv)/steps)
                            worst = max(worst,math.dist(got,ref))
                            self.assertAlmostEqual(got[2],ref[2],places=10)
            left = WormEnvelope(starts=starts,diameter=model.diameter,left_handed=True)
            for part in range(6):
                a,b = model.point(part,0.37,0.61),left.point(part,0.37,0.61)
                self.assertAlmostEqual(a[0],-b[0]); self.assertEqual(a[1:],b[1:])
        self.assertLess(worst,0.001)
        print(f'Maximum sampled wheel B-spline error: {worst:.7f} mm')

    def test_interfering_branch_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'undercut or self-interfering'):
            check_envelope(WormEnvelope(starts=6,diameter=12))
        check_envelope(WormEnvelope(starts=3,diameter=12))
        check_envelope(WormEnvelope(starts=6,diameter=24))

    def test_invalid_face(self):
        with self.assertRaises(ValueError):
            WormEnvelope(face=20)


if __name__=='__main__':
    unittest.main()
