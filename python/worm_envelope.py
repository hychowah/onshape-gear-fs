"""Cylindrical worm-wheel envelope in the wheel's local frame (axis Z).

The worm axis is global Z; the wheel axis is global X at (0,-a,0).
The wheel turns q=-hand*starts/teeth times the worm angle. Working flanks
satisfy n dot (v_worm-v_wheel)=0. Thread-tip edge sweeps join those flanks
to the root envelope. The outer cylinder truncates the generated teeth.
"""
import math
from functools import lru_cache

from gear_math import worm_dimensions


def worm_set_size(module, starts, teeth, diameter=None, axis_distance=None, clearance=0.25, wheel_shift=0):
    """Normal wheel shift is a radial offset of wheel_shift * module."""
    offset = module * wheel_shift
    def distance(d):
        return d / 2 + module * teeth / (2 * math.sqrt(1 - (module * starts / d) ** 2)) + offset
    if diameter is None:
        b = module * starts
        lo = max(math.sqrt(b * b + (module * teeth * b * b) ** (2 / 3)),
                 2 * ((1 + clearance) * module + 0.25))
        if axis_distance < distance(lo):
            raise ValueError('Axis distance is too small for this module, starts, tooth count and wheel profile shift')
        hi = 2 * (axis_distance - offset)
        for _ in range(55):
            mid = (lo + hi) / 2
            if distance(mid) < axis_distance:
                lo = mid
            else:
                hi = mid
        diameter = (lo + hi) / 2
    if diameter <= module * starts:
        raise ValueError('Worm diameter must exceed module times starts')
    angle = math.asin(module * starts / diameter)
    wheel_radius = module * teeth / (2 * math.cos(angle))
    return diameter, wheel_radius, diameter / 2 + wheel_radius + offset


def apply_wheel_backlash(hob, backlash):
    """Broaden the generating thread by the requested wheel pitch-circle play."""
    if backlash < 0:
        raise ValueError('Wheel backlash must be nonnegative')
    half_phase = math.pi * backlash / hob['lead']
    hob['phase'] -= half_phase
    hob['fall_start'] += 2 * half_phase
    if hob['fall_start'] <= hob['flank'] + 1e-10:
        raise ValueError('Wheel root-clearance cutter has no tip land')
    if hob['fall_start'] + hob['flank'] >= 2 * hob['half_pitch'] - 1e-10:
        raise ValueError('Wheel backlash leaves no land between generating threads')


class WormEnvelope:
    def __init__(self, module=1, starts=3, teeth=20, diameter=12, face=5,
                 pressure_angle=math.radians(20), clearance=0.25, head=0, left_handed=False, wheel_shift=0, backlash=0):
        self.module, self.starts, self.teeth, self.face = module, starts, teeth, face
        self.diameter = diameter
        self.d = worm_dimensions(module, starts, diameter, pressure_angle, clearance, head)
        self.wheel_shift = wheel_shift
        _, self.pitch_radius, self.center = worm_set_size(module, starts, teeth, diameter, wheel_shift=wheel_shift)
        self.outer = self.pitch_radius + (1 + head + wheel_shift) * module
        if self.center <= self.d['tip'] or self.outer <= 0:
            raise ValueError('Wheel profile shift leaves no positive wheel root or blank radius')
        self.q = -starts / teeth  # compute right handed; mirror local X for left handed
        self.kappa = 2 * math.pi / self.d['lead']
        apply_wheel_backlash(self.d, backlash)
        self.phase = self.d['phase']
        self.hand = -1 if left_handed else 1
        if face / 2 >= self.d['root'] * 0.9:
            raise ValueError('Wheel face is too wide for the worm root diameter')

    def contact(self, r, w, side):
        theta = -math.acos(w / r)
        b = (1 if side == 0 else -1) * self.d['flank'] / (self.d['tip'] - self.d['root'])
        A = self.phase + b * (r - self.d['root'])
        if side:
            A += self.d['fall_start'] + self.d['flank']
        den = -math.cos(theta) + r * math.sin(theta) * b
        if abs(den) < 1e-10:
            raise ValueError('Singular worm-wheel contact branch')
        z = (r / self.q + r * self.kappa * (r * math.sin(theta) + self.center)) / den
        phi = theta - A - self.kappa * z + math.pi / 2
        return self.to_wheel(r, theta, z, phi), z, phi

    def to_wheel(self, r, theta, z, phi):
        psi = self.q * phi
        y = self.center + r * math.sin(theta)
        return (math.sin(psi) * y - math.cos(psi) * z,
                math.cos(psi) * y + math.sin(psi) * z, r * math.cos(theta))

    def tip_edge(self, w, side, z):
        theta = -math.acos(w / self.d['tip'])
        A = self.phase + (self.d['flank'] if side == 0 else self.d['fall_start'])
        phi = theta - A - self.kappa * z + math.pi / 2
        return self.to_wheel(self.d['tip'], theta, z, phi)

    @lru_cache(maxsize=512)
    def slice(self, w):
        top = []
        ztip = []
        for side in (0, 1):
            tip, z, _ = self.contact(self.d['tip'], w, side)
            if math.hypot(*tip[:2]) >= self.outer:
                raise ValueError('Wheel face or addendum leaves no usable contact flank')
            hi = self.d['tip']
            found = False
            # The first intersection from the tip avoids the remote branch
            # beyond the pole of the equation of meshing.
            for i in range(1, 65):
                lo = self.d['tip'] + (self.d['root'] - self.d['tip']) * i / 64
                point, _, _ = self.contact(lo, w, side)
                if math.hypot(*point[:2]) >= self.outer:
                    found = True
                    break
                hi = lo
            if not found:
                raise ValueError('No contact flank reaches the wheel rim')
            for _ in range(45):
                mid = (lo + hi) / 2
                point, _, _ = self.contact(mid, w, side)
                if math.hypot(*point[:2]) >= self.outer:
                    lo = mid
                else:
                    hi = mid
            top.append((lo + hi) / 2)
            ztip.append(z)
        end0, _, _ = self.contact(top[0], w, 0)
        end1, _, _ = self.contact(top[1], w, 1)
        angles = [math.atan2(p[1], p[0]) for p in (end0, end1)]
        if not 0 < angles[0] - angles[1] < 2 * math.pi / self.teeth - 1e-5:
            raise ValueError('Generated tooth spaces overlap or cross; reduce face width/addendum')
        return dict(top=top, ztip=ztip, angles=angles)

    def point(self, part, u, v):
        w = self.face * (v - 0.5)
        row = self.slice(w)
        tip = self.d['tip']
        if part == 0:
            r = row['top'][0] + (tip - row['top'][0]) * u
            p = self.contact(r, w, 0)[0]
        elif part == 1:
            p = self.tip_edge(w, 0, row['ztip'][0] * (1 - u))
        elif part == 2:
            a, b = (self.tip_edge(w, side, 0) for side in (0, 1))
            theta0, theta1 = math.atan2(a[1], a[0]), math.atan2(b[1], b[0])
            theta = theta0 + (theta1 - theta0) * u
            rho = math.hypot(*a[:2])
            p = (rho * math.cos(theta), rho * math.sin(theta), w)
        elif part == 3:
            p = self.tip_edge(w, 1, row['ztip'][1] * u)
        elif part == 4:
            r = tip + (row['top'][1] - tip) * u
            p = self.contact(r, w, 1)[0]
        else:
            theta0 = row['angles'][1]
            theta1 = row['angles'][0] - 2 * math.pi / self.teeth
            theta = theta0 + (theta1 - theta0) * u
            p = (self.outer * math.cos(theta), self.outer * math.sin(theta), w)
        return self.hand * p[0], p[1], w


def check_envelope(model):
    """Reject a local contact branch that enters the swept worm volume."""
    d = model.d
    for iv in range(9):
        v = iv / 8
        w = model.face * (v - 0.5)
        floor_r = model.center - math.sqrt(d['tip'] ** 2 - w ** 2)
        for part in range(6):
            for u in (0, 0.5, 1):
                x, y, _ = model.point(part, u, v)
                x *= model.hand
                rho = math.hypot(x, y)
                if rho <= floor_r + 1e-9:
                    continue
                theta = math.atan2(y, x)
                limit = math.acos(floor_r / rho)
                phi_a = (math.pi/2 - theta - limit) / model.q
                phi_b = (math.pi/2 - theta + limit) / model.q
                n = max(16, math.ceil(abs(phi_b-phi_a) * model.starts * 64 / (2*math.pi)))
                if n > 4096:
                    raise ValueError('Tooth count requires too many contact checks')
                for j in range(n+1):
                    phi = phi_a + (phi_b-phi_a) * j/n
                    psi = model.q*phi
                    Y = math.cos(psi)*y + math.sin(psi)*x-model.center
                    Z = math.sin(psi)*y - math.cos(psi)*x
                    r = math.hypot(w,Y)
                    eta = (math.atan2(Y,w)-model.kappa*Z-phi+math.pi/2-model.phase) % (2*d['half_pitch'])
                    if eta < d['flank']:
                        tool_r = d['root']+(d['tip']-d['root'])*eta/d['flank']
                    elif eta < d['fall_start']:
                        tool_r = d['tip']
                    elif eta < d['fall_start']+d['flank']:
                        tool_r = d['tip']-(d['tip']-d['root'])*(eta-d['fall_start'])/d['flank']
                    else:
                        tool_r = d['root']
                    if tool_r-r > 0.0005:
                        raise ValueError('Worm-wheel envelope is undercut or self-interfering')


def _add(*terms):
    return tuple(sum(t[i] for t in terms) for i in range(3))


def _scale(p, k):
    return tuple(k * x for x in p)


def envelope_node(model, part, u, v):
    eps = 1e-4
    P = model.point(part, u, v)
    du = _scale(_add(model.point(part, u + eps, v), _scale(model.point(part, u - eps, v), -1)), 1 / (2 * eps))
    dv = _scale(_add(model.point(part, u, v + eps), _scale(model.point(part, u, v - eps), -1)), 1 / (2 * eps))
    mixed = _scale(_add(model.point(part, u + eps, v + eps), model.point(part, u - eps, v - eps),
                        _scale(model.point(part, u + eps, v - eps), -1), _scale(model.point(part, u - eps, v + eps), -1)), 1 / (4 * eps * eps))
    return P, du, dv, mixed


def envelope_grid(model, part, steps, node_cache=None):
    """One tensor Hermite patch; optional cache belongs to one fit/model."""
    return envelope_grid_nodes(model, part, [i/steps for i in range(steps+1)],
                               [i/steps for i in range(steps+1)], node_cache)


def envelope_grid_nodes(model, part, us, vs, node_cache=None):
    nodes = []
    for u in us:
        row = []
        for v in vs:
            key = part, u, v
            if node_cache is None:
                node = envelope_node(model, part, u, v)
            else:
                if key not in node_cache:
                    node_cache[key] = envelope_node(model, part, u, v)
                node = node_cache[key]
            row.append(node)
        nodes.append(row)
    grid = []
    for i in range(3 * (len(us)-1) + 1):
        ni = (i + 1) // 3
        ou = (us[ni+1]-us[ni])/3 if i%3==1 else -(us[ni]-us[ni-1])/3 if i%3==2 else 0
        row = []
        for j in range(3 * (len(vs)-1) + 1):
            nj = (j + 1) // 3
            ov = (vs[nj+1]-vs[nj])/3 if j%3==1 else -(vs[nj]-vs[nj-1])/3 if j%3==2 else 0
            P, du, dv, mixed = nodes[ni][nj]
            row.append(_add(P, _scale(du, ou), _scale(dv, ov), _scale(mixed, ou * ov)))
        grid.append(row)
    return grid


def envelope_grids(model, steps):
    """Tensor Hermite interpolation of one tooth cell, with shared V knots."""
    return [envelope_grid(model, part, steps) for part in range(getattr(model, 'parts', 6))]


def bezier_patch(grid, cell_u, cell_v, tu, tv):
    def basis(t):
        return ((1-t)**3, 3*t*(1-t)**2, 3*t*t*(1-t), t**3)
    bu, bv = basis(tu), basis(tv)
    return tuple(sum(bu[i] * bv[j] * grid[3*cell_u+i][3*cell_v+j][d]
                     for i in range(4) for j in range(4)) for d in range(3))


def fit_envelope(model, tolerance=0.001):
    check_envelope(model)
    for steps in (4, 8, 16):
        grids = envelope_grids(model, steps)
        error = 0
        for part, grid in enumerate(grids):
            for i in range(steps):
                for j in range(steps):
                    actual = bezier_patch(grid, i, j, 0.5, 0.5)
                    target = model.point(part, (i+0.5)/steps, (j+0.5)/steps)
                    error = max(error, math.dist(actual, target))
        if error < tolerance / 2:
            return grids, steps, error
    raise ValueError('Contact surface exceeds approximation tolerance; reduce face width')


class WheelSpaceCutter:
    """Bounded swept tooth space, subsequently intersected with a wheel blank.

    At each wheel radius and axial location, optimize the two angular limits
    of the worm's swept solid. This includes flank contact and thread-tip
    edges without assuming either survives all the way to the wheel sides.
    The roof and end caps are outside the actual blank.
    """
    parts = 4

    def __init__(self, module=1, starts=3, teeth=20, diameter=12, face=5,
                 pressure_angle=math.radians(20), clearance=0.25, head=0,
                 left_handed=False, wheel_shift=0, throated=False, rim_diameter=None, standard=False, backlash=0):
        self.module, self.starts, self.teeth = module, starts, teeth
        self.backlash = backlash
        self.blank_face, self.diameter = face, diameter
        self.d = worm_dimensions(module, starts, diameter, pressure_angle, clearance, head, standard)
        self.actual_worm = self.d.copy()
        if standard:
            # A hob with extended tip cuts wheel root clearance while keeping
            # the working flanks and reference thread thickness unchanged.
            extension = clearance * module
            slope = self.d['flank'] / (self.d['tip'] - self.d['root'])
            self.d['tip'] += extension
            self.d['flank'] += slope * extension
            self.d['fall_start'] -= slope * extension
        apply_wheel_backlash(self.d, backlash)
        self.wheel_shift = wheel_shift
        _, self.pitch_radius, self.center = worm_set_size(module, starts, teeth, diameter, wheel_shift=wheel_shift)
        self.outer = self.pitch_radius + (1 + head + wheel_shift) * module
        self.throated = throated
        self.throat = self.outer
        if throated:
            self.outer = rim_diameter / 2 if rim_diameter is not None else self.throat + module / 2
            if not self.throat < self.outer < self.center:
                raise ValueError('Wheel rim must exceed the throat and remain inside the center distance')
        if self.center <= self.d['tip'] or self.outer <= 0:
            raise ValueError('Wheel profile shift leaves no positive wheel root or blank radius')
        self.q = -starts / teeth
        self.kappa = 2 * math.pi / self.d['lead']
        self.phase = self.d['phase']
        self.direct_envelope = standard
        self.contact_slope = self.d['flank'] / (self.d['tip']-self.d['root']) / self.kappa
        self.hand = -1 if left_handed else 1
        gap = self.center - self.d['root'] - self.throat
        if gap <= 1e-5 or not 0 < self.center - self.throat < self.d['tip']:
            raise ValueError('Wide-wheel blank must clear the worm root cylinder; reduce addendum')
        self.margin = min(gap / 4, max(0.01, (self.d['tip']-self.d['root']) * 0.025))
        self.reach = math.sqrt(self.d['tip']**2 - (self.center - self.outer)**2)
        self.roof_radius = self.outer + gap / 2
        end = math.sqrt(self.d['tip']**2 - (self.center-self.outer-gap/4)**2)
        if throated:
            self.roof_radius = (self.center + self.outer) / 2
            if self.roof_radius >= self.center:
                raise ValueError('Wheel rim leaves no room for cutter closure')
            self.roof_circle = self.center - self.throat - gap / 2
            self.roof_blend_squared = 2*((self.center-self.throat)**2-self.roof_circle**2)*(
                (self.center-self.outer)**2-(self.center-self.roof_radius)**2)
            end = math.sqrt(self.d['tip']**2 - (self.center-self.outer-self.margin/2)**2)
        self.face = 2 * min(face / 2 + self.margin, end)
        self.axial_radius = math.sqrt(self.d['tip']**2 - (self.center-self.roof_radius)**2)
        self.axial_angle = math.asin(self.face/(2*self.axial_radius))
        if self.face / 2 >= self.d['tip'] * 0.999:
            raise ValueError('Wide-wheel cutter reaches the worm axis branch limit')

    def floor(self, w):
        return self.center - math.sqrt(self.d['tip']**2 - w*w)

    def roof(self, w):
        if self.throated:
            b = self.center - self.roof_radius
            a = self.roof_circle**2 - w*w
            return self.center - math.sqrt((a+b*b+math.sqrt((a-b*b)**2+self.roof_blend_squared))/2)
        return self.roof_radius

    def blank_radius(self, w):
        if not self.throated:
            return self.outer
        circle = self.center - self.throat
        return min(self.outer, self.center-math.sqrt(max(0,circle*circle-w*w)))

    def angular_value(self, rho, w, z, side):
        y = math.sqrt(max(0, rho*rho-z*z))
        r = math.hypot(w, self.center-y)
        b = (1 if side == 0 else -1) * self.d['flank'] / (self.d['tip']-self.d['root'])
        A = self.phase + b*(r-self.d['root'])
        if side:
            A += self.d['fall_start'] + self.d['flank']
        theta = math.atan2(y-self.center, w)
        phi = theta-A-self.kappa*z+math.pi/2
        angle = math.atan2(y, -z)-self.q*phi
        derivative = (1+self.q*self.kappa*y+self.q*z*(w/(r*r)+b*(self.center-y)/r))/y
        return angle, derivative

    def angular_derivative(self, rho, w, z, side):
        y = math.sqrt(max(0, rho*rho-z*z))
        r = math.hypot(w, self.center-y)
        b = (1 if side == 0 else -1) * self.d['flank'] / (self.d['tip']-self.d['root'])
        return (1+self.q*self.kappa*y+self.q*z*(w/(r*r)+b*(self.center-y)/r))/y

    @lru_cache(maxsize=131072)
    def angles(self, rho, w):
        if self.direct_envelope:
            if w < 0:
                high, low = self.angles(rho, -w)
                return [math.pi-low, math.pi-high]
            direct = self.direct_angles(rho, w)
            if direct is not None:
                return direct
        return self.swept_angles(rho, w)

    def contact_radius(self, x, w, side):
        """Direct rack-envelope radius and derivative in a wheel section.

        Method illustrated by Younseo Lee's supplied Worm Gear v2.0;
        rederived here for our normal-module convention and wheel frame.
        The contact normal passes through the reference pitch point.
        """
        r2 = x*x + w*w
        r = math.sqrt(r2)
        slope = self.contact_slope * (1 if side == 0 else -1)
        dx = -slope*x/r - w/(self.kappa*r2)
        if abs(dx) < 1e-14:
            return None
        ddx = -slope*w*w/(r2*r) + 2*w*x/(self.kappa*r2*r2)
        numerator = self.center-self.pitch_radius-x
        along = numerator/dx
        derivative = (-dx-numerator*ddx)/(dx*dx)
        y = x-self.center
        return along*along+y*y, 2*(along*derivative+y), along, dx

    @lru_cache(maxsize=65536)
    def contact_section(self, w, side):
        """Cache monotone radial branches once per axial section/flank.

        A pole can split the contact parameterization; use the swept solver
        for such sections rather than bridging it with an interpolated curve.
        """
        lo = math.sqrt(max(self.d['root']**2-w*w, 0))
        hi = math.sqrt(self.d['tip']**2-w*w)
        a, b = self.contact_radius(lo,w,side), self.contact_radius(hi,w,side)
        if a is None or b is None or a[3]*b[3] <= 0:
            return None
        points = [(lo,a[0])]
        previous, value = lo, a
        for i in range(1,17):
            x = lo+(hi-lo)*i/16
            current = self.contact_radius(x,w,side)
            if current is None:
                return None
            if current[1]*value[1] < 0:
                lower, upper, derivative = previous, x, value[1]
                for _ in range(40):
                    mid = (lower+upper)/2
                    at = self.contact_radius(mid,w,side)
                    if at[1]*derivative <= 0:
                        upper = mid
                    else:
                        lower, derivative = mid, at[1]
                root = (lower+upper)/2
                points.append((root,self.contact_radius(root,w,side)[0]))
            previous, value = x, current
        points.append((hi,b[0]))
        return points

    def direct_angles(self, rho, w):
        sections = [self.contact_section(w,side) for side in (0,1)]
        if any(section is None for section in sections):
            return None
        floor = self.floor(w)
        zmax = math.sqrt(max(0,rho*rho-floor*floor))
        target = rho*rho
        # At z = ±zmax both endpoints lie on the hob tip with y = floor.
        half_spread = abs(math.atan2(zmax, floor) + self.q*self.kappa*zmax)
        tip_theta = math.atan2(floor-self.center, w)
        angles = []
        for side in (0,1):
            tip_phase = self.phase + (self.d['flank'] if side == 0 else self.d['fall_start'])
            middle = math.pi/2-self.q*(tip_theta-tip_phase+math.pi/2)
            candidates = [middle+half_spread if side == 0 else middle-half_spread]
            for (lo,rl),(hi,rh) in zip(sections[side],sections[side][1:]):
                if not min(rl,rh) <= target <= max(rl,rh):
                    continue
                fl = rl-target
                x = (lo+hi)/2
                for _ in range(48):
                    at = self.contact_radius(x,w,side)
                    residual = at[0]-target
                    if abs(residual) < 1e-12:
                        break
                    if fl*residual <= 0:
                        hi = x
                    else:
                        lo, fl = x, residual
                    if hi-lo < 1e-12:
                        x = (lo+hi)/2
                        break
                    trial = x-residual/at[1] if at[1] else math.inf
                    x = trial if lo < trial < hi else (lo+hi)/2
                at = self.contact_radius(x,w,side)
                if abs(at[0]-target) > 1e-10*(1+target):
                    return None
                r = math.hypot(x,w)
                phase = self.phase + (1 if side == 0 else -1)*self.d['flank']/(self.d['tip']-self.d['root'])*(r-self.d['root'])
                if side:
                    phase += self.d['fall_start']+self.d['flank']
                rack_x = (math.atan2(w,x)-phase)/self.kappa
                shift = at[2]-rack_x
                angle = math.atan2(self.center-x,-at[2])-shift/self.pitch_radius
                angle += 2*math.pi*round((math.pi/2-angle)/(2*math.pi))
                candidates.append(angle)
            angles.append(max(candidates) if side == 0 else min(candidates))
        return angles

    def swept_angles(self, rho, w):
        """Original swept-solid solver, retained for poles and verification."""
        floor = self.floor(w)
        zmax = math.sqrt(max(0, rho*rho-floor*floor))
        angles = []
        for side in (0, 1):
            best = None
            za = -zmax
            aa, da = self.angular_value(rho, w, za, side)
            best = aa
            # Retain every stationary candidate, including multiple extrema.
            for i in range(1, 17):
                zb = -zmax + 2*zmax*i/16
                ab, db = self.angular_value(rho, w, zb, side)
                best = max(best, ab) if side == 0 else min(best, ab)
                if da*db < 0:
                    lo, hi, dlo = za, zb, da
                    for _ in range(36):
                        mid = (lo+hi)/2
                        dm = self.angular_derivative(rho, w, mid, side)
                        if dlo*dm <= 0:
                            hi = mid
                        else:
                            lo, dlo = mid, dm
                    candidate = self.angular_value(rho, w, (lo+hi)/2, side)[0]
                    best = max(best, candidate) if side == 0 else min(best, candidate)
                za, da = zb, db
            angles.append(best)
        return angles

    @lru_cache(maxsize=131072)
    def point(self, part, u, v):
        # One-sided continuation prevents zero endpoint derivatives caused by
        # the squared radial parameter in the centered finite differences.
        if u < 0:
            p, q = self.point(part, 0, v), self.point(part, -u, v)
            return tuple(2*a-b for a,b in zip(p,q))
        if u > 1:
            p, q = self.point(part, 1, v), self.point(part, 2-u, v)
            return tuple(2*a-b for a,b in zip(p,q))
        w = self.axial_radius*math.sin((2*v-1)*self.axial_angle)
        floor, roof = self.floor(w), self.roof(w)
        if part in (0, 2):
            t = 1-u if part == 0 else u
            rho = math.sqrt(floor*floor+(roof*roof-floor*floor)*t*t)
            theta = self.angles(rho,w)[0 if part == 0 else 1]
        else:
            rho = floor if part == 1 else roof
            a,b = self.angles(rho,w)
            theta = a+(b-a)*u if part == 1 else b+(a-b)*u
        return self.hand*rho*math.cos(theta), rho*math.sin(theta), w


def fit_throated_cutter(model):
    """Refine knot intervals where the curved blank makes fitting harder."""
    vs = [i/8 for i in range(9)]
    us_by_part = [vs, [0, 1], vs, [0, 1]]
    passed_cells = {}
    cache = {}
    def node(part,u,v):
        key=part,u,v
        if key not in cache:
            cache[key]=envelope_node(model,part,u,v)
        return cache[key]
    for _ in range(10):
        grids=[]
        bad_u = [set() for _ in range(4)]
        bad_v = set()
        worst=0
        for part in range(4):
            us = us_by_part[part]
            grid=envelope_grid_nodes(model,part,us,vs,cache)
            grids.append(grid)
            for i,(u0,u1) in enumerate(zip(us,us[1:])):
                for j,(v0,v1) in enumerate(zip(vs,vs[1:])):
                    key = part,u0,u1,v0,v1
                    if key in passed_cells:
                        worst = max(worst,passed_cells[key])
                        continue
                    error=max(math.dist(bezier_patch(grid,i,j,tu,tv),
                                        model.point(part,u0+(u1-u0)*tu,v0+(v1-v0)*tv))
                              for tu,tv in ((.5,.5),(.2113,.7887),(.7887,.2113)))
                    worst=max(worst,error)
                    if error < .000125:
                        passed_cells[key] = error
                        continue
                    u,v=(u0+u1)/2,(v0+v1)/2
                    exact=model.point(part,u,v)
                    a,b=node(part,u0,v),node(part,u1,v)
                    along_u=_add(_scale(_add(a[0],b[0]),.5),_scale(_add(a[1],_scale(b[1],-1)),(u1-u0)/8))
                    a,b=node(part,u,v0),node(part,u,v1)
                    along_v=_add(_scale(_add(a[0],b[0]),.5),_scale(_add(a[2],_scale(b[2],-1)),(v1-v0)/8))
                    eu,ev=math.dist(along_u,exact),math.dist(along_v,exact)
                    if eu>=ev or eu>.0000625: bad_u[part].add(i)
                    if ev>=eu or ev>.0000625: bad_v.add(j)
        if not any(bad_u) and not bad_v:
            return grids,(us_by_part,vs),worst
        def refine(values,marked):
            return [x for i,(a,b) in enumerate(zip(values,values[1:]))
                    for x in ([a,(a+b)/2] if i in marked else [a])] + [values[-1]]
        us_by_part = [refine(nodes,marked) for nodes,marked in zip(us_by_part,bad_u)]
        vs = refine(vs,bad_v)
        largest = max(map(len,us_by_part))
        if largest>129 or len(vs)>129 or largest*len(vs)>10000:
            break
    raise ValueError('Curved-wheel cutting surfaces exceed approximation tolerance')


def fit_space_cutter(model):
    node_cache = {}
    check_face = min(model.face, model.blank_face) if model.backlash > 0 else model.face
    sections = [check_face*(i/32-0.5) for i in range(33)]
    if model.backlash > 0 and model.throated:
        shoulder = math.sqrt((model.center-model.throat)**2 - (model.center-model.outer)**2)
        if shoulder < check_face/2:
            sections.extend((-shoulder, shoulder))
    for w in sections:
        rim = model.blank_radius(w)
        if model.floor(w) < rim:
            a,b = model.angles(rim,w)
            if a-b >= 2*math.pi/model.teeth-1e-5:
                raise ValueError('Generated tooth spaces remove the wheel top lands')
    if model.throated:
        return fit_throated_cutter(model)
    for steps in (4, 8, 16, 32, 64):
        grids, error = [], 0
        for part in range(4):
            grid = envelope_grid(model, part, steps, node_cache)
            grids.append(grid)
            for i in range(steps):
                for j in range(steps):
                    error = max(error, math.dist(bezier_patch(grid,i,j,0.5,0.5),
                                      model.point(part,(i+0.5)/steps,(j+0.5)/steps)))
                    if error >= 0.00025:
                        break
                if error >= 0.00025:
                    break
            if error >= 0.00025:
                break
        if error < 0.00025:
            return grids, steps, error
    raise ValueError('Wide-wheel cutting surfaces exceed approximation tolerance')
