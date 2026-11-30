"""Gear profiles matching the FreeCAD Gear workbench (freecad.gears / pygears).

Lengths are plain numbers in one consistent unit (millimetres when called
from the FeatureScript, which converts at the sketch boundary). Angles are
radians. The involute, cycloid, lantern, crown, and hypocycloid
constructions follow looooo/freecad.gears 1.4. Legacy worms follow Janssen’s
Getriebe.scad v2.3, with configurable clearance and addendum.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def rot(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return [(x * c - y * s, x * s + y * c) for x, y in points]


def reflect_x(points):
    return [(x, -y) for x, y in points]


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def linspace(a, b, n):
    if n <= 1:
        return [a]
    return [a + (b - a) * i / (n - 1) for i in range(n)]


def find_root(x0, f, df, epsilon=2e-10, max_iter=100):
    x = x0
    for _ in range(max_iter):
        fx = f(x)
        if abs(fx) < epsilon:
            return x
        dfx = df(x)
        if dfx == 0:
            return None
        x = x - fx / dfx / 2.0
    return None


def inv(alpha):
    return math.tan(alpha) - alpha


def operating_pressure_angle(alpha, x1, x2, z1, z2):
    """External pair. Returns (center_distance_over_module, alpha_w)."""
    target = inv(alpha) + 2 * math.tan(alpha) * (x1 + x2) / (z1 + z2)

    def f(x):
        return inv(x) - target

    def df(x):
        return 1.0 / math.cos(x) - 1.0

    alpha_w = find_root(alpha, f, df)
    dist_over_m = (z1 + z2) / 2.0 * math.cos(alpha) / math.cos(alpha_w)
    return dist_over_m, alpha_w


def operating_internal(alpha, x_ring, x_pinion, z_ring, z_pinion):
    delta = z_ring - z_pinion
    target = inv(alpha) + 2 * math.tan(alpha) * (x_ring - x_pinion) / delta

    def f(x):
        return inv(x) - target

    def df(x):
        return 1.0 / math.cos(x) - 1.0

    alpha_w = find_root(alpha, f, df)
    dist_over_m = delta / 2.0 * math.cos(alpha) / math.cos(alpha_w)
    return dist_over_m, alpha_w


@dataclass
class InvoluteSize:
    module_t: float
    module_n: float
    alpha_t: float
    pitch_d: float
    tip_d: float
    root_d: float
    base_d: float
    pitch: float


def involute_size(module, teeth, pressure_angle, shift, clearance, head, helix, from_tool):
    if from_tool:
        alpha_t = math.atan(math.tan(pressure_angle) / math.cos(helix))
        module_t = module / math.cos(helix)
        module_n = module
    else:
        alpha_t = pressure_angle
        module_t = module
        module_n = module
    pitch_d = teeth * module_t
    tip_d = pitch_d + 2.0 * module_n + 2.0 * (shift + head) * module_n
    root_d = pitch_d - 2.0 * module_n - 2.0 * clearance * module_n + 2.0 * shift * module_n
    base_d = pitch_d * math.cos(alpha_t)
    return InvoluteSize(module_t, module_n, alpha_t, pitch_d, tip_d, root_d, base_d, module_t * math.pi)


def _segment_trim(undercut, involute_from_tip):
    """Match pygears.trimfunc(undercut, involute_reversed).

    Returns (undercut_to_hit, hit_to_tip) or None.
    """
    for i in range(len(undercut) - 1):
        i0 = undercut[i]
        i1 = undercut[i + 1]
        for j in range(len(involute_from_tip) - 1):
            j0 = involute_from_tip[j]
            j1 = involute_from_tip[j + 1]
            # trim(j0, j1, i0, i1): first segment is the reversed involute
            hit = _seg_hit(j0, j1, i0, i1)
            if hit is None:
                continue
            left = [undercut[0]] if i == 0 else undercut[:i]
            left = left + [hit]
            back = [involute_from_tip[0]] if j == 0 else involute_from_tip[j::-1]
            return left, [hit] + list(back)
    return None


def _seg_hit(p1, p2, p3, p4):
    """Intersection of segment p1-p2 with segment p3-p4, or None.

    Same linear system as pygears.trim: g*(p1-p2) + h*(p4-p3) = p1-p3.
    """
    a1x, a1y = p1
    a2x, a2y = p2
    a3x, a3y = p3
    a4x, a4y = p4
    if (a1x == a2x and a1y == a2y) or (a3x == a4x and a3y == a4y):
        return None
    c0x, c0y = a1x - a2x, a1y - a2y
    c1x, c1y = a4x - a3x, a4y - a3y
    bx, by = a1x - a3x, a1y - a3y
    det = c0x * c1y - c1x * c0y
    if abs(det) < 1e-14:
        return None
    g = (bx * c1y - c1x * by) / det
    h = (c0x * by - bx * c0y) / det
    if 0.0 < g < 1.0 and 0.0 < h < 1.0:
        return (a1x + g * (a2x - a1x), a1y + g * (a2y - a1y))
    return None


def involute_tooth_points(
    module,
    teeth,
    pressure_angle,
    shift=0.0,
    clearance=0.25,
    head=0.0,
    helix=0.0,
    backlash=0.0,
    from_tool=False,
    undercut=False,
    n=12,
):
    """Open chain for one tooth, tooth centered on +x. Same construction as InvoluteTooth.points."""
    sz = involute_size(module, teeth, pressure_angle, shift, clearance, head, helix, from_tool)
    d, da, df, dg, dw = sz.pitch_d, sz.tip_d, sz.root_d, sz.base_d, sz.pitch_d
    phipart = 2 * math.pi / teeth
    undercut_end = math.sqrt(max(-(df ** 2) + da ** 2, 0.0)) / da
    undercut_rot = -df / dw * math.tan(
        math.atan(
            (2 * ((sz.module_t * math.pi) / 4.0 - (clearance * sz.module_n + sz.module_n) * math.tan(sz.alpha_t)))
            / df
        )
    )
    involute_end = math.sqrt(max(da ** 2 - dg ** 2, 0.0)) / dg
    involute_rot1 = math.sqrt(max(-(dg ** 2) + dw ** 2, 0.0)) / dg - math.atan(
        math.sqrt(max(-(dg ** 2) + dw ** 2, 0.0)) / dg
    )
    shift_term = shift * math.cos(helix) if from_tool else shift
    involute_rot2 = (math.pi / 2 + 2 * shift_term * math.tan(sz.alpha_t)) / teeth
    involute_rot = involute_rot1 + involute_rot2
    angular_backlash = backlash / (d / 2)
    involute_start = 0.0
    if dg <= df:
        involute_start = math.sqrt(max(df ** 2 - dg ** 2, 0.0)) / dg

    def und_xy(psi):
        ang = psi - (df * math.tan(psi)) / dw
        rad = math.sqrt(df ** 2 / 4 + (df ** 2 * math.tan(psi) ** 2) / 4.0)
        return (math.cos(ang) * rad, math.sin(ang) * rad)

    def inv_xy(phi):
        return (
            dg / 2 * math.cos(phi) + phi * dg / 2 * math.sin(phi),
            dg / 2 * math.sin(phi) - phi * dg / 2 * math.cos(phi),
        )

    l1 = rot([und_xy(p) for p in linspace(0, undercut_end, n)], -undercut_rot - phipart / 2 + angular_backlash / 2)
    l2 = rot([inv_xy(p) for p in linspace(involute_start, involute_end, n)], -involute_rot + angular_backlash / 2)

    if undercut:
        # The workbench asks for a curve intersection, then keeps the result only when
        # that helper returns one array. It returns a pair of arrays, so the tooth
        # actually joins the flank at the nearest undercut sample. Match that.
        u1, e1 = _nearest(l2, l1)
    else:
        u1 = None
        if dg > df:
            p0 = l2[0]
            nrm = math.hypot(p0[0], p0[1])
            root_pt = (p0[0] * df / (nrm * 2), p0[1] * df / (nrm * 2))
            u1 = [root_pt, p0]
            e1 = l2
        else:
            e1 = l2

    e2 = list(reversed(reflect_x(e1)))
    if u1 is None:
        chain = e1 + [e2[0]] + e2[1:]
    else:
        u2 = list(reversed(reflect_x(u1)))
        chain = list(u1) + e1[1:] + [e2[0]] + e2[1:] + u2[1:]
    return _dedupe(chain), sz


def _nearest(involute, undercut):
    """Join used by InvoluteTooth.points when undercut is on.

    Indexing follows pygears.nearestpts, including the sample it keeps.
    """
    iout = 0
    jout = 0
    outmin = 1000.0
    ik = 0
    for ip in involute[1:]:
        jk = 0
        ri = math.hypot(ip[0], ip[1])
        for jp in undercut[1:]:
            dd = dist(ip, jp)
            if dd < outmin and ri > math.hypot(jp[0], jp[1]):
                outmin = dd
                iout, jout = ik, jk
            jk += 1
        ik += 1
    return undercut[:jout] + [involute[iout]], involute[iout:]


def _dedupe(pts, tol=1e-9):
    out = [pts[0]]
    for p in pts[1:]:
        if dist(p, out[-1]) > tol:
            out.append(p)
    return out


def close_loop(pts):
    pts = _dedupe(pts)
    if dist(pts[0], pts[-1]) > 1e-9:
        pts = pts + [pts[0]]
    return pts


def gear_profile_from_tooth(tooth, teeth):
    step = 2 * math.pi / teeth
    chain = list(tooth)
    acc = list(chain)
    for _ in range(teeth - 1):
        chain = rot(chain, step)
        # drop the duplicated joint
        acc.extend(chain[1:] if dist(chain[0], acc[-1]) < 1e-7 else chain)
    return close_loop(acc)


def involute_profile(**kwargs):
    teeth = kwargs["teeth"]
    tooth, sz = involute_tooth_points(**kwargs)
    return gear_profile_from_tooth(tooth, teeth), sz


def involute_rack_profile(module, teeth, pressure_angle, thickness, helix=0.0, head=0.0, clearance=0.25, from_tool=False):
    if from_tool:
        alpha_t = math.atan(math.tan(pressure_angle) / math.cos(helix))
        m = module / math.cos(helix)
        m_n = module
    else:
        alpha_t = pressure_angle
        m = module
        m_n = module
    pitch = m * math.pi
    a = (2 + head + clearance) * m_n * math.tan(alpha_t)
    b = pitch / 4 - (1 + head) * m_n * math.tan(alpha_t)
    tooth = [
        (-m_n * (1 + clearance), -a - b),
        (m_n * (1 + head), -b),
        (m_n * (1 + head), b),
        (-m_n * (1 + clearance), a + b),
    ]
    pts = []
    for i in range(teeth):
        pts.extend((x, y + i * pitch) for x, y in tooth)
    ext1 = (pts[0][0], pts[0][1] + a + b - pitch / 2)
    ext2 = (pts[-1][0], pts[-1][1] - (a + b - pitch / 2))
    pts = [ext1, ext1] + pts + [ext2, ext2]
    pts[0] = (pts[0][0] - thickness, pts[0][1])
    pts[-1] = (pts[-1][0] - thickness, pts[-1][1])
    pts.append(pts[0])
    return pts


def cycloid_tooth_points(module, teeth, teeth_h, teeth_e, clearance=0.25, backlash=0.0, head=0.0, n=12):
    d1 = teeth_h * module
    d2 = teeth_e * module
    d = teeth * module
    da = d + 2 * (1 + head) * module
    di = d - 2 * (1 + clearance) * module
    phipart = 2 * math.pi / teeth
    ang_back = backlash / (d / 2)

    def epi(t):
        return (
            (d2 + d) * math.cos(t) / 2.0 - d2 * math.cos((1 + d / d2) * t) / 2.0,
            (d2 + d) * math.sin(t) / 2.0 - d2 * math.sin((1 + d / d2) * t) / 2.0,
        )

    def hypo(t):
        return (
            (d - d1) * math.cos(t) / 2 + d1 / 2 * math.cos((d / d1 - 1) * t),
            (d - d1) * math.sin(t) / 2 - d1 / 2 * math.sin((d / d1 - 1) * t),
        )

    t_inner = -(d1 * math.acos((2 * d1 ** 2 - di ** 2 - 2 * d1 * d + d ** 2) / (2.0 * d1 * (d1 - d))) / d)
    t_outer = d2 * math.acos((2 * d2 ** 2 - da ** 2 + 2 * d2 * d + d ** 2) / (2.0 * d2 * (d2 + d))) / d
    inner = [hypo(t) for t in linspace(t_inner, 0, n)]
    outer = [epi(t) for t in linspace(0, t_outer, n)]
    pts1 = inner[:-2] + outer
    pts1 = rot(pts1, -phipart / 4 + ang_back / 2)
    pts2 = list(reversed(reflect_x(pts1)))
    return _dedupe(pts1 + pts2)


def cycloid_rack_tooth(module, inner_d, outer_d, clearance=0.25, head=0.0, n=15):
    """One rack tooth as an open chain. inner_d/outer_d are the FCGear diameter factors (default 7.5)."""
    r_i = inner_d / 2 * module
    r_o = outer_d / 2 * module
    phi_i_end = math.acos(1 - module / r_i * (1 + clearance))
    phi_o_end = math.acos(1 - module / r_o * (1 + head))
    xs, ys = [], []
    for phi in linspace(phi_i_end, 0, n)[:-1]:
        ys.append(r_i * (math.cos(phi) - 1))
        xs.append(r_i * (math.sin(phi) - phi) - module * math.pi / 4)
    for phi in linspace(0, phi_o_end, n):
        ys.append(r_o * (1 - math.cos(phi)))
        xs.append(r_o * (phi - math.sin(phi)) - module * math.pi / 4)
    # source stores points as (y, x)
    pts = [(ys[i], xs[i]) for i in range(len(xs))]
    pts2 = list(reversed(reflect_x(pts)))
    root = -(1 + clearance) * module
    chain = [ (root, -module * math.pi / 2), pts[0] ]
    # line_0 from root-left to first point, then points, then mirror, then line to root
    chain = [(root, -module * math.pi / 2)] + pts + pts2 + [(root, module * math.pi / 2)]
    return _dedupe(chain)


def cycloid_rack_profile(module, teeth, thickness, inner_d=7.5, outer_d=7.5, clearance=0.25, head=0.0, n=15):
    tooth = cycloid_rack_tooth(module, inner_d, outer_d, clearance, head, n)
    pitch = math.pi * module
    pts = []
    for i in range(teeth):
        seg = [(x, y + i * pitch) for x, y in tooth]
        if i == 0:
            pts.extend(seg)
        else:
            pts.extend(seg[1:])
    p0 = pts[0]
    p1 = pts[-1]
    pts.extend([(p1[0] - thickness, p1[1]), (p0[0] - thickness, p0[1])])
    return close_loop(pts)


def lantern_tooth(module, teeth, bolt_radius, head=0.0, n=16):
    r0 = module * teeth / 2
    r_max = r0 + bolt_radius + head * module
    phi_max = (bolt_radius + math.sqrt(max(r_max ** 2 - r0 ** 2, 0.0))) / r0

    def f(phi):
        return r0 * (
            phi ** 2 * r0
            - 2 * phi * r0 * math.sin(phi)
            - 2 * phi * bolt_radius
            - 2 * r0 * math.cos(phi)
            + 2 * r0
            + 2 * bolt_radius * math.sin(phi)
        )

    def df(phi):
        return 2 * r0 * (1 - math.cos(phi)) * (phi * r0 - bolt_radius)

    phi_min = find_root((phi_max + bolt_radius / r0 * 4) / 5, f, df)
    phis = linspace(phi_min, phi_max, n)

    def xy(phi):
        return (
            r0 * (math.cos(phi) + phi * math.sin(phi)) - bolt_radius * math.sin(phi),
            r0 * (math.sin(phi) - phi * math.cos(phi)) + bolt_radius * math.cos(phi),
        )

    flank = [xy(p) for p in phis]
    other = list(reversed(reflect_x(flank)))
    # valley point on the -x? FCGear arc through (r0 - r_r, 0) between flank start and its mirror.
    # flank[0] is phi_min. Mirror is (x, -y). Order in the wire is w2 (mirror of curve, not reversed in source),
    # arc, w1, tip arc.
    # xy2 = xy1 * [1, -1] keeps the same parameter order, so it runs phi_min -> phi_max on the negative side.
    neg = reflect_x(flank)  # same order as source xy2
    valley = (r0 - bolt_radius, 0.0)
    # chain: neg flank, valley is interior of the arc (we just polyline neg start..valley..pos start), pos flank, then tip arc samples
    chain = neg + [valley] + flank[1:]
    # tip arc from flank end to rotated copy of the mirrored end. Source uses arc about origin from p_1_end to rot(p_2_end).
    p_end = flank[-1]
    p_other_end = rot([neg[-1]], 2 * math.pi / teeth)[0]
    arc = _arc_about_origin(p_end, p_other_end, 6)
    chain = chain + arc[1:]
    return _dedupe(chain)


def _arc_about_origin(a, b, n):
    ra = math.atan2(a[1], a[0])
    rb = math.atan2(b[1], b[0])
    # short CCW or the source arc direction: part.Arc through the mid angle of the shorter?
    # part_arc_from_points_and_center uses the midpoint of the chord pushed out to the radius, so the minor arc.
    while rb < ra:
        rb += 2 * math.pi
    if rb - ra > math.pi:
        rb -= 2 * math.pi
    r = (math.hypot(*a) + math.hypot(*b)) / 2
    return [(r * math.cos(t), r * math.sin(t)) for t in linspace(ra, rb, n)]


def worm_dimensions(module, starts, diameter, pressure_angle, clearance=0.25, head=0.0, standard=False):
    """OpenSCAD schnecke dimensions; module and diameter set sin(lead angle)."""
    if diameter <= module * starts:
        raise ValueError("Worm pitch diameter must be greater than module times starts")
    angle = math.asin(module * starts / diameter)
    root = diameter / 2 - (1 + clearance) * module
    tip = diameter / 2 + (1 + head) * module if standard else root + (2 + head) * module
    if root <= 0.05:
        raise ValueError("Worm root radius is not positive")
    half_pitch = math.pi / starts
    flank = half_pitch * math.tan(pressure_angle) * (2 + head) / 2
    fall_start = half_pitch
    phase = -(half_pitch + flank) / 2
    if standard:
        slope = 2 * math.tan(pressure_angle) / (module * starts)
        flank = slope * (tip - root)
        phase = -half_pitch / 2 - slope * (diameter / 2 - root)
        fall_start = -2 * phase - flank
    if flank <= 0 or fall_start <= flank + 1e-10 or fall_start + flank >= 2 * half_pitch - 1e-10:
        raise ValueError("Pressure angle or addendum is too large")
    lead = math.pi * diameter * math.tan(angle)
    return dict(root=root, tip=tip, lead_angle=angle, lead=lead,
                pitch=lead / starts, half_pitch=half_pitch, flank=flank,
                fall_start=fall_start, phase=phase)


def worm_transverse(module, starts, diameter, pressure_angle, clearance=0.25, head=0.0, n=16):
    """Closed Archimedean profile, with a tooth centered on +X.

    This is the OpenSCAD schnecke profile, rotated to the studio's tooth
    convention. The default clearance remains 0.25 for existing features;
    use 1/6 and head=0 to match the OpenSCAD root and tip radii.
    """
    d = worm_dimensions(module, starts, diameter, pressure_angle, clearance, head)
    half_pitch, flank = d["half_pitch"], d["flank"]
    phase = -(half_pitch + flank) / 2
    angles = [0, flank, half_pitch, half_pitch + flank, 2 * half_pitch]
    radii = [d["root"], d["tip"], d["tip"], d["root"], d["root"]]
    pts = []
    for k in range(starts):
        for section in range(4):
            for j in range(n):
                t = j / n
                theta = 2 * half_pitch * k + phase + angles[section] + t * (angles[section + 1] - angles[section])
                r = radii[section] + t * (radii[section + 1] - radii[section])
                pts.append((r * math.cos(theta), r * math.sin(theta)))
    return close_loop(pts), d["lead_angle"]


def worm_spline_knots(spans):
    return [0.0] * 4 + [i / spans for i in range(1, spans) for _ in range(3)] + [1.0] * 4


def worm_section_controls(r0, r1, theta0, span, steps):
    """Cubic Hermite approximation to (r0 + dr*u)*exp(i*(theta0+span*u))."""
    dr = r1 - r0
    out = []
    for i in range(steps):
        u0, u1 = i / steps, (i + 1) / steps
        e0 = complex(math.cos(theta0 + span * u0), math.sin(theta0 + span * u0))
        e1 = complex(math.cos(theta0 + span * u1), math.sin(theta0 + span * u1))
        ra, rb = r0 + dr * u0, r0 + dr * u1
        p0, p1 = ra * e0, rb * e1
        d0, d1 = (dr + 1j * span * ra) * e0, (dr + 1j * span * rb) * e1
        if i == 0:
            out.append(p0)
        out.extend((p0 + d0 / (3 * steps), p1 - d1 / (3 * steps), p1))
    return out


def worm_surface_data(module, starts, diameter, pressure_angle, height, left_handed=False, clearance=0.25, head=0.0, standard=False):
    """Equation-driven surface controls used by FeatureScript, in millimetres.

    Each patch is a tensor product of a transverse curve and the rotation law;
    Z stays exactly linear. No cross-section sketches or repeated solids.
    """
    dims = worm_dimensions(module, starts, diameter, pressure_angle, clearance, head, standard)
    twist = (-1 if left_handed else 1) * 2 * math.pi * height / dims['lead']
    budget = 0.00025
    v_steps = max(1, math.ceil(abs(twist) * (dims['tip'] / (384 * budget)) ** 0.25))
    if v_steps > 1000:
        raise ValueError('Worm has too many turns')
    rotation = worm_section_controls(1, 1, 0, twist, v_steps)
    half, flank = dims['half_pitch'], dims['flank']
    angles = [0, flank, dims['fall_start'], dims['fall_start'] + flank, 2 * half]
    radii = [dims['root'], dims['tip'], dims['tip'], dims['root'], dims['root']]
    patches = []
    for k in range(starts):
        for section in range(4):
            span = angles[section + 1] - angles[section]
            dr = radii[section + 1] - radii[section]
            bound = dims['tip'] * span ** 4 + 4 * abs(dr) * span ** 3
            u_steps = max(1, math.ceil((bound / (384 * budget)) ** 0.25))
            theta0 = dims['phase'] + 2 * half * k + angles[section]
            curve = worm_section_controls(radii[section], radii[section + 1], theta0, span, u_steps)
            grid = [[((c * r).real, (c * r).imag, height * j / (3 * v_steps))
                     for j, r in enumerate(rotation)] for c in curve]
            patches.append(dict(curve=curve, rotation=rotation, grid=grid,
                                u_knots=worm_spline_knots(u_steps), v_knots=worm_spline_knots(v_steps),
                                r0=radii[section], dr=dr, theta0=theta0, span=span, twist=twist,
                                u_steps=u_steps, v_steps=v_steps))
    return patches


def worm_center_phase(module, starts, diameter, face, left_handed=False):
    """Center the finite worm and put a tooth toward the wheel at Z=0."""
    angle = math.asin(module * starts / diameter)
    sign = -1 if left_handed else 1
    lead = math.pi * diameter * math.tan(angle)
    length = face + 2 * math.pi * module
    return length, -math.pi / 2 - sign * math.pi * length / lead


def crown_cutter(module, radius, r0, teeth_crown, teeth_mate, alpha_w):
    """One cutter section at cylindrical radius `radius`. Returns 4 points (x, y, z)."""
    r_ew = module * teeth_mate / 2
    r_e = radius / r0 * r_ew
    alpha = math.acos(max(-1.0, min(1.0, r0 / radius * math.cos(alpha_w))))
    phi = math.pi / teeth_mate / 2 + (alpha - alpha_w) + (math.tan(alpha_w) - math.tan(alpha))
    x_c = r_e * math.sin(phi)
    dy = -r_e * math.cos(phi) + r_ew
    y0 = module * 0.5
    y1 = module + y0
    y2 = module
    b = y1 - dy
    a = math.tan(alpha) * b
    x1 = a + x_c
    d = y2 + dy
    c = math.tan(alpha) * d
    x2 = x_c - c
    rr = radius * math.cos(phi)
    return [(-x1, rr, y0), (-x2, rr, y0 - y1 - y2), (x2, rr, y0 - y1 - y2), (x1, rr, y0)]


def hypocycloid_point(pin_radius, roller_d, ecc, teeth, a):
    """Cam point before the eccentricity shift. pin_radius is the pin-circle radius."""
    n = teeth
    p = pin_radius / n
    e = ecc
    d = roller_d

    def calcyp(aa):
        return math.atan(math.sin(n * aa) / (math.cos(n * aa) + (n * p) / (e * (n + 1))))

    x = (n * p) * math.cos(a) + e * math.cos((n + 1) * a) - d / 2 * math.cos(calcyp(a) + a)
    y = (n * p) * math.sin(a) + e * math.sin((n + 1) * a) - d / 2 * math.sin(calcyp(a) + a)
    return x, y


def bevel_cutter_flank(teeth, delta, module, alpha, clearance, t):
    """Projected flank and its tangent in the bevel cutter sketch, in mm."""
    sine, cosine = math.sin(delta), math.cos(delta)
    distance = module * teeth / (2 * sine)
    pitch = module * teeth / (2 * cosine)
    base = pitch * math.cos(alpha)
    root = pitch - (1 + clearance) * module
    roof = pitch + 1.1 * module
    q0 = max(0, (root / base)**2 - 1)
    dq = (roof / base)**2 - 1 - q0
    q = q0 + dq*t
    roll = math.sqrt(q)
    radius = base * math.sqrt(1 + q)
    dr = base * dq / (2 * math.sqrt(1 + q))
    phi = math.pi / (2*teeth) + (roll - math.atan(roll) - math.tan(alpha) + alpha) / cosine
    dphi = roll * dq / (2 * (1+q) * cosine)
    x, y = radius * cosine * math.cos(phi), radius * cosine * math.sin(phi)
    z = distance*cosine - (radius-pitch)*sine
    dx = dr*cosine*math.cos(phi) - y*dphi
    dy = dr*cosine*math.sin(phi) + x*dphi
    dz = -dr*sine
    den = x*sine + z*cosine
    projected = distance/den * complex(x*cosine - z*sine, y)
    derivative = distance/den * complex(dx*cosine - dz*sine, dy) - projected*(dx*sine + dz*cosine)/den
    return projected, derivative


def bevel_pair(z1, z2, shaft, module=1.0):
    """Straight bevel set: pitch angles, shared cone distance, and the outer pitch point.

    The pinion axis is +Z and its tooth center is +X. The gear axis is +Z
    rotated toward +X by `shaft`. Both pitch points are in pinion coordinates.
    """
    ratio = z2 / z1
    denom = ratio + math.cos(shaft)
    delta1 = math.pi / 2 if abs(denom) < 1e-9 else math.atan(math.sin(shaft) / denom)
    delta2 = shaft - delta1
    pr1 = module * z1 / 2
    pr2 = module * z2 / 2
    cone = pr1 / math.sin(delta1)
    cone2 = pr2 / math.sin(delta2)
    pinion_point = (pr1, 0.0, pr1 / math.tan(delta1))
    x_axis = (-math.cos(shaft), 0.0, math.sin(shaft))
    z_axis = (math.sin(shaft), 0.0, math.cos(shaft))
    z_outer2 = pr2 / math.tan(delta2)
    gear_point = tuple(x_axis[i] * pr2 + z_axis[i] * z_outer2 for i in range(3))
    return {
        "delta1": delta1,
        "delta2": delta2,
        "cone": cone,
        "cone2": cone2,
        "pinion_point": pinion_point,
        "gear_point": gear_point,
    }


def planetary(module, alpha, z_sun, z_planet, n_planets, x_sun=0.0, x_planet=0.0, x_ring=0.0):
    z_ring = z_sun + 2 * z_planet
    sun_dist, _ = operating_pressure_angle(alpha, x_sun, x_planet, z_sun, z_planet)
    ring_dist, _ = operating_internal(alpha, x_ring, x_planet, z_ring, z_planet)
    messages = []
    valid = True
    if (z_sun + z_ring) % n_planets != 0:
        messages.append("assembly condition failed")
        valid = False
    if abs(sun_dist - ring_dist) > 1e-6:
        messages.append("center distances differ")
        valid = False
    positions = z_sun + z_ring
    step = 360.0 / positions
    angles = []
    used = set()
    for index in range(n_planets):
        slot = int(round(index * positions / n_planets)) % positions
        while slot in used:
            slot = (slot + 1) % positions
        used.add(slot)
        angles.append(slot * step)
    ring_angle = 180.0 * (z_planet + 1) / z_ring
    return {
        "z_ring": z_ring,
        "sun_planet_distance": sun_dist * module,
        "planet_ring_distance": ring_dist * module,
        "orbit_angles_deg": angles,
        "ring_angle_deg": ring_angle,
        "ratio_ring_fixed": (z_sun + z_ring) / z_sun,
        "valid": valid,
        "messages": messages,
    }


TIMING = {
    "gt2": dict(pitch=2.0, u=0.254, h=0.75, r0=0.555, r1=1.0, rs=0.15, offset=0.40),
    "gt3": dict(pitch=3.0, u=0.381, h=1.14, r0=0.85, r1=1.52, rs=0.25, offset=0.61),
    "gt5": dict(pitch=5.0, u=0.5715, h=1.93, r0=1.44, r1=2.57, rs=0.416, offset=1.03),
    "gt8": dict(pitch=8.0, u=0.9144, h=3.088, r0=2.304, r1=4.112, rs=0.6656, offset=1.648),
    "htd3": dict(pitch=3.0, u=0.381, h=1.21, r0=0.89, r1=0.89, rs=0.26, offset=0.0),
    "htd5": dict(pitch=5.0, u=0.5715, h=2.16, r0=1.6, r1=1.6, rs=0.48, offset=0.0),
    "htd8": dict(pitch=8.0, u=0.686, h=3.45, r0=2.46, r1=2.46, rs=0.70, offset=0.0),
}


def _reflect_angle(points, angle):
    a = 2 * angle
    c, s = math.cos(a), math.sin(a)
    # row-vector times [[c, s], [-s, -c]] is not quite the source matrix.
    # source mat = [[cos2a, -sin2a], [-sin2a, -cos2a]], applied as point dot mat.
    return [(x * c + y * (-s), x * (-s) + y * (-c)) for x, y in points]


def _minor_arc(center, a, b, n):
    ax, ay = a[0] - center[0], a[1] - center[1]
    bx, by = b[0] - center[0], b[1] - center[1]
    ra, rb = math.atan2(ay, ax), math.atan2(by, bx)
    while rb - ra > math.pi:
        rb -= 2 * math.pi
    while ra - rb > math.pi:
        ra -= 2 * math.pi
    # keep start at ra and end at rb, minor
    if rb < ra and ra - rb > math.pi:
        rb += 2 * math.pi
    r = (math.hypot(ax, ay) + math.hypot(bx, by)) / 2
    return [
        (center[0] + r * math.cos(t), center[1] + r * math.sin(t))
        for t in linspace(ra, rb, n)
    ]


def _arc_through(center, start, mid, end, n):
    """Sample the arc start-mid-end. n is the point count of the whole arc."""
    a = _minor_arc(center, start, mid, max(3, n // 2))
    b = _minor_arc(center, mid, end, max(3, n // 2))
    return a[:-1] + b


def timing_tooth(profile, teeth, n=6):
    """One timing-pulley pitch as an open chain, valley on +y, matching TimingGear."""
    data = TIMING[profile]
    pitch = data["pitch"]
    u, h = data["u"], data["h"]
    r12, r23, r34 = data["r0"], data["r1"], data["rs"]
    offset = data["offset"]
    if offset == 0.0:
        phi5 = math.pi / teeth
        rp = pitch * teeth / math.pi / 2.0 - u
        root_y = rp - h
        c0 = (0.0, root_y + r12)
        big = r12 + r34
        small = rp - r34
        d = math.hypot(*c0)
        a = (d ** 2 + big ** 2 - small ** 2) / (2 * d)
        b = math.sqrt(max(big ** 2 - a ** 2, 0.0))
        to_origin = (-c0[0] / d, -c0[1] / d)
        perp = (-to_origin[1], to_origin[0])
        m34 = (c0[0] + a * to_origin[0] - b * perp[0], c0[1] + a * to_origin[1] - b * perp[1])
        step = (m34[0] - c0[0], m34[1] - c0[1])
        sl = math.hypot(*step)
        x2 = (c0[0] + r12 * step[0] / sl, c0[1] + r12 * step[1] / sl)
        ml = math.hypot(*m34)
        x4 = (rp * m34[0] / ml, rp * m34[1] / ml)
        x6 = _reflect_angle([x4], -phi5 - math.pi / 2)[0]
        xn2 = (-x2[0], x2[1])
        xn4 = (-x4[0], x4[1])
        mn34 = (-m34[0], m34[1])
        chain = []
        chain += _minor_arc(mn34, xn4, xn2, n)
        chain += _arc_through((0.0, root_y + r12), xn2, (0.0, root_y), x2, n)[1:]
        chain += _minor_arc(m34, x2, x4, n)[1:]
        chain += _minor_arc((0.0, 0.0), x4, x6, n)[1:]
        return _dedupe(chain), rp
    phi12 = math.atan(math.sqrt(1.0 / (((r12 - r23) / offset) ** 2 - 1)))
    rp = pitch * teeth / math.pi / 2.0
    r4 = rp - u
    m12 = (0.0, r4 - h + r12)
    m23 = (offset, offset / math.tan(phi12) + m12[1])
    m23y = m23[1]
    disc = (
        -(m23y ** 4)
        - 2 * m23y ** 2 * offset ** 2
        + 2 * m23y ** 2 * r4 ** 2
        - 4 * m23y ** 2 * r4 * r34
        + 2 * m23y ** 2 * r23 ** 2
        + 4 * m23y ** 2 * r23 * r34
        + 4 * m23y ** 2 * r34 ** 2
        - offset ** 4
        + 2 * offset ** 2 * r4 ** 2
        - 4 * offset ** 2 * r4 * r34
        + 2 * offset ** 2 * r23 ** 2
        + 4 * offset ** 2 * r23 * r34
        + 4 * offset ** 2 * r34 ** 2
        - r4 ** 4
        + 4 * r4 ** 3 * r34
        + 2 * r4 ** 2 * r23 ** 2
        + 4 * r4 ** 2 * r23 * r34
        - 4 * r4 ** 2 * r34 ** 2
        - 4 * r4 * r23 ** 2 * r34
        - 8 * r4 * r23 * r34 ** 2
        - r23 ** 4
        - 4 * r23 ** 3 * r34
        - 4 * r23 ** 2 * r34 ** 2
    )
    numer = -2 * offset * r4 + 2 * offset * r34 + math.sqrt(max(disc, 0.0))
    denom = (
        m23y ** 2 + 2 * m23y * r4 - 2 * m23y * r34 + offset ** 2 + r4 ** 2
        - 2 * r4 * r34 - r23 ** 2 - 2 * r23 * r34
    )
    phi4 = 2 * math.atan(numer / denom)
    m34 = ((r4 - r34) * -math.sin(phi4), (r4 - r34) * math.cos(phi4))
    x2 = (-r12 * math.sin(phi12), m12[1] - r12 * math.cos(phi12))
    x3 = (
        m34[0] + r34 / (r34 + r23) * (m23[0] - m34[0]),
        m34[1] + r34 / (r34 + r23) * (m23[1] - m34[1]),
    )
    x4 = (r4 * -math.sin(phi4), r4 * math.cos(phi4))
    phi5 = math.pi / teeth
    x6 = _reflect_angle([x4], -phi5 - math.pi / 2)[0]
    xn2, xn3, xn4 = (-x2[0], x2[1]), (-x3[0], x3[1]), (-x4[0], x4[1])
    mn34, mn23 = (-m34[0], m34[1]), (-m23[0], m23[1])
    chain = []
    chain += _minor_arc(mn34, xn4, xn3, n)
    chain += _minor_arc(mn23, xn3, xn2, n)[1:]
    chain += _minor_arc(m12, xn2, x2, n)[1:]
    chain += _minor_arc(m23, x2, x3, n)[1:]
    chain += _minor_arc(m34, x3, x4, n)[1:]
    chain += _minor_arc((0.0, 0.0), x4, x6, n)[1:]
    return _dedupe(chain), rp
