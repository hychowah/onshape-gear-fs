"""Equation-derived spur tooth cells, mirrored by gear.fs.

Lengths are millimetres. Involutes use squared roll angle as parameter so
their base-circle endpoint has a nonzero tangent. Cubic Hermite spans are
adaptively checked; lands are exact circular arcs, not sampled chords.
The generated root follows a sharp corner or the envelope of a rounded rack tip. Its
intersection with the working involute replaces the old nearest-point join.
"""
import cmath
import math

from gear_math import involute_size


def equation(curve, t):
    r = curve['radius']
    rotation = cmath.exp(1j * curve['rotation'])
    if curve['kind'] == 'involute':
        roll = math.sqrt(max(0, t))
        e = cmath.exp(1j * roll)
        return r * (1 - 1j * roll) * e * rotation, r / 2 * e * rotation
    if curve['kind'] == 'roundedRack':
        # t is the angle of the outward normal on the cutter tip.
        tip, depth, pitch = curve['tip'], curve['depth'], curve['pitch']
        travel = depth * math.tan(t)
        speed = depth / math.cos(t)**2
        local = complex(r-tip*math.cos(t), travel+tip*math.sin(t))
        tangent = complex(tip*math.sin(t), speed+tip*math.cos(t))
        turn = rotation * cmath.exp(-1j*travel/pitch)
        return turn*local, turn*(tangent-1j*local*speed/pitch)
    k = curve['ratio']
    e = cmath.exp(-1j * k * t)
    return r * (1 + 1j * t) * e * rotation, r * (k * t + 1j * (1 - k)) * e * rotation


def bezier(cp, t):
    q = list(cp)
    for _ in range(len(q) - 1):
        q = [(1 - t) * a + t * b for a, b in zip(q, q[1:])]
    return q[0]


def fit(curve, tolerance):
    pending = [(curve['start'], curve['end'], 0)]
    spans = []
    while pending:
        a, b, depth = pending.pop()
        p, dp = equation(curve, a)
        q, dq = equation(curve, b)
        cp = [p, p + dp * (b - a) / 3, q - dq * (b - a) / 3, q]
        error = max(abs(bezier(cp, t) - equation(curve, a + (b - a) * t)[0])
                    for t in (0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875))
        if error <= tolerance / 2:
            spans.append(dict(kind='bezier', controls=cp, equation=curve, start=a, end=b))
        else:
            if depth >= 24:
                raise ValueError('Cannot approximate the spur tooth within tolerance')
            mid = (a + b) / 2
            pending.extend([(mid, b, depth + 1), (a, mid, depth + 1)])
    return spans


def point(piece, t):
    if piece['kind'] == 'arc':
        return piece.get('center', 0j) + piece['radius'] * cmath.exp(1j * (piece['start'] + t * piece['span']))
    return bezier(piece['controls'], t)


def spur_cell(module, teeth, pressure_angle, shift=0, clearance=0.25, head=0,
              backlash=0, undercut=False, helix=0, from_tool=False, cutter_tip_coefficient=0, ring_root_fillet=0):
    sz = involute_size(module, teeth, pressure_angle, shift, clearance, head, helix, from_tool)
    pressure_angle=sz.alpha_t
    rp, rb, rf, ra = (sz.pitch_d / 2, sz.base_d / 2, sz.root_d / 2, sz.tip_d / 2)
    if rf <= 0 or ra <= max(rb, rf):
        raise ValueError('Root/tip/base circles do not leave a working involute')
    pitch_roll = math.tan(pressure_angle)
    shift_term=shift*math.cos(helix) if from_tool else shift
    angle = -(pitch_roll - pressure_angle + (math.pi / 2 + 2 * shift_term * math.tan(pressure_angle)) / teeth) + backlash / (2 * rp)
    involute = dict(kind='involute', radius=rb, rotation=angle,
                    start=max(0, (rf / rb) ** 2 - 1), end=(ra / rb) ** 2 - 1)
    tolerance = min(0.0005, module * 0.0005)
    left = []
    h = rp - rf
    if undercut and helix == 0 and cutter_tip_coefficient > 0:
        tip = cutter_tip_coefficient * module
        depth = h-tip
        offset = tip*(1-math.sin(pressure_angle))/math.cos(pressure_angle)
        land_half = math.pi*module/4-(1+clearance)*module*math.tan(pressure_angle)-offset
        if depth <= 0 or land_half <= 0:
            raise ValueError('Cutter tip radius exceeds the available depth or cutter tip land')
        root_angle = (-math.pi/teeth + land_half/rp + backlash/(2*rp))
        root = dict(kind='roundedRack',radius=rf+tip,tip=tip,depth=depth,pitch=rp,
                    rotation=root_angle,start=0,end=math.pi/2-pressure_angle)
        # Tangency on the returning involute means the active root instead
        # intersects the positive-roll involute before the tool arc ends.
        flank_depth = h-tip*(1-math.sin(pressure_angle))
        if flank_depth > rp*math.sin(pressure_angle)**2:
            lo,hi = 0,root['end']
            for _ in range(55):
                mid = (lo+hi)/2
                if abs(equation(root,mid)[0]) < rb:
                    lo = mid
                else:
                    hi = mid
            lo,hi = hi,root['end']
            for _ in range(55):
                mid = (lo+hi)/2
                pt = equation(root,mid)[0]
                roll = math.sqrt(max(0,(abs(pt)/rb)**2-1))
                if cmath.phase(pt) > angle+roll-math.atan(roll):
                    lo = mid
                else:
                    hi = mid
            root['end'] = (lo+hi)/2
        join = equation(root,root['end'])[0]
        if abs(join) >= ra-1e-9:
            raise ValueError('Undercut removes the working involute')
        involute['start'] = max(0,(abs(join)/rb)**2-1)
        if abs(join-equation(involute,involute['start'])[0]) > 1e-9*module:
            raise ValueError('Rounded rack root does not meet the working involute')
        left.extend(fit(root,tolerance))
    elif undercut and h > 0:
        root_angle = -math.pi / (2 * teeth) - (1 + clearance) * module * math.tan(pressure_angle) / rp + backlash / (2 * rp)
        root = dict(kind='trochoid', radius=rf, ratio=rf / rp, rotation=root_angle, start=0)
        signed_roll = (rp * math.sin(pressure_angle) - h / math.sin(pressure_angle)) / rb
        if signed_roll >= 0:
            # Tangency: no sign change exists for a numerical bracket here.
            join_r = math.hypot(rb, rb * signed_roll)
        else:
            def difference(radius):
                t = math.sqrt(max(0, (radius / rf) ** 2 - 1))
                roll = math.sqrt(max(0, (radius / rb) ** 2 - 1))
                return math.atan(t) - rf / rp * t + root_angle - (roll - math.atan(roll) + angle)
            lo, hi = max(rf, rb), ra
            if difference(lo) < -1e-10 or difference(hi) >= 0:
                raise ValueError('Undercut removes the working involute')
            for _ in range(60):
                mid = (lo + hi) / 2
                if difference(mid) > 0:
                    lo = mid
                else:
                    hi = mid
            join_r = (lo + hi) / 2
        if join_r >= ra - 1e-9:
            raise ValueError('Undercut removes the working involute')
        involute['start'] = max(0, (join_r / rb) ** 2 - 1)
        root['end'] = math.sqrt(max(0, (join_r / rf) ** 2 - 1))
        if root['end'] > 1e-10:
            left.extend(fit(root, tolerance))
            # Coincident endpoints are explicit for the sketch solver.
            left[-1]['controls'][-1] = equation(involute, involute['start'])[0]
    elif rf < rb:
        base = equation(involute, 0)[0]
        left.append(dict(kind='line', controls=[base * rf / rb, base]))
    fillet = None
    if ring_root_fillet > 0:
        radius = ring_root_fillet
        if ra - radius < rb:
            raise ValueError('Ring root fillet leaves no tangent working flank')
        offset = math.sqrt((ra-radius-rb) * (ra-radius+rb))
        roll = (radius+offset)/rb
        if not involute['start'] < roll**2 < involute['end']:
            raise ValueError('Ring root fillet consumes working flank')
        involute['end'] = roll**2
        tangent = angle + roll
        center = complex(rb, -offset) * cmath.exp(1j * tangent)
        land_angle = cmath.phase(center)
        if land_angle >= -1e-10:
            raise ValueError('Opposing ring root fillets consume the root land')
        start = tangent - math.pi/2
        fillet = dict(kind='arc', radius=radius, center=center, start=start, span=land_angle-start)
    left.extend(fit(involute, tolerance))
    tip_angle = cmath.phase(fillet['center']) if fillet else cmath.phase(point(left[-1], 1))
    root_angle = cmath.phase(point(left[0], 0))
    step = 2 * math.pi / teeth
    if not (-step / 2 < tip_angle < -1e-10) or not (-step / 2 < root_angle < tip_angle):
        raise ValueError('Tooth tips or adjacent root transitions overlap')
    cell = list(left)
    if fillet:
        cell.append(fillet)
    cell.append(dict(kind='arc', radius=ra, start=tip_angle, span=-2 * tip_angle))
    if fillet:
        cell.append(dict(fillet, center=fillet['center'].conjugate(), start=-tip_angle))
    for piece in reversed(left):
        reflected=dict(kind=piece['kind'], controls=[p.conjugate() for p in reversed(piece['controls'])])
        if 'equation' in piece:
            reflected.update(equation=piece['equation'],start=piece['end'],end=piece['start'],mirror=True)
        cell.append(reflected)
    cell.append(dict(kind='arc', radius=rf, start=-root_angle, span=step + 2 * root_angle))
    return cell, sz, tolerance
