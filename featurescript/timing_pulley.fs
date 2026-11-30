function minorArc(center is Vector, a is Vector, b is Vector, n is number) returns array
{
    const ax = a[0] - center[0];
    const ay = a[1] - center[1];
    const bx = b[0] - center[0];
    const by = b[1] - center[1];
    var ra = fsAtan2(ay, ax);
    var rb = fsAtan2(by, bx);
    while (rb - ra > PI)
        rb -= 2 * PI;
    while (ra - rb > PI)
        ra -= 2 * PI;
    if (rb < ra && ra - rb > PI)
        rb += 2 * PI;
    const r = (sqrt(ax * ax + ay * ay) + sqrt(bx * bx + by * by)) / 2;
    var out = [];
    for (var t in linspace(ra, rb, max(3, n)))
        out = append(out, v2(center[0] + r * fsCos(t), center[1] + r * fsSin(t)));
    return out;
}

function arcThrough(center is Vector, start is Vector, mid is Vector, end is Vector, n is number) returns array
{
    const a = minorArc(center, start, mid, max(3, n / 2));
    const b = minorArc(center, mid, end, max(3, n / 2));
    return concatSkip(a, b);
}

function reflectAngle(p is Vector, angle is number) returns Vector
{
    const a = 2 * angle;
    const c = fsCos(a);
    const s = fsSin(a);
    return v2(p[0] * c + p[1] * (-s), p[0] * (-s) + p[1] * (-c));
}

function timingData(profile is TimingProfile) returns map
{
    if (profile == TimingProfile.GT2)
        return { "pitch" : 2, "u" : 0.254, "h" : 0.75, "r0" : 0.555, "r1" : 1.0, "rs" : 0.15, "offset" : 0.40 };
    if (profile == TimingProfile.GT3)
        return { "pitch" : 3, "u" : 0.381, "h" : 1.14, "r0" : 0.85, "r1" : 1.52, "rs" : 0.25, "offset" : 0.61 };
    if (profile == TimingProfile.GT5)
        return { "pitch" : 5, "u" : 0.5715, "h" : 1.93, "r0" : 1.44, "r1" : 2.57, "rs" : 0.416, "offset" : 1.03 };
    if (profile == TimingProfile.GT8)
        return { "pitch" : 8, "u" : 0.9144, "h" : 3.088, "r0" : 2.304, "r1" : 4.112, "rs" : 0.6656, "offset" : 1.648 };
    if (profile == TimingProfile.HTD3)
        return { "pitch" : 3, "u" : 0.381, "h" : 1.21, "r0" : 0.89, "r1" : 0.89, "rs" : 0.26, "offset" : 0 };
    if (profile == TimingProfile.HTD5)
        return { "pitch" : 5, "u" : 0.5715, "h" : 2.16, "r0" : 1.6, "r1" : 1.6, "rs" : 0.48, "offset" : 0 };
    return { "pitch" : 8, "u" : 0.686, "h" : 3.45, "r0" : 2.46, "r1" : 2.46, "rs" : 0.70, "offset" : 0 };
}

function timingTooth(profile is TimingProfile, teeth is number) returns map
{
    const data = timingData(profile);
    const pitch = data.pitch;
    const u = data.u;
    const h = data.h;
    const r12 = data.r0;
    const r23 = data.r1;
    const r34 = data.rs;
    const offset = data.offset;
    const n = 6;
    if (offset == 0)
    {
        const phi5 = PI / teeth;
        const rp = pitch * teeth / PI / 2 - u;
        const rootY = rp - h;
        const c0 = v2(0, rootY + r12);
        const big = r12 + r34;
        const small = rp - r34;
        const d = norm(c0);
        const a = (d * d + big * big - small * small) / (2 * d);
        const b = sqrt(max(big * big - a * a, 0));
        const toOrigin = -c0 / d;
        const perp = v2(-toOrigin[1], toOrigin[0]);
        const m34 = c0 + a * toOrigin - b * perp;
        const step = m34 - c0;
        const x2 = c0 + r12 * step / norm(step);
        const x4 = rp * m34 / norm(m34);
        const x6 = reflectAngle(x4, -phi5 - PI / 2);
        const xn2 = v2(-x2[0], x2[1]);
        const xn4 = v2(-x4[0], x4[1]);
        const mn34 = v2(-m34[0], m34[1]);
        var chain = minorArc(mn34, xn4, xn2, n);
        chain = concatSkip(chain, arcThrough(c0, xn2, v2(0, rootY), x2, n));
        chain = concatSkip(chain, minorArc(m34, x2, x4, n));
        chain = concatSkip(chain, minorArc(v2(0, 0), x4, x6, n));
        return { "tooth" : dedupe2(chain), "rp" : rp, "pitch" : pitch };
    }
    const phi12 = fsAtan(sqrt(1 / (((r12 - r23) / offset) * ((r12 - r23) / offset) - 1)));
    const rp = pitch * teeth / PI / 2;
    const r4 = rp - u;
    const m12 = v2(0, r4 - h + r12);
    const m23 = v2(offset, offset / fsTan(phi12) + m12[1]);
    const m23y = m23[1];
    const disc = -(m23y * m23y * m23y * m23y) - 2 * m23y * m23y * offset * offset + 2 * m23y * m23y * r4 * r4 - 4 * m23y * m23y * r4 * r34 + 2 * m23y * m23y * r23 * r23 + 4 * m23y * m23y * r23 * r34 + 4 * m23y * m23y * r34 * r34 - offset * offset * offset * offset + 2 * offset * offset * r4 * r4 - 4 * offset * offset * r4 * r34 + 2 * offset * offset * r23 * r23 + 4 * offset * offset * r23 * r34 + 4 * offset * offset * r34 * r34 - r4 * r4 * r4 * r4 + 4 * r4 * r4 * r4 * r34 + 2 * r4 * r4 * r23 * r23 + 4 * r4 * r4 * r23 * r34 - 4 * r4 * r4 * r34 * r34 - 4 * r4 * r23 * r23 * r34 - 8 * r4 * r23 * r34 * r34 - r23 * r23 * r23 * r23 - 4 * r23 * r23 * r23 * r34 - 4 * r23 * r23 * r34 * r34;
    const numer = -2 * offset * r4 + 2 * offset * r34 + sqrt(max(disc, 0));
    const denom = m23y * m23y + 2 * m23y * r4 - 2 * m23y * r34 + offset * offset + r4 * r4 - 2 * r4 * r34 - r23 * r23 - 2 * r23 * r34;
    const phi4 = 2 * fsAtan(numer / denom);
    const m34 = v2((r4 - r34) * -fsSin(phi4), (r4 - r34) * fsCos(phi4));
    const x2 = v2(-r12 * fsSin(phi12), m12[1] - r12 * fsCos(phi12));
    const x3 = m34 + r34 / (r34 + r23) * (m23 - m34);
    const x4 = v2(r4 * -fsSin(phi4), r4 * fsCos(phi4));
    const x6 = reflectAngle(x4, -PI / teeth - PI / 2);
    var chain = minorArc(v2(-m34[0], m34[1]), v2(-x4[0], x4[1]), v2(-x3[0], x3[1]), n);
    chain = concatSkip(chain, minorArc(v2(-m23[0], m23[1]), v2(-x3[0], x3[1]), v2(-x2[0], x2[1]), n));
    chain = concatSkip(chain, minorArc(m12, v2(-x2[0], x2[1]), x2, n));
    chain = concatSkip(chain, minorArc(m23, x2, x3, n));
    chain = concatSkip(chain, minorArc(m34, x3, x4, n));
    chain = concatSkip(chain, minorArc(v2(0, 0), x4, x6, n));
    return { "tooth" : dedupe2(chain), "rp" : rp, "pitch" : pitch };
}

function buildTimingPulley(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const built = timingTooth(definition.timingProfile, definition.numTeeth);
    const pts = gearFromTooth(built.tooth, definition.numTeeth);
    var circles = definition.axleHole ? [{ "center" : v2(0, 0), "radius" : mm(definition.axleDiameter) / 2 }] : [];
    makeSolid(context, id + "gear", [{ "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : zSign * definition.height }], circles, place, "Timing pulley");
    setVariable(context, prefix ~ "PitchDiameter", built.rp * 2 * millimeter);
    setVariable(context, prefix ~ "Pitch", built.pitch * millimeter);
}
