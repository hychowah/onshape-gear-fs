function hypoCalcYp(p is number, a is number, e is number, n is number) returns number
{
    return fsAtan(fsSin(n * a) / (fsCos(n * a) + (n * p) / (e * (n + 1))));
}

function hypoPoint(p is number, d is number, e is number, n is number, a is number) returns Vector
{
    const yp = hypoCalcYp(p, a, e, n);
    return v2((n * p) * fsCos(a) + e * fsCos((n + 1) * a) - d / 2 * fsCos(yp + a),
        (n * p) * fsSin(a) + e * fsSin((n + 1) * a) - d / 2 * fsSin(yp + a));
}

function hypoPressureDeg(p is number, d is number, n is number, a is number) returns number
{
    const ex = sqrt(2);
    const r3 = p * n;
    const rg = r3 / ex;
    const pp = rg * sqrt(ex * ex + 1 - 2 * ex * fsCos(a)) - d / 2;
    return fsAsin((r3 * fsCos(a) - rg) / (pp + d / 2)) * 180 / PI;
}

function hypoLimitRadius(p is number, d is number, e is number, n is number, a is number) returns number
{
    const ex = sqrt(2);
    const r3 = p * n;
    const rg = r3 / ex;
    const q = sqrt(r3 * r3 + rg * rg - 2 * r3 * rg * fsCos(a));
    const x = rg - e + (q - d / 2) * (r3 * fsCos(a) - rg) / q;
    const y = (q - d / 2) * r3 * fsSin(a) / q;
    return sqrt(x * x + y * y);
}

function hypocycloidCam(pinRadius is number, roller is number, ecc is number, teeth is number, segments is number, limitDeg is number, offset is number) returns array
{
    const n = teeth;
    const p = pinRadius / n;
    const q = 2 * PI / segments;
    var minAngle = -1;
    var maxAngle = -1;
    for (var i = 0; i < 180; i += 1)
    {
        const x = hypoPressureDeg(p, roller, n, i * PI / 180);
        if (x < limitDeg && minAngle < 0)
            minAngle = i;
        if (x < -limitDeg && maxAngle < 0)
            maxAngle = i - 1;
    }
    var minR = 0;
    var maxR = 1e9;
    if (minAngle >= 0 && maxAngle >= 0)
    {
        minR = hypoLimitRadius(p, roller, ecc, n, minAngle * PI / 180);
        maxR = hypoLimitRadius(p, roller, ecc, n, maxAngle * PI / 180);
    }
    var lobe = [];
    for (var i = 0; i < segments; i += 1)
    {
        var pt = hypoPoint(p, roller, ecc, n, q * (i + 1) / n);
        const rad = norm(pt);
        if (minAngle >= 0 && (rad > maxR || rad < minR))
            pt = pt * (rad - offset) / rad;
        lobe = append(lobe, v2(pt[0] - ecc, pt[1]));
    }
    const center = v2(-ecc, 0);
    var all = lobe;
    for (var k = 1; k < n; k += 1)
    {
        var turned = [];
        for (var pt in lobe)
            turned = append(turned, center + rot2(pt - center, k * 2 * PI / n));
        all = concatSkip(all, turned);
    }
    return closeLoop(all);
}
