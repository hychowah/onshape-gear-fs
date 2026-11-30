function fsSin(a is number) returns number { return sin(a * radian); }
function fsCos(a is number) returns number { return cos(a * radian); }
function fsTan(a is number) returns number { return tan(a * radian); }
function fsAtan(x is number) returns number { return atan(x) / radian; }
function fsAtan2(y is number, x is number) returns number { return atan2(y, x) / radian; }
function fsAcos(x is number) returns number
{
    const c = max(-1, min(1, x));
    return acos(c) / radian;
}
function fsAsin(x is number) returns number
{
    const c = max(-1, min(1, x));
    return asin(c) / radian;
}

function v2(x is number, y is number) returns Vector { return vector(x, y); }

function rot2(p is Vector, angle is number) returns Vector
{
    const c = fsCos(angle);
    const s = fsSin(angle);
    return vector(p[0] * c - p[1] * s, p[0] * s + p[1] * c);
}

function rotMany(pts is array, angle is number) returns array
{
    var out = [];
    for (var p in pts)
        out = append(out, rot2(p, angle));
    return out;
}

function reflectXMany(pts is array) returns array
{
    var out = [];
    for (var p in pts)
        out = append(out, vector(p[0], -p[1]));
    return out;
}

function dedupe2(pts is array) returns array
{
    if (size(pts) == 0)
        return pts;
    var out = [pts[0]];
    for (var i = 1; i < size(pts); i += 1)
    {
        if (squaredNorm(pts[i] - out[size(out) - 1]) > 1e-16)
            out = append(out, pts[i]);
    }
    return out;
}

function closeLoop(pts is array) returns array
{
    var out = dedupe2(pts);
    if (size(out) > 1 && squaredNorm(out[0] - out[size(out) - 1]) > 1e-16)
        out = append(out, out[0]);
    return out;
}

function linspace(a is number, b is number, n is number) returns array
{
    var out = [];
    const count = max(2, n);
    for (var i = 0; i < count; i += 1)
        out = append(out, a + (b - a) * i / (count - 1));
    return out;
}

function concatSkip(acc is array, extra is array) returns array
{
    var out = acc;
    const start = (size(acc) > 0 && size(extra) > 0 && squaredNorm(extra[0] - acc[size(acc) - 1]) < 1e-12) ? 1 : 0;
    for (var i = start; i < size(extra); i += 1)
        out = append(out, extra[i]);
    return out;
}

function gearFromTooth(tooth is array, teeth is number) returns array
{
    const step = 2 * PI / teeth;
    var chain = tooth;
    var acc = tooth;
    for (var k = 0; k < teeth - 1; k += 1)
    {
        chain = rotMany(chain, step);
        acc = concatSkip(acc, chain);
    }
    return closeLoop(acc);
}

function solveInvolute(target is number, guess is number) returns number
{
    var x = guess;
    for (var i = 0; i < 60; i += 1)
    {
        const fx = fsTan(x) - x - target;
        if (abs(fx) < 1e-10)
            return x;
        const dfx = 1 / fsCos(x) - 1;
        if (abs(dfx) < 1e-12)
            return x;
        x = x - fx / dfx / 2;
    }
    return x;
}

function externalCenter(module is number, alpha is number, z1 is number, z2 is number, x1 is number, x2 is number) returns number
{
    const target = (fsTan(alpha) - alpha) + 2 * fsTan(alpha) * (x1 + x2) / (z1 + z2);
    const alphaW = solveInvolute(target, alpha);
    return module * (z1 + z2) / 2 * fsCos(alpha) / fsCos(alphaW);
}

function internalCenter(module is number, alpha is number, zRing is number, zPinion is number, xRing is number, xPinion is number) returns number
{
    const delta = zRing - zPinion;
    const target = (fsTan(alpha) - alpha) + 2 * fsTan(alpha) * (xRing - xPinion) / delta;
    const alphaW = solveInvolute(target, alpha);
    return module * delta / 2 * fsCos(alpha) / fsCos(alphaW);
}
