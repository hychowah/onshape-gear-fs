function wheelSpaceParameters(p is map) returns map
{
    var tool = p;
    tool.blankFace = p.face;
    tool.pitchRadius = -1 / (p.q * p.kappa);
    tool.contactSlope = p.flank / ((p.tip - p.root) * p.kappa);
    const throat = p.throated ? p.throat : p.outer;
    const gap = p.center - p.root - throat;
    if (gap <= 1e-5 || p.center - throat <= 0 || p.center - throat >= p.tip)
        throw regenError("Wide-wheel blank must clear the worm root cylinder. Reduce addendum.");
    const margin = min(gap / 4, max(0.01, (p.tip - p.root) * 0.025));
    tool.roof = p.outer + gap / 2;
    // End caps are either beyond the side face or radially outside the blank.
    var end = sqrt(p.tip ^ 2 - (p.center - p.outer - gap / 4) ^ 2);
    if (p.throated)
    {
        tool.roof = (p.center + p.outer) / 2;
        tool.roofCircle = p.center - p.throat - gap / 2;
        // Smooth closure outside the blank. This blend stays above both the
        // toroidal throat and rim, and below the worm-root exclusion surface.
        tool.roofBlendSquared = 2 * ((p.center - p.throat) ^ 2 - tool.roofCircle ^ 2) *
            ((p.center - p.outer) ^ 2 - (p.center - tool.roof) ^ 2);
        end = sqrt(p.tip ^ 2 - (p.center - p.outer - margin / 2) ^ 2);
    }
    tool.face = 2 * min(p.face / 2 + margin, end);
    if (tool.face / 2 >= p.tip * 0.999)
        throw regenError("Wide-wheel cutter reaches the worm axis branch limit.");
    tool.axialRadius = sqrt(p.tip ^ 2 - (p.center - tool.roof) ^ 2);
    tool.axialAngle = fsAsin(tool.face / (2 * tool.axialRadius));
    return tool;
}

function wheelBlankRadius(p is map, w is number) returns number
{
    if (!p.throated)
        return p.outer;
    const circle = p.center - p.throat;
    return min(p.outer, p.center - sqrt(max(0, circle * circle - w * w)));
}

function wheelSpaceRoof(p is map, w is number) returns number
{
    if (!p.throated)
        return p.roof;
    const b = p.center - p.roof;
    const a = p.roofCircle ^ 2 - w * w;
    return p.center - sqrt((a + b * b + sqrt((a - b * b) ^ 2 + p.roofBlendSquared)) / 2);
}

function wheelSpaceAngularValue(p is map, rho is number, w is number, z is number, side is number) returns map
{
    const y = sqrt(max(0, rho * rho - z * z));
    const r = sqrt(w * w + (p.center - y) ^ 2);
    const b = (side == 0 ? 1 : -1) * p.flank / (p.tip - p.root);
    var a = p.phase + b * (r - p.root);
    if (side == 1)
        a += p.fallStart + p.flank;
    const theta = fsAtan2(y - p.center, w);
    const phi = theta - a - p.kappa * z + PI / 2;
    return { "angle" : fsAtan2(y, -z) - p.q * phi,
        "derivative" : (1 + p.q * p.kappa * y + p.q * z * (w / (r * r) + b * (p.center - y) / r)) / y };
}

// Bisection only needs the derivative. Avoid atan2 calls and result maps at
// every root-refinement step; keep the same formula and iteration count.
function wheelSpaceAngularDerivative(p is map, rho is number, w is number, z is number, side is number) returns number
{
    const y = sqrt(max(0, rho * rho - z * z));
    const r = sqrt(w * w + (p.center - y) ^ 2);
    const b = (side == 0 ? 1 : -1) * p.flank / (p.tip - p.root);
    return (1 + p.q * p.kappa * y + p.q * z * (w / (r * r) + b * (p.center - y) / r)) / y;
}

// The union of worm positions at fixed wheel radius is an angular interval.
// Its extremes include stationary flank contacts and thread-tip endpoints.
// Choosing the global extremes removes the folded local edge branches.
function wheelSweptSpaceAngles(p is map, rho is number, w is number, cache is box) returns array
{
    const key = [rho, w];
    if (cache[][key] is array)
        return cache[][key];
    const floorR = p.center - sqrt(p.tip * p.tip - w * w);
    const zMax = sqrt(max(0, rho * rho - floorR * floorR));
    var angles = [];
    for (var side = 0; side < 2; side += 1)
    {
        var za = -zMax;
        var at = wheelSpaceAngularValue(p, rho, w, za, side);
        var best = at.angle;
        for (var i = 1; i <= 16; i += 1)
        {
            const zb = -zMax + 2 * zMax * i / 16;
            const next = wheelSpaceAngularValue(p, rho, w, zb, side);
            best = side == 0 ? max(best, next.angle) : min(best, next.angle);
            if (at.derivative * next.derivative < 0)
            {
                var lo = za;
                var hi = zb;
                var dlo = at.derivative;
                for (var j = 0; j < 36; j += 1)
                {
                    const mid = (lo + hi) / 2;
                    const derivative = wheelSpaceAngularDerivative(p, rho, w, mid, side);
                    if (dlo * derivative <= 0)
                        hi = mid;
                    else
                    {
                        lo = mid;
                        dlo = derivative;
                    }
                }
                const candidate = wheelSpaceAngularValue(p, rho, w, (lo + hi) / 2, side).angle;
                best = side == 0 ? max(best, candidate) : min(best, candidate);
            }
            za = zb;
            at = next;
        }
        angles = append(angles, best);
    }
    cache[][key] = angles;
    return angles;
}

// Direct section contact follows the generating-rack method illustrated by
// Younseo Lee, Worm Gear v2.0. These equations
// are rederived for this studio's normal module, phase and wheel coordinates.
// Intersect the contact normal with the reference pitch point. The result
// supplies the wheel radius and its derivative without a worm-motion search.
function wheelContactRadius(p is map, x is number, w is number, side is number) returns map
{
    const r2 = x * x + w * w;
    const r = sqrt(r2);
    const slope = p.contactSlope * (side == 0 ? 1 : -1);
    const dx = -slope * x / r - w / (p.kappa * r2);
    if (abs(dx) < 1e-14)
        return {};
    const ddx = -slope * w * w / (r2 * r) + 2 * w * x / (p.kappa * r2 * r2);
    const numerator = p.center - p.pitchRadius - x;
    const along = numerator / dx;
    const derivative = (-dx - numerator * ddx) / (dx * dx);
    const y = x - p.center;
    return { "radiusSquared" : along * along + y * y,
        "derivative" : 2 * (along * derivative + y), "along" : along, "slope" : dx };
}

// Cache monotone radial branches once per section. A pole makes the direct
// parameterization unsuitable; an empty result selects the swept solver.
function wheelContactSection(p is map, w is number, side is number, cache is box) returns array
{
    const key = ["contactSection", w, side];
    if (cache[][key] is array)
        return cache[][key];
    const lo = sqrt(max(p.root * p.root - w * w, 0));
    const hi = sqrt(p.tip * p.tip - w * w);
    const a = wheelContactRadius(p, lo, w, side);
    const b = wheelContactRadius(p, hi, w, side);
    if (a.slope == undefined || b.slope == undefined || a.slope * b.slope <= 0)
    {
        cache[][key] = [];
        return [];
    }
    var points = [[lo, a.radiusSquared]];
    var previous = lo;
    var value = a;
    for (var i = 1; i <= 16; i += 1)
    {
        const x = lo + (hi - lo) * i / 16;
        const current = wheelContactRadius(p, x, w, side);
        if (current.slope == undefined)
        {
            cache[][key] = [];
            return [];
        }
        if (current.derivative * value.derivative < 0)
        {
            var lower = previous;
            var upper = x;
            var derivative = value.derivative;
            for (var j = 0; j < 40; j += 1)
            {
                const mid = (lower + upper) / 2;
                const at = wheelContactRadius(p, mid, w, side);
                if (at.derivative * derivative <= 0)
                    upper = mid;
                else
                {
                    lower = mid;
                    derivative = at.derivative;
                }
            }
            const root = (lower + upper) / 2;
            points = append(points, [root, wheelContactRadius(p, root, w, side).radiusSquared]);
        }
        previous = x;
        value = current;
    }
    points = append(points, [hi, b.radiusSquared]);
    cache[][key] = points;
    return points;
}

function wheelDirectSpaceAngles(p is map, rho is number, w is number, cache is box) returns array
{
    const sections = [wheelContactSection(p, w, 0, cache), wheelContactSection(p, w, 1, cache)];
    if (size(sections[0]) == 0 || size(sections[1]) == 0)
        return [];
    const floorR = p.center - sqrt(p.tip * p.tip - w * w);
    const zMax = sqrt(max(0, rho * rho - floorR * floorR));
    const target = rho * rho;
    // At both tip endpoints y = floorR and the worm radius is p.tip.
    // Reversing z reverses only the azimuth and screw-motion offsets.
    const halfSpread = abs(fsAtan2(zMax, floorR) + p.q * p.kappa * zMax);
    const tipTheta = fsAtan2(floorR - p.center, w);
    var angles = [];
    for (var side = 0; side < 2; side += 1)
    {
        const tipPhase = p.phase + (side == 0 ? p.flank : p.fallStart);
        const middle = PI / 2 - p.q * (tipTheta - tipPhase + PI / 2);
        var best = side == 0 ? middle + halfSpread : middle - halfSpread;
        const section = sections[side];
        for (var i = 0; i < size(section) - 1; i += 1)
        {
            var lo = section[i][0];
            var hi = section[i + 1][0];
            const rl = section[i][1];
            const rh = section[i + 1][1];
            if (target < min(rl, rh) || target > max(rl, rh))
                continue;
            var fl = rl - target;
            var x = (lo + hi) / 2;
            for (var j = 0; j < 48; j += 1)
            {
                const at = wheelContactRadius(p, x, w, side);
                const residual = at.radiusSquared - target;
                if (abs(residual) < 1e-12)
                    break;
                if (fl * residual <= 0)
                    hi = x;
                else
                {
                    lo = x;
                    fl = residual;
                }
                if (hi - lo < 1e-12)
                {
                    x = (lo + hi) / 2;
                    break;
                }
                const trial = at.derivative == 0 ? inf : x - residual / at.derivative;
                x = trial > lo && trial < hi ? trial : (lo + hi) / 2;
            }
            const at = wheelContactRadius(p, x, w, side);
            // An unresolved inverse uses the original solver, never an
            // unchecked contact point or a relaxed surface-fit tolerance.
            if (abs(at.radiusSquared - target) > 1e-10 * (1 + target))
                return [];
            const r = sqrt(x * x + w * w);
            var phase = p.phase + (side == 0 ? 1 : -1) * p.flank / (p.tip - p.root) * (r - p.root);
            if (side == 1)
                phase += p.fallStart + p.flank;
            const rackX = (fsAtan2(w, x) - phase) / p.kappa;
            const shift = at.along - rackX;
            var angle = fsAtan2(p.center - x, -at.along) - shift / p.pitchRadius;
            angle += 2 * PI * round((PI / 2 - angle) / (2 * PI));
            best = side == 0 ? max(best, angle) : min(best, angle);
        }
        angles = append(angles, best);
    }
    return angles;
}

function wheelSpaceAngles(p is map, rho is number, w is number, cache is box) returns array
{
    // The centered hob has opposite flank phases. Reversing w and worm
    // axial position exchanges the flanks and reflects the angle about pi/2.
    if (p.standard == true && w < 0)
    {
        const opposite = wheelSpaceAngles(p, rho, -w, cache);
        return [PI - opposite[1], PI - opposite[0]];
    }
    const key = [rho, w];
    if (cache[][key] is array)
        return cache[][key];
    if (p.standard == true)
    {
        const direct = wheelDirectSpaceAngles(p, rho, w, cache);
        if (size(direct) == 2)
        {
            cache[][key] = direct;
            return direct;
        }
    }
    return wheelSweptSpaceAngles(p, rho, w, cache);
}

function wheelSpacePoint(p is map, part is number, u is number, v is number, cache is box) returns Vector
{
    // One-sided continuation for regular boundary derivatives in the fit.
    if (u < 0)
        return 2 * wheelSpacePoint(p, part, 0, v, cache) - wheelSpacePoint(p, part, -u, v, cache);
    if (u > 1)
        return 2 * wheelSpacePoint(p, part, 1, v, cache) - wheelSpacePoint(p, part, 2 - u, v, cache);
    const w = p.axialRadius * fsSin((2 * v - 1) * p.axialAngle);
    const floorR = p.center - sqrt(p.tip * p.tip - w * w);
    const roof = wheelSpaceRoof(p, w);
    var rho;
    var theta;
    if (part == 0 || part == 2)
    {
        const t = part == 0 ? 1 - u : u;
        rho = sqrt(floorR * floorR + (roof * roof - floorR * floorR) * t * t);
        theta = wheelSpaceAngles(p, rho, w, cache)[part == 0 ? 0 : 1];
    }
    else
    {
        rho = part == 1 ? floorR : roof;
        const angles = wheelSpaceAngles(p, rho, w, cache);
        theta = part == 1 ? angles[0] + (angles[1] - angles[0]) * u : angles[1] + (angles[0] - angles[1]) * u;
    }
    return vector(p.hand * rho * fsCos(theta), rho * fsSin(theta), w);
}

// Dyadic refinement revisits existing (u,v) nodes. Their values and
// derivatives do not depend on the grid spacing, so retain the full jet.
function wheelSpaceNode(p is map, part is number, u is number, v is number, cache is box) returns map
{
    const key = ["node", part, u, v];
    if (cache[][key] is map)
        return cache[][key];
    const eps = 1e-4;
    const pt = wheelSpacePoint(p, part, u, v, cache);
    const du = (wheelSpacePoint(p, part, u + eps, v, cache) - wheelSpacePoint(p, part, u - eps, v, cache)) / (2 * eps);
    const dv = (wheelSpacePoint(p, part, u, v + eps, cache) - wheelSpacePoint(p, part, u, v - eps, cache)) / (2 * eps);
    const mixed = (wheelSpacePoint(p, part, u + eps, v + eps, cache) - wheelSpacePoint(p, part, u - eps, v + eps, cache)
        - wheelSpacePoint(p, part, u + eps, v - eps, cache) + wheelSpacePoint(p, part, u - eps, v - eps, cache)) / (4 * eps * eps);
    const node = { "p" : pt, "du" : du, "dv" : dv, "mixed" : mixed };
    cache[][key] = node;
    return node;
}

function wheelSpaceGridNodes(p is map, part is number, us is array, vs is array, cache is box) returns array
{
    var nodes = [];
    for (var u in us)
    {
        var row = [];
        for (var v in vs)
            row = append(row, wheelSpaceNode(p, part, u, v, cache));
        nodes = append(nodes, row);
    }
    var grid = [];
    for (var i = 0; i <= 3 * (size(us) - 1); i += 1)
    {
        const ni = floor((i + 1) / 3);
        const ou = i % 3 == 1 ? (us[ni + 1] - us[ni]) / 3 :
            (i % 3 == 2 ? -(us[ni] - us[ni - 1]) / 3 : 0);
        var row = [];
        for (var j = 0; j <= 3 * (size(vs) - 1); j += 1)
        {
            const nj = floor((j + 1) / 3);
            const ov = j % 3 == 1 ? (vs[nj + 1] - vs[nj]) / 3 :
                (j % 3 == 2 ? -(vs[nj] - vs[nj - 1]) / 3 : 0);
            const n = nodes[ni][nj];
            row = append(row, n.p + n.du * ou + n.dv * ov + n.mixed * ou * ov);
        }
        grid = append(grid, row);
    }
    return grid;
}

function wheelSpaceGrid(p is map, part is number, steps is number, cache is box) returns array
{
    var nodes = [];
    for (var i = 0; i <= steps; i += 1)
        nodes = append(nodes, i / steps);
    return wheelSpaceGridNodes(p, part, nodes, nodes, cache);
}

function wheelNodeKnots(nodes is array) returns array
{
    var knots = [0, 0, 0, 0];
    for (var i = 1; i < size(nodes) - 1; i += 1)
        knots = concatenateArrays(knots, [nodes[i], nodes[i]]);
    return concatenateArrays(knots, [1, 1, 1, 1]);
}

function wheelRefineNodes(nodes is array, marked is map) returns array
{
    var result = [];
    for (var i = 0; i < size(nodes) - 1; i += 1)
    {
        result = append(result, nodes[i]);
        if (marked[i] == true)
            result = append(result, (nodes[i] + nodes[i + 1]) / 2);
    }
    return append(result, nodes[size(nodes) - 1]);
}

function wheelBezierPoint(grid is array, i is number, j is number, u is number, v is number) returns Vector
{
    const bu = [(1 - u) ^ 3, 3 * u * (1 - u) ^ 2, 3 * u ^ 2 * (1 - u), u ^ 3];
    const bv = [(1 - v) ^ 3, 3 * v * (1 - v) ^ 2, 3 * v ^ 2 * (1 - v), v ^ 3];
    var point = vector(0, 0, 0);
    for (var a = 0; a < 4; a += 1)
        for (var b = 0; b < 4; b += 1)
            point += grid[3 * i + a][3 * j + b] * bu[a] * bv[b];
    return point;
}

// The joins run in V. Share those knots, but size U independently for each
// surface. The circular floor and roof usually need just one cubic in U.
function fittedThroatedSpace(p is map, cache is box) returns map
{
    var vs = [];
    for (var i = 0; i <= 8; i += 1)
        vs = append(vs, i / 8);
    var usByPart = [vs, [0, 1], vs, [0, 1]];
    var passedCells = {};
    for (var pass = 0; pass < 10; pass += 1)
    {
        var grids = [];
        var nextUs = [];
        var badV = {};
        var rejected = false;
        var worst = 0;
        for (var part = 0; part < 4; part += 1)
        {
            var badU = {};
            const us = usByPart[part];
            const grid = wheelSpaceGridNodes(p, part, us, vs, cache);
            grids = append(grids, grid);
            for (var i = 0; i < size(us) - 1; i += 1)
                for (var j = 0; j < size(vs) - 1; j += 1)
                {
                    const hu = us[i + 1] - us[i];
                    const hv = vs[j + 1] - vs[j];
                    // The four corner jets and interval lengths completely
                    // determine this cell, even if neighboring cells split.
                    const key = [part, us[i], us[i + 1], vs[j], vs[j + 1]];
                    if (passedCells[key] is number)
                    {
                        worst = max(worst, passedCells[key]);
                        continue;
                    }
                    var error = 0;
                    for (var uv in [[0.5, 0.5], [0.2113, 0.7887], [0.7887, 0.2113]])
                        error = max(error, norm(wheelBezierPoint(grid, i, j, uv[0], uv[1]) -
                            wheelSpacePoint(p, part, us[i] + hu * uv[0], vs[j] + hv * uv[1], cache)));
                    worst = max(worst, error);
                    if (error < 0.000125)
                    {
                        passedCells[key] = error;
                        continue;
                    }
                    rejected = true;
                    const u = (us[i] + us[i + 1]) / 2;
                    const v = (vs[j] + vs[j + 1]) / 2;
                    const exact = wheelSpacePoint(p, part, u, v, cache);
                    const ua = wheelSpaceNode(p, part, us[i], v, cache);
                    const ub = wheelSpaceNode(p, part, us[i + 1], v, cache);
                    const va = wheelSpaceNode(p, part, u, vs[j], cache);
                    const vb = wheelSpaceNode(p, part, u, vs[j + 1], cache);
                    const eu = norm((ua.p + ub.p) / 2 + (ua.du - ub.du) * hu / 8 - exact);
                    const ev = norm((va.p + vb.p) / 2 + (va.dv - vb.dv) * hv / 8 - exact);
                    if (eu >= ev || eu > 0.0000625)
                        badU[i] = true;
                    if (ev >= eu || ev > 0.0000625)
                        badV[j] = true;
                }
            nextUs = append(nextUs, wheelRefineNodes(us, badU));
        }
        if (!rejected)
        {
            var uKnots = [];
            for (var nodes in usByPart)
                uKnots = append(uKnots, wheelNodeKnots(nodes));
            return { "grids" : grids, "uKnotsByPart" : uKnots, "vKnots" : wheelNodeKnots(vs), "error" : worst };
        }
        usByPart = nextUs;
        vs = wheelRefineNodes(vs, badV);
        var largest = 0;
        for (var nodes in usByPart)
            largest = max(largest, size(nodes));
        if (largest > 129 || size(vs) > 129 || largest * size(vs) > 10000)
            break;
    }
    throw regenError("Curved-wheel cutting surfaces exceed approximation tolerance.");
}

function fittedWheelSpace(p is map) returns map
{
    const cache = new box({});
    // At a curved blank's shoulder the top land can be narrower than at
    // either neighboring sample. A narrow blank can also end inside the cutter.
    const checkFace = p.backlash > 0 ? min(p.face, p.blankFace) : p.face;
    var sections = [];
    for (var i = 0; i <= 32; i += 1)
        sections = append(sections, checkFace * (i / 32 - 0.5));
    if (p.backlash > 0 && p.throated)
    {
        const shoulder = sqrt((p.center - p.throat) ^ 2 - (p.center - p.outer) ^ 2);
        if (shoulder < checkFace / 2)
            sections = concatenateArrays(sections, [-shoulder, shoulder]);
    }
    for (var w in sections)
    {
        const floorR = p.center - sqrt(p.tip * p.tip - w * w);
        const rim = wheelBlankRadius(p, w);
        if (floorR < rim)
        {
            const angles = wheelSpaceAngles(p, rim, w, cache);
            if (angles[0] - angles[1] >= 2 * PI / p.teeth - 1e-5)
                throw regenError("Generated tooth spaces remove the wheel top lands. Reduce wheel backlash or adjust addendum or worm diameter.");
        }
    }
    if (p.throated)
        return fittedThroatedSpace(p, cache);
    // Some shifted cutters need finer resolution near changes between the
    // active flank and thread-tip branches. Keep the same error threshold.
    for (var steps in [4, 8, 16, 32, 64])
    {
        var grids = [];
        var error = 0;
        const weights = [1, 3, 3, 1];
        for (var part = 0; part < 4; part += 1)
        {
            const grid = wheelSpaceGrid(p, part, steps, cache);
            grids = append(grids, grid);
            for (var i = 0; i < steps; i += 1)
            {
                for (var j = 0; j < steps; j += 1)
                {
                    var at = vector(0, 0, 0);
                    for (var a = 0; a < 4; a += 1)
                        for (var b = 0; b < 4; b += 1)
                            at += grid[3 * i + a][3 * j + b] * weights[a] * weights[b] / 64;
                    error = max(error, norm(at - wheelSpacePoint(p, part, (i + 0.5) / steps, (j + 0.5) / steps, cache)));
                    if (error >= 0.00025)
                        break;
                }
                if (error >= 0.00025)
                    break;
            }
            // A rejected grid will be rebuilt at higher resolution. Do not
            // fit its remaining patches; every patch is checked on acceptance.
            if (error >= 0.00025)
                break;
        }
        if (error < 0.00025)
            return { "grids" : grids, "steps" : steps, "uKnots" : wormSplineKnots(steps), "vKnots" : wormSplineKnots(steps), "error" : error };
    }
    throw regenError("Wide-wheel cutting surfaces exceed approximation tolerance.");
}
