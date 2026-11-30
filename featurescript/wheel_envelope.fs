// Conjugate wheel: envelope of the actual worm, not a tilted spur gear.
// Axes in the generating frame: worm Z, wheel X through (0,-center,0).
// q = -starts/teeth. The equation n.(v_worm-v_wheel)=0 gives contact Z.
function wheelContact(p is map, r is number, w is number, side is number) returns map
{
    const theta = -fsAcos(w / r);
    const b = (side == 0 ? 1 : -1) * p.flank / (p.tip - p.root);
    var a = p.phase + b * (r - p.root);
    if (side == 1)
        a += p.fallStart + p.flank;
    const den = -fsCos(theta) + r * fsSin(theta) * b;
    if (abs(den) < 1e-10)
        throw regenError("Singular worm-wheel contact. Reduce face width or increase worm diameter.");
    const z = (r / p.q + r * p.kappa * (r * fsSin(theta) + p.center)) / den;
    const phi = theta - a - p.kappa * z + PI / 2;
    return { "point" : wheelFramePoint(p, r, theta, z, phi), "z" : z, "phi" : phi };
}

function wheelFramePoint(p is map, r is number, theta is number, z is number, phi is number) returns Vector
{
    const psi = p.q * phi;
    const y = p.center + r * fsSin(theta);
    return vector(fsSin(psi) * y - fsCos(psi) * z, fsCos(psi) * y + fsSin(psi) * z, r * fsCos(theta));
}

function wheelTipEdge(p is map, w is number, side is number, z is number) returns Vector
{
    const theta = -fsAcos(w / p.tip);
    const a = p.phase + (side == 0 ? p.flank : p.fallStart);
    const phi = theta - a - p.kappa * z + PI / 2;
    return wheelFramePoint(p, p.tip, theta, z, phi);
}

function wheelSlice(p is map, w is number) returns map
{
    var top = [];
    var zTip = [];
    for (var side = 0; side < 2; side += 1)
    {
        const tip = wheelContact(p, p.tip, w, side);
        if (norm(v2(tip.point[0], tip.point[1])) >= p.outer)
            throw regenError("Wheel face or addendum leaves no usable contact flank. Reduce face width.");
        var hi = p.tip;
        var lo = p.root;
        var found = false;
        // First crossing from the tip selects the local branch before a pole.
        for (var i = 1; i <= 64; i += 1)
        {
            lo = p.tip + (p.root - p.tip) * i / 64;
            const at = wheelContact(p, lo, w, side).point;
            if (norm(v2(at[0], at[1])) >= p.outer)
            {
                found = true;
                break;
            }
            hi = lo;
        }
        if (!found)
            throw regenError("No contact flank reaches the wheel rim. Adjust addendum or worm diameter.");
        for (var i = 0; i < 45; i += 1)
        {
            const mid = (lo + hi) / 2;
            const at = wheelContact(p, mid, w, side).point;
            if (norm(v2(at[0], at[1])) >= p.outer)
                lo = mid;
            else
                hi = mid;
        }
        top = append(top, (lo + hi) / 2);
        zTip = append(zTip, tip.z);
    }
    const a = wheelContact(p, top[0], w, 0).point;
    const b = wheelContact(p, top[1], w, 1).point;
    const angles = [fsAtan2(a[1], a[0]), fsAtan2(b[1], b[0])];
    if (angles[0] - angles[1] <= 0 || angles[0] - angles[1] >= 2 * PI / p.teeth - 1e-5)
        throw regenError("Generated tooth spaces overlap. Reduce face width or addendum.");
    return { "top" : top, "zTip" : zTip, "angles" : angles };
}

// One tooth cell: two contact flanks, two tip-edge sweeps, root and top land.
function wheelEnvelopePoint(p is map, row is map, part is number, u is number, w is number) returns Vector
{
    var pt;
    if (part == 0)
        pt = wheelContact(p, row.top[0] + (p.tip - row.top[0]) * u, w, 0).point;
    else if (part == 1)
        pt = wheelTipEdge(p, w, 0, row.zTip[0] * (1 - u));
    else if (part == 2)
    {
        const a = wheelTipEdge(p, w, 0, 0);
        const b = wheelTipEdge(p, w, 1, 0);
        const theta = fsAtan2(a[1], a[0]) + (fsAtan2(b[1], b[0]) - fsAtan2(a[1], a[0])) * u;
        const rho = norm(v2(a[0], a[1]));
        pt = vector(rho * fsCos(theta), rho * fsSin(theta), w);
    }
    else if (part == 3)
        pt = wheelTipEdge(p, w, 1, row.zTip[1] * u);
    else if (part == 4)
        pt = wheelContact(p, p.tip + (row.top[1] - p.tip) * u, w, 1).point;
    else
    {
        const theta = row.angles[1] + (row.angles[0] - 2 * PI / p.teeth - row.angles[1]) * u;
        pt = vector(p.outer * fsCos(theta), p.outer * fsSin(theta), w);
    }
    return vector(p.hand * pt[0], pt[1], w);
}

function wheelEnvelopeGrid(p is map, part is number, steps is number, slices is array) returns array
{
    const eps = 1e-4;
    var nodes = [];
    for (var i = 0; i <= steps; i += 1)
    {
        const u = i / steps;
        var row = [];
        for (var j = 0; j <= steps; j += 1)
        {
            const w = p.face * (j / steps - 0.5);
            var value = [];
            var du = [];
            for (var k = 0; k < 3; k += 1)
            {
                const wk = w + (k - 1) * p.face * eps;
                value = append(value, wheelEnvelopePoint(p, slices[j][k], part, u, wk));
                du = append(du, (wheelEnvelopePoint(p, slices[j][k], part, u + eps, wk) - wheelEnvelopePoint(p, slices[j][k], part, u - eps, wk)) / (2 * eps));
            }
            row = append(row, { "p" : value[1], "du" : du[1], "dv" : (value[2] - value[0]) / (2 * eps), "mixed" : (du[2] - du[0]) / (2 * eps) });
        }
        nodes = append(nodes, row);
    }
    var grid = [];
    for (var i = 0; i <= 3 * steps; i += 1)
    {
        const ni = floor((i + 1) / 3);
        const ou = (i % 3 == 1 ? 1 : (i % 3 == 2 ? -1 : 0)) / (3 * steps);
        var row = [];
        for (var j = 0; j <= 3 * steps; j += 1)
        {
            const nj = floor((j + 1) / 3);
            const ov = (j % 3 == 1 ? 1 : (j % 3 == 2 ? -1 : 0)) / (3 * steps);
            const n = nodes[ni][nj];
            row = append(row, n.p + n.du * ou + n.dv * ov + n.mixed * ou * ov);
        }
        grid = append(grid, row);
    }
    return grid;
}

function fittedWheelEnvelope(p is map) returns map
{
    for (var steps in [4, 8, 16])
    {
        var slices = [];
        var mids = [];
        for (var j = 0; j <= steps; j += 1)
        {
            var row = [];
            for (var k = -1; k <= 1; k += 1)
                row = append(row, wheelSlice(p, p.face * (j / steps - 0.5 + k * 1e-4)));
            slices = append(slices, row);
            if (j < steps)
                mids = append(mids, wheelSlice(p, p.face * ((j + 0.5) / steps - 0.5)));
        }
        var grids = [];
        var error = 0;
        const weights = [1, 3, 3, 1];
        for (var part = 0; part < 6; part += 1)
        {
            const grid = wheelEnvelopeGrid(p, part, steps, slices);
            grids = append(grids, grid);
            for (var i = 0; i < steps; i += 1)
                for (var j = 0; j < steps; j += 1)
                {
                    var at = vector(0, 0, 0);
                    for (var a = 0; a < 4; a += 1)
                        for (var b = 0; b < 4; b += 1)
                            at += grid[3 * i + a][3 * j + b] * weights[a] * weights[b] / 64;
                    error = max(error, norm(at - wheelEnvelopePoint(p, mids[j], part, (i + 0.5) / steps, p.face * ((j + 0.5) / steps - 0.5))));
                }
        }
        if (error < 0.0005)
            return { "grids" : grids, "steps" : steps, "error" : error };
    }
    throw regenError("Contact surface exceeds approximation tolerance. Reduce face width.");
}

// Check the selected envelope branch against the swept worm volume. A local
// equation-of-meshing solution can be covered by another phase (undercutting).
function checkWheelEnvelope(p is map)
{
    for (var iv = 0; iv <= 8; iv += 1)
    {
        const w = p.face * (iv / 8 - 0.5);
        const row = wheelSlice(p, w);
        const floorR = p.center - sqrt(p.tip * p.tip - w * w);
        for (var part = 0; part < 6; part += 1)
            for (var u in [0, 0.5, 1])
            {
                var pt = wheelEnvelopePoint(p, row, part, u, w);
                pt[0] *= p.hand; // validate the right-handed generating frame
                const rho = norm(v2(pt[0], pt[1]));
                if (rho <= floorR + 1e-9)
                    continue;
                const theta = fsAtan2(pt[1], pt[0]);
                const limit = fsAcos(floorR / rho);
                const phiA = (PI / 2 - theta - limit) / p.q;
                const phiB = (PI / 2 - theta + limit) / p.q;
                const n = max(16, ceil(abs(phiB - phiA) * p.starts * 64 / (2 * PI)));
                if (n > 4096)
                    throw regenError("Tooth count requires too many contact checks. Reduce tooth count.");
                for (var j = 0; j <= n; j += 1)
                {
                    const phi = phiA + (phiB - phiA) * j / n;
                    const psi = p.q * phi;
                    const y = fsCos(psi) * pt[1] + fsSin(psi) * pt[0] - p.center;
                    const z = fsSin(psi) * pt[1] - fsCos(psi) * pt[0];
                    const r = sqrt(w * w + y * y);
                    const period = 2 * p.halfPitch;
                    const raw = fsAtan2(y, w) - p.kappa * z - phi + PI / 2 - p.phase;
                    const eta = (raw % period + period) % period;
                    var toolR = p.root;
                    if (eta < p.flank)
                        toolR = p.root + (p.tip - p.root) * eta / p.flank;
                    else if (eta < p.fallStart)
                        toolR = p.tip;
                    else if (eta < p.fallStart + p.flank)
                        toolR = p.tip - (p.tip - p.root) * (eta - p.fallStart) / p.flank;
                    if (toolR - r > 0.0005)
                        throw regenError("Worm-wheel envelope is undercut or self-interfering. Reduce face width or starts, or increase worm diameter.");
                }
            }
    }
}

// A full-width six-patch cell is only valid while both contact flanks
// reach the blank at every axial slice. Wider blanks need bounded cutters.
function wheelNeedsClipping(p is map) returns boolean
{
    if (p.face / 2 >= p.root * 0.9)
        return true;
    for (var i = 0; i <= 8; i += 1)
        for (var side = 0; side < 2; side += 1)
        {
            const at = wheelContact(p, p.tip, p.face * (i / 8 - 0.5), side).point;
            if (norm(v2(at[0], at[1])) >= p.outer)
                return true;
        }
    return false;
}
