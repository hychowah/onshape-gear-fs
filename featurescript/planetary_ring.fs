// The physical ring root is the outer land of a tooth SPACE. In the frame
// of the involute tangent, its point is (base, -base * roll); the fillet
// center is one radius to its left and lies on the circle of radius R - f.
function planetaryRingFillet(flank is map, rootRadius is number, radius is number) returns map
{
    const base = flank.radius;
    const centerRadius = rootRadius - radius;
    if (centerRadius < base)
        throw regenError("Ring root fillet leaves no tangent working flank.", ["ringRootFillet"]);
    const offset = sqrt((centerRadius - base) * (centerRadius + base));
    const roll = (radius + offset) / base;
    if (roll * roll <= flank.start || roll * roll >= flank.end)
        throw regenError("Ring root fillet consumes the working flank or is too small to resolve.", ["ringRootFillet"]);
    const tangent = flank.rotation + roll;
    const center = rot2(v2(base, -offset), tangent);
    const landAngle = fsAtan2(center[1], center[0]);
    if (landAngle >= -1e-10)
        throw regenError("Opposing ring root fillets consume the root land.", ["ringRootFillet"]);
    const start = tangent - PI / 2;
    return { "kind" : "arc", "role" : "ringFillet", "radius" : radius, "center" : center,
        "start" : start, "span" : landAngle - start, "landAngle" : landAngle, "rollSquared" : roll * roll };
}

// eta is the angle of a planet tip point relative to the line of centers.
// Eliminating carrier rotation gives its ring angle delta - k*eta, modulo
// one ring pitch. The whole tip land sweeps +/- k*planetHalfAngle about it.
// The constant gear placement phases cancel for a tooth-space-centered ring.
function ringTipSection(eta is number, mesh is map) returns map
{
    const tip = rot2(v2(mesh.planetRadius, 0), eta) + v2(mesh.orbit, 0);
    const r = norm(tip);
    const phase = fsAtan2(tip[1], tip[0]) - mesh.ratio * eta;
    const reach = abs(phase - mesh.pitch * round(phase / mesh.pitch)) + mesh.halfLand;
    // Circle intersection in half-angle form avoids acos near 1. The
    // available angular half-width increases inwards along the fillet.
    const dr = r - mesh.centerRadius;
    const chordSquared = max(0, (mesh.fillet - dr) * (mesh.fillet + dr));
    const width = mesh.landHalf + 2 * fsAsin(sqrt(chordSquared / (4 * r * mesh.centerRadius)));
    return { "phase" : phase, "reach" : reach, "width" : width };
}

// On each interval phase is monotone. Bound its maximum wrapped distance
// from a tooth-space center and compare to the narrowest opening there.
function checkRingTipInterval(mesh is map, start is number, end is number)
{
    var pending = [{ "a" : start, "b" : end, "left" : ringTipSection(start, mesh),
            "right" : ringTipSection(end, mesh), "depth" : 0 }];
    while (size(pending) > 0)
    {
        const part = pending[size(pending) - 1];
        pending = resize(pending, size(pending) - 1);
        const left = part.left;
        const right = part.right;
        if (left.reach > left.width + mesh.epsilon || right.reach > right.width + mesh.epsilon)
            throw regenError("The planet tip interferes with the filleted ring tooth space during rotation.", ["ringRootFillet"]);
        const crossesTooth = round(left.phase / mesh.pitch) != round(right.phase / mesh.pitch);
        const upper = crossesTooth ? mesh.pitch / 2 + mesh.halfLand : max(left.reach, right.reach);
        if (upper <= left.width + mesh.epsilon)
            continue;
        if (part.depth >= 24)
            throw regenError("Planet-tip clearance at this ring root fillet is too close to resolve.", ["ringRootFillet"]);
        const mid = (part.a + part.b) / 2;
        const middle = ringTipSection(mid, mesh);
        pending = append(pending, { "a" : part.a, "b" : mid, "left" : left, "right" : middle, "depth" : part.depth + 1 });
        pending = append(pending, { "a" : mid, "b" : part.b, "left" : middle, "right" : right, "depth" : part.depth + 1 });
    }
}

function checkPlanetaryRingFillet(ring is map, planet is map, orbit is number)
{
    if (!(orbit > 0))
        throw regenError("Planet-tip clearance requires a positive carrier radius. Check the planetary tooth counts and shifts.");
    const ringRadius = ring.size.da / 2;
    const planetRadius = planet.size.da / 2;
    const epsilon = 1e-9 * ring.size.mn;
    if (orbit + planetRadius > ringRadius + epsilon)
        throw regenError("The planet tips extend beyond the ring root circle.", ["ringRootFillet"]);
    const joinRadius = sqrt(ring.flank.base ^ 2 + ring.flank.high ^ 2);
    if (orbit + planetRadius < joinRadius)
        return;
    const ratio = planet.spur.teeth / ring.spur.teeth;
    var filletArc;
    for (var piece in ring.spur.cell)
        if (piece.role == "ringFillet")
            filletArc = piece;
    var planetHalf;
    for (var piece in planet.spur.cell)
        if (piece.role == "tipLand")
            planetHalf = piece.span / 2;
    const mesh = { "planetRadius" : planetRadius, "orbit" : orbit, "pitch" : 2 * PI / ring.spur.teeth,
        "ratio" : ratio, "halfLand" : ratio * planetHalf, "centerRadius" : ringRadius - filletArc.radius,
        "fillet" : filletArc.radius, "landHalf" : -filletArc.landAngle, "epsilon" : epsilon / ringRadius };
    const end = fsAcos((joinRadius ^ 2 - orbit ^ 2 - planetRadius ^ 2) / (2 * orbit * planetRadius));
    // d(phase)/d(eta) = 1/2 + (planetRadius^2 - orbit^2)/(2*r^2) - ratio.
    // At most one stationary point lies on this positive half of the cycle.
    if (2 * ratio != 1)
    {
        const criticalR2 = (planetRadius ^ 2 - orbit ^ 2) / (2 * ratio - 1);
        if (criticalR2 > joinRadius ^ 2 && criticalR2 < (orbit + planetRadius) ^ 2)
        {
            const critical = fsAcos((criticalR2 - orbit ^ 2 - planetRadius ^ 2) / (2 * orbit * planetRadius));
            checkRingTipInterval(mesh, 0, critical);
            checkRingTipInterval(mesh, critical, end);
            return;
        }
    }
    checkRingTipInterval(mesh, 0, end);
}
