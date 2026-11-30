// OpenSCAD schnecke: Archimedean flanks in the transverse plane.
// Reference equations: Dr Jörg Janssen, Getriebe.scad v2.3 (2018-10-29).
// Module and diameter determine sin(lead angle), not tan(lead angle).
function wormLeadAngle(module is number, starts is number, diameter is number) returns number
{
    if (diameter <= module * starts)
        throw regenError("Worm pitch diameter must be greater than module times starts.");
    return fsAsin(module * starts / diameter);
}

function wormProfile(module is number, starts is number, diameter is number, alpha is number, clearance is number, head is number, standard is boolean) returns map
{
    const leadAngle = wormLeadAngle(module, starts, diameter);
    const root = diameter / 2 - (1 + clearance) * module;
    const tip = standard ? diameter / 2 + (1 + head) * module : root + (2 + head) * module;
    if (root <= 0.05)
        throw regenError("Worm root radius is not positive. Increase the pitch diameter or reduce the module.");
    const halfPitch = PI / starts;
    var flank = halfPitch * fsTan(alpha) * (2 + head) / 2;
    var fallStart = halfPitch;
    var phase = -(halfPitch + flank) / 2;
    if (standard)
    {
        // Straight axial flanks, normal pressure angle, and half-pitch thread
        // thickness at the reference cylinder. Keep unequal tip/root heights.
        const slope = 2 * fsTan(alpha) / (module * starts);
        flank = slope * (tip - root);
        phase = -halfPitch / 2 - slope * (diameter / 2 - root);
        fallStart = -2 * phase - flank;
    }
    if (flank <= 0 || fallStart <= flank + 1e-10 || fallStart + flank >= 2 * halfPitch - 1e-10)
        throw regenError("Pressure angle or addendum is too large for this worm profile.");
    // Center a tooth on +X, as for the other gears in this studio.
    return { "root" : root, "tip" : tip, "halfPitch" : halfPitch,
        "flank" : flank, "fallStart" : fallStart, "phase" : phase,
        "leadAngle" : leadAngle, "lead" : PI * diameter * fsTan(leadAngle) };
}

// The Hermite control grids below are assembled as cubic Bezier spans.
// Remove each redundant shared endpoint before sending them to the kernel:
// matching derivatives make it an interval-weighted average of its neighbors. Double
// interior knots then express C1 continuity directly, without C0 seams.
function wormSplineKnots(spans is number) returns array
{
    var knots = [0, 0, 0, 0];
    for (var i = 1; i < spans; i += 1)
        for (var j = 0; j < 2; j += 1)
            knots = append(knots, i / spans);
    for (var j = 0; j < 4; j += 1)
        knots = append(knots, 1);
    return knots;
}

function compactHermiteControls(controls is array) returns array
{
    var out = [];
    for (var i = 0; i < size(controls); i += 1)
        if (i == 0 || i == size(controls) - 1 || i % 3 != 0)
            out = append(out, controls[i]);
    return out;
}

function compactHermiteGrid(grid is array, compactU is boolean) returns array
{
    var out = [];
    for (var i = 0; i < size(grid); i += 1)
        if (!compactU || i == 0 || i == size(grid) - 1 || i % 3 != 0)
            out = append(out, compactHermiteControls(grid[i]));
    return out;
}

// C(u) = r(u) * [cos(theta(u)), sin(theta(u))], with linear r and theta.
// The same equation describes the two Archimedean flanks and the two arcs.
function wormSectionControls(r0 is number, r1 is number, theta0 is number, span is number, steps is number) returns array
{
    var out = [];
    const dr = r1 - r0;
    for (var i = 0; i < steps; i += 1)
    {
        const u0 = i / steps;
        const u1 = (i + 1) / steps;
        const a0 = theta0 + span * u0;
        const a1 = theta0 + span * u1;
        const ra = r0 + dr * u0;
        const rb = r0 + dr * u1;
        const p0 = v2(ra * fsCos(a0), ra * fsSin(a0));
        const p1 = v2(rb * fsCos(a1), rb * fsSin(a1));
        const d0 = v2(dr * fsCos(a0) - ra * span * fsSin(a0), dr * fsSin(a0) + ra * span * fsCos(a0));
        const d1 = v2(dr * fsCos(a1) - rb * span * fsSin(a1), dr * fsSin(a1) + rb * span * fsCos(a1));
        if (i == 0)
            out = append(out, p0);
        out = append(out, p0 + d0 / (3 * steps));
        out = append(out, p1 - d1 / (3 * steps));
        out = append(out, p1);
    }
    return out;
}

// Rotation and Z controls share the same parameter. Tensor multiplying these
// by the section controls produces S(u,v) = [R(omega*v) C(u), height*v].
// No sketches, cross-section lofts, or pitch-by-pitch Boolean unions.
function wormSurfaceSolid(context is Context, id is Id, profile is map, starts is number, height is number, hand is number) returns Query
{
    const twist = hand * 2 * PI * height / profile.lead;
    // Cubic Hermite error <= maximum fourth derivative / (384*n^4).
    // Budget 0.00025 mm to each parameter, below 0.001 mm combined error.
    const budget = 0.00025;
    const vSteps = max(1, ceil(abs(twist) * (profile.tip / (384 * budget)) ^ 0.25));
    if (vSteps > 1000)
        throw regenError("Worm has too many turns. Reduce its length or increase module or starts.");
    const rotation = wormSectionControls(1, 1, 0, twist, vSteps);
    var sheets = [];
    const angles = [0, profile.flank, profile.fallStart, profile.fallStart + profile.flank, 2 * profile.halfPitch];
    const radii = [profile.root, profile.tip, profile.tip, profile.root, profile.root];
    for (var k = 0; k < starts; k += 1)
    {
        for (var section = 0; section < 4; section += 1)
        {
            const span = angles[section + 1] - angles[section];
            const dr = radii[section + 1] - radii[section];
            const bound = profile.tip * span ^ 4 + 4 * abs(dr) * span ^ 3;
            const uSteps = max(1, ceil((bound / (384 * budget)) ^ 0.25));
            const curve = wormSectionControls(radii[section], radii[section + 1], profile.phase + 2 * profile.halfPitch * k + angles[section], span, uSteps);
            var grid = [];
            for (var c in curve)
            {
                var row = [];
                for (var j = 0; j < size(rotation); j += 1)
                {
                    const r = rotation[j];
                    row = append(row, vector(c[0] * r[0] - c[1] * r[1], c[0] * r[1] + c[1] * r[0], height * j / (3 * vSteps)) * millimeter);
                }
                grid = append(grid, row);
            }
            const sid = id + ("side" ~ k ~ "s" ~ section);
            opCreateBSplineSurface(context, sid, {
                    "bSplineSurface" : bSplineSurface({
                            "uDegree" : 3, "vDegree" : 3,
                            "isUPeriodic" : false, "isVPeriodic" : false,
                            "controlPoints" : controlPointMatrix(compactHermiteGrid(grid, true)),
                            "uKnots" : knotArray(wormSplineKnots(uSteps)),
                            "vKnots" : knotArray(wormSplineKnots(vSteps))
                        })
                });
            sheets = append(sheets, qCreatedBy(sid, EntityType.BODY));
        }
    }
    const sideBodies = qUnion(sheets);
    // These patches already share their entire boundary curves. Sew those
    // edges instead of asking opEnclose to intersect the many-turn surfaces.
    // UNION retains a tool body's identity; qCreatedBy on the Boolean itself
    // is not a reliable query for the surviving body.
    opBoolean(context, id + "sewSides", {
            "tools" : sideBodies,
            "operationType" : BooleanOperationType.UNION,
            "makeSolid" : false
        });
    if (size(evaluateQuery(context, qBodyType(sideBodies, BodyType.SHEET))) != 1)
        throw regenError("Worm side surfaces could not be joined into one shell.");
    const edges = qEdgeTopologyFilter(qOwnedByBody(sideBodies, EntityType.EDGE), EdgeTopology.ONE_SIDED);
    var rims = [];
    for (var end = 0; end < 2; end += 1)
    {
        const rim = qCoincidesWithPlane(edges, plane(vector(0, 0, end * height) * millimeter, vector(0, 0, 1)));
        if (isQueryEmpty(context, rim))
            throw regenError("Worm shell is missing an end boundary.");
        rims = append(rims, rim);
    }
    if (!isQueryEmpty(context, qSubtraction(edges, qUnion(rims))))
        throw regenError("Worm side surfaces contain an unjoined seam.");
    for (var end = 0; end < 2; end += 1)
    {
        const cid = id + ("cap" ~ end);
        opFillSurface(context, cid, {
                "edgesG0" : rims[end],
                "edgesG1" : qNothing(), "edgesG2" : qNothing(), "guideVertices" : qNothing()
            });
        sheets = append(sheets, qCreatedBy(cid, EntityType.BODY));
    }
    const joinedBodies = qUnion(sheets);
    opBoolean(context, id + "solid", {
            "tools" : joinedBodies,
            "operationType" : BooleanOperationType.UNION,
            "makeSolid" : true
        });
    const solid = qBodyType(joinedBodies, BodyType.SOLID);
    if (size(evaluateQuery(context, solid)) != 1 || !isQueryEmpty(context, qBodyType(joinedBodies, BodyType.SHEET)))
        throw regenError("Worm surfaces could not be closed into a single solid.");
    return solid;
}

function buildWorm(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string, height is number, diameter is number)
{
    const module = mm(definition.module);
    const starts = definition.wormStarts;
    const profile = wormProfile(module, starts, diameter, definition.pressureAngle / radian, definition.clearance, definition.head, definition.standardWorm == true);
    if (definition.axleHole && mm(definition.axleDiameter) / 2 >= profile.root)
        throw regenError("Axle hole does not fit inside the worm root.");
    const hand = definition.reversePitch ? -1 : 1;
    const body = wormSurfaceSolid(context, id + "core", profile, starts, height, hand);
    if (definition.axleHole)
    {
        const local = coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1));
        cutAxle(context, id + "bore", body, local, mm(definition.axleDiameter) / 2, height);
    }
    var xf = toWorld(place);
    if (zSign < 0)
        xf = xf * scaleNonuniformly(1, 1, -1, coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1)));
    opTransform(context, id + "move", { "bodies" : body, "transform" : xf });
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.NAME, "value" : "Worm" });
    opMateConnector(context, id + "mc", { "coordSystem" : place, "owner" : body });
    setVariable(context, prefix ~ "LeadAngle", profile.leadAngle * radian);
    setVariable(context, prefix ~ "PitchDiameter", diameter * millimeter);
}
