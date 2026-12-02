// One tooth space centered on the sketch X axis. The two flanks belong to
// neighboring teeth. The three closing lines lie outside the shaft blank.
function spurRunoutSpace(context is Context, id is Id, p is map, radial is Vector) returns Query
{
    const sk = newSketchOnPlane(context, id, {
            "sketchPlane" : plane(vector(0, 0, 0) * meter, vector(0, 0, 1), radial) });
    const halfPitch = PI / p.teeth;
    const cell = involuteSmoothCurves(p);
    var rotation = halfPitch;
    for (var i = 0; i < size(cell); i += 1)
    {
        const curve = cell[i];
        if (curve.kind == "arc" && curve.arc.role == "tipLand")
        {
            // Replace the tip land with a closure across
            // its two tip corners, then draw the neighboring tooth's flank.
            const corner = rot2(v2(curve.arc.radius, 0), halfPitch + curve.arc.start) * millimeter;
            const roof = (curve.arc.radius + p.size.mn) * millimeter;
            skLineSegment(sk, "upper", { "start" : corner, "end" : vector(roof, corner[1]) });
            skLineSegment(sk, "roof", { "start" : vector(roof, corner[1]), "end" : vector(roof, -corner[1]) });
            skLineSegment(sk, "lower", { "start" : vector(roof, -corner[1]), "end" : vector(corner[0], -corner[1]) });
            rotation = -halfPitch;
        }
        else
            sketchSpurCurve(sk, "c" ~ i, curve, rotation);
    }
    skSolve(sk);
    return qSketchRegion(id, true);
}

// Find the radial translation that clears the outside cylinder, including
// the edges of the root land. Measuring from the opposite translated origin
// is equivalent to translating the entire face. Its sector is within ±pi/N.
function spurRunoutTravel(context is Context, space is Query, radial is Vector, p is map) returns ValueWithUnits
{
    const tip = p.size.da / 2 * millimeter;
    var travel = (p.size.da - p.size.df) / 2 * millimeter;
    const minSlope = fsCos(PI / p.teeth);
    for (var i = 0; i < 32; i += 1)
    {
        const nearest = evDistance(context, { "side0" : -radial * travel, "side1" : space });
        const remaining = tip - nearest.distance;
        if (remaining <= 1e-7 * millimeter)
            return travel + max(0 * millimeter, remaining) / minSlope;
        // Translating by the shortfall cannot move any point past the tip
        // circle by more than that shortfall; converge from inside.
        travel += remaining;
    }
    throw regenError("Could not resolve the end of the tooth runout.", ["runoutLength"]);
}

// Form-relief model: keep the transverse cutter fixed in orientation.
// Its radial withdrawal is quadratic in axial distance and starts tangent
// to the straight teeth. The shaft blank keeps its identity and through-bore.
function spurRunoutSolid(context is Context, id is Id, st is map, circles is array)
{
    const p = st.spur;
    const zSign = st.depth > 0 * meter ? 1 : -1;
    const zDir = vector(0, 0, zSign);
    const halfPitch = PI / p.teeth;
    const radial = vector(fsCos(halfPitch), fsSin(halfPitch), 0);
    const space = spurRunoutSpace(context, id + "space", p, radial);
    const travel = spurRunoutTravel(context, space, radial, p);
    const width = abs(st.depth);
    const length = st.runout.length;
    // Start inside the tool section for shifted gears as well.
    const pathRadius = (p.size.df + p.size.da) / 4 * millimeter;
    const pathId = id + "path";
    const path = newSketchOnPlane(context, pathId, {
            "sketchPlane" : plane(vector(0, 0, 0) * meter, cross(radial, zDir), radial) });
    skLineSegment(path, "fullDepth", { "start" : vector(pathRadius, 0 * meter),
            "end" : vector(pathRadius, width) });
    // Continue the same parabola outside the blank so the cut has no end
    // cap coincident with the shaft end when plain shaft length is zero.
    const overrun = 1.05;
    skBezier(path, "withdraw", { "points" : [vector(pathRadius, width),
            vector(pathRadius, width + length * overrun / 2),
            vector(pathRadius + travel * overrun ^ 2, width + length * overrun)] });
    skSolve(path);
    opSweep(context, id + "cutter", { "profiles" : space, "path" : qCreatedBy(pathId, EntityType.EDGE),
            "keepProfileOrientation" : true });
    opDeleteBodies(context, id + "delToolSketches", { "entities" : qUnion([
            qCreatedBy(id + "space", EntityType.BODY), qCreatedBy(pathId, EntityType.BODY)]) });

    var transforms = [];
    var names = [];
    const axis = line(vector(0, 0, 0) * meter, vector(0, 0, 1));
    for (var k = 1; k < p.teeth; k += 1)
    {
        transforms = append(transforms, rotationAround(axis, 2 * halfPitch * k * radian));
        names = append(names, "t" ~ k);
    }
    const cutter = qCreatedBy(id + "cutter", EntityType.BODY);
    opPattern(context, id + "spaces", { "entities" : cutter, "transforms" : transforms, "instanceNames" : names });
    commitProfile(context, id + "sk", [], append(circles, { "center" : v2(0, 0), "radius" : p.size.da / 2 }), 0 * meter, 0);
    opExtrude(context, id + "solid", { "entities" : qSketchRegion(id + "sk", true), "direction" : zDir,
            "endBound" : BoundingType.BLIND, "endDepth" : width + length + st.runout.shaft });
    opDeleteBodies(context, id + "delsk", { "entities" : qCreatedBy(id + "sk", EntityType.BODY) });
    const body = qBodyType(qCreatedBy(id + "solid", EntityType.BODY), BodyType.SOLID);
    opBoolean(context, id + "cutSpaces", { "targets" : body, "operationType" : BooleanOperationType.SUBTRACTION,
            "tools" : qUnion([cutter, qCreatedBy(id + "spaces", EntityType.BODY)]) });
    if (size(evaluateQuery(context, body)) != 1)
        throw regenError("Spur tooth runout did not produce one solid.");
}
