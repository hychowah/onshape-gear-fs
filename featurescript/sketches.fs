function helicalStations(pts is array, height is number, twist is number, doubleHelix is boolean, zSign is number, teeth is number) returns array
{
    if (abs(twist) < 1e-5)
        return [{ "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : zSign * height * millimeter }];
    return [{ "pts" : pts, "screw" : { "height" : height, "twist" : twist, "doubleHelix" : doubleHelix, "zSign" : zSign, "teeth" : teeth } }];
}

function translatedStations(pts is array, height is number, shift is number, zSign is number) returns array
{
    if (abs(shift) < 1e-6)
        return [{ "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : zSign * height * millimeter }];
    var moved = [];
    for (var p in pts)
        moved = append(moved, p + v2(0, shift));
    return [
        { "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : 0 * millimeter },
        { "pts" : moved, "z" : zSign * height * millimeter, "angle" : 0, "depth" : 0 * millimeter }
    ];
}

function extrudeTranslatedProfiles(context is Context, id is Id, stations is array)
{
    var bodies = [];
    for (var i = 0; i < size(stations) - 1; i += 1)
    {
        const st = stations[i];
        const next = stations[i + 1];
        const delta = rot2(next.pts[0] - st.pts[0], st.angle);
        const travel = vector(delta[0], delta[1], (next.z - st.z) / millimeter);
        const skId = id + ("sk" ~ i);
        commitProfile(context, skId, [st.pts], [], st.z, st.angle);
        const solidId = i == 0 ? id + "solid" : id + ("piece" ~ i);
        opExtrude(context, solidId, {
                "entities" : qSketchRegion(skId, true),
                "direction" : normalize(travel), "endBound" : BoundingType.BLIND,
                "endDepth" : norm(travel) * millimeter
            });
        bodies = append(bodies, qCreatedBy(solidId, EntityType.BODY));
        opDeleteBodies(context, id + ("del" ~ i), { "entities" : qCreatedBy(skId, EntityType.BODY) });
    }
    if (size(bodies) > 1)
        opBoolean(context, id + "join", { "tools" : qUnion(bodies), "operationType" : BooleanOperationType.UNION });
}

function drawLoop(sk is Sketch, prefix is string, pts is array)
{
    var count = 0;
    for (var i = 0; i < size(pts) - 1; i += 1)
    {
        const a = pts[i] * millimeter;
        const b = pts[i + 1] * millimeter;
        if (squaredNorm(b - a) < 1e-8 * millimeter * millimeter)
            continue;
        skLineSegment(sk, prefix ~ count, { "start" : a, "end" : b });
        count += 1;
    }
}

function commitProfile(context is Context, id is Id, loops is array, circles is array, z is ValueWithUnits, angle is number)
{
    const xDir = vector(fsCos(angle), fsSin(angle), 0);
    const sk = newSketchOnPlane(context, id, {
            "sketchPlane" : plane(vector(0 * meter, 0 * meter, z), vector(0, 0, 1), xDir)
        });
    for (var li = 0; li < size(loops); li += 1)
        drawLoop(sk, "l" ~ li ~ "e", loops[li]);
    for (var ci = 0; ci < size(circles); ci += 1)
        skCircle(sk, "c" ~ ci, {
                "center" : circles[ci].center * millimeter,
                "radius" : circles[ci].radius * millimeter
            });
    skSolve(sk);
}

predicate gearPlacementParameters(definition is map)
{
    annotation { "Name" : "Location", "Filter" : BodyType.MATE_CONNECTOR, "MaxNumberOfPicks" : 1 }
    definition.location is Query;
    annotation { "Name" : "Offset distance", "Description" : "Move the entire gear or set along the Location Z axis, or world Z if Location is empty. Use a negative distance to move the other way." }
    isLength(definition.offsetDistance, ZERO_DEFAULT_LENGTH_BOUNDS);
}

function placeOf(context is Context, definition is map) returns CoordSystem
{
    const base = isQueryEmpty(context, definition.location) ? WORLD_COORD_SYSTEM
            : evMateConnector(context, { "mateConnector" : definition.location });
    if (definition.offsetDistance == undefined || definition.offsetDistance == 0 * meter)
        return base;
    return coordSystem(base.origin + base.zAxis * definition.offsetDistance, base.xAxis, base.zAxis);
}
