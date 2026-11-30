function buildCrown(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const module = mm(definition.module);
    const teeth = definition.numTeeth;
    const mate = definition.otherTeeth;
    const alphaW = definition.pressureAngle / radian;
    const inner = module * teeth / 2;
    const outer = inner + mm(definition.height);
    const thickness = mm(definition.thickness);
    const sk = newSketchOnPlane(context, id + "blanksk", { "sketchPlane" : plane(vector(0, 0, 0) * meter, vector(0, 0, 1)) });
    skCircle(sk, "outer", { "center" : vector(0, 0) * millimeter, "radius" : outer * millimeter });
    skCircle(sk, "inner", { "center" : vector(0, 0) * millimeter, "radius" : inner * millimeter });
    skSolve(sk);
    opExtrude(context, id + "blank", {
            "entities" : qSketchRegion(id + "blanksk", true),
            "direction" : zSign > 0 ? vector(0, 0, -1) : vector(0, 0, 1),
            "endBound" : BoundingType.BLIND,
            "endDepth" : thickness * millimeter
        });
    opDeleteBodies(context, id + "delblank", { "entities" : qCreatedBy(id + "blanksk", EntityType.BODY) });

    var r0 = inner - mm(definition.height) * 0.1;
    if (r0 < inner * 0.25)
        r0 = inner * 0.25;
    const r1 = outer + mm(definition.height) * 0.3;
    const n = definition.cutterStations;
    var faces = [];
    for (var i = 0; i < n; i += 1)
    {
        const radius = r0 + (r1 - r0) * i / (n - 1);
        const rEw = module * mate / 2;
        const rE = radius / r0 * rEw;
        const alpha = fsAcos(max(-1, min(1, r0 / radius * fsCos(alphaW))));
        const phi = PI / mate / 2 + (alpha - alphaW) + (fsTan(alphaW) - fsTan(alpha));
        const xC = rE * fsSin(phi);
        const dy = -rE * fsCos(phi) + rEw;
        const y0 = module * 0.5;
        const y1 = module + y0;
        const y2 = module;
        const x1 = fsTan(alpha) * (y1 - dy) + xC;
        const x2 = xC - fsTan(alpha) * (y2 + dy);
        const yy = radius * fsCos(phi);
        const quad = [v2(-x1, y0), v2(-x2, y0 - y1 - y2), v2(x2, y0 - y1 - y2), v2(x1, y0), v2(-x1, y0)];
        const sid = id + ("csk" ~ i);
        const cutterSk = newSketchOnPlane(context, sid, {
                "sketchPlane" : plane(vector(0, yy, 0) * millimeter, vector(0, -1, 0), vector(1, 0, 0))
            });
        drawLoop(cutterSk, "q", quad);
        skSolve(cutterSk);
        faces = append(faces, qSketchRegion(sid, true));
    }
    opLoft(context, id + "cutter", { "profileSubqueries" : faces });
    for (var i = 0; i < n; i += 1)
        opDeleteBodies(context, id + ("cdel" ~ i), { "entities" : qCreatedBy(id + ("csk" ~ i), EntityType.BODY) });

    var transforms = [];
    var names = [];
    for (var k = 1; k < teeth; k += 1)
    {
        transforms = append(transforms, rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), k * 2 * PI / teeth * radian));
        names = append(names, "t" ~ k);
    }
    opPattern(context, id + "cpat", {
            "entities" : qCreatedBy(id + "cutter", EntityType.BODY),
            "transforms" : transforms,
            "instanceNames" : names
        });
    opBoolean(context, id + "cut", {
            "tools" : qUnion([qCreatedBy(id + "cutter", EntityType.BODY), qCreatedBy(id + "cpat", EntityType.BODY)]),
            "targets" : qCreatedBy(id + "blank", EntityType.BODY),
            "operationType" : BooleanOperationType.SUBTRACTION
        });
    // Subtraction keeps the blank's identity, so the gear is still the blank body.
    const bodyQ = qCreatedBy(id + "blank", EntityType.BODY);
    if (definition.axleHole)
    {
        const local = coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1));
        cutAxle(context, id + "bore", bodyQ, local, mm(definition.axleDiameter) / 2, thickness + 2);
    }
    opTransform(context, id + "move", { "bodies" : bodyQ, "transform" : toWorld(place) });
    setProperty(context, { "entities" : bodyQ, "propertyType" : PropertyType.NAME, "value" : "Crown gear" });
    opMateConnector(context, id + "mc", {
            "coordSystem" : place,
            "owner" : bodyQ
        });
    setVariable(context, prefix ~ "PitchDiameter", inner * 2 * millimeter);
}
