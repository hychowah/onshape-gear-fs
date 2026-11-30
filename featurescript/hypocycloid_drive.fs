function buildHypocycloid(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const pinR = mm(definition.pinRadius);
    const roller = mm(definition.rollerDiameter);
    const ecc = mm(definition.eccentricity);
    const teeth = definition.camTeeth;
    const cam = hypocycloidCam(pinR, roller, ecc, teeth, definition.segments, definition.pressureLimit / degree, mm(definition.limitOffset));
    const holeR = mm(definition.holeDiameter) / 2;
    var circles = holeR > 0 ? [{ "center" : v2(-ecc, 0), "radius" : holeR }] : [];
    const depth = zSign * definition.diskHeight;
    makeSolid(context, id + "disk0", [{ "pts" : cam, "z" : 0 * millimeter, "angle" : 0, "depth" : depth }], circles, place, "Cycloid disk");

    if (definition.secondDisk)
    {
        // FCGear post-multiplies the matrix, so the point sees translate +e, optional half-lobe, translate -e, then 180 degrees.
        var q = [];
        var hole = v2(-ecc, 0);
        for (var p in cam)
        {
            var v = v2(p[0] + ecc, p[1]);
            if (teeth % 2 == 0)
                v = rot2(v, PI / teeth);
            v = v2(v[0] - ecc, v[1]);
            q = append(q, rot2(v, PI));
        }
        var hv = v2(hole[0] + ecc, hole[1]);
        if (teeth % 2 == 0)
            hv = rot2(hv, PI / teeth);
        hv = rot2(v2(hv[0] - ecc, hv[1]), PI);
        var secondCircles = holeR > 0 ? [{ "center" : hv, "radius" : holeR }] : [];
        makeSolid(context, id + "disk1", [{ "pts" : q, "z" : 0 * millimeter, "angle" : 0, "depth" : -depth }], secondCircles, place, "Cycloid disk 2");
    }

    if (definition.showPins)
    {
        const nPins = teeth + 1;
        const z0 = -mm(definition.pinHeight) / 2;
        const pinSk = newSketchOnPlane(context, id + "pinsk", {
                "sketchPlane" : plane(vector(0, 0, z0) * millimeter, vector(0, 0, 1))
            });
        for (var i = 0; i < nPins; i += 1)
        {
            const a = 2 * PI / nPins * i;
            skCircle(pinSk, "p" ~ i, {
                    "center" : v2(pinR * fsCos(a), pinR * fsSin(a)) * millimeter,
                    "radius" : roller / 2 * millimeter
                });
        }
        skSolve(pinSk);
        opExtrude(context, id + "pins", {
                "entities" : qSketchRegion(id + "pinsk", false),
                "direction" : vector(0, 0, 1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : definition.pinHeight
            });
        opDeleteBodies(context, id + "delpin", { "entities" : qCreatedBy(id + "pinsk", EntityType.BODY) });
        const pins = qCreatedBy(id + "pins", EntityType.BODY);
        opTransform(context, id + "pinmove", {
                "bodies" : pins,
                "transform" : toWorld(place)
            });
        setProperty(context, {
                "entities" : pins,
                "propertyType" : PropertyType.NAME,
                "value" : "Cycloid pins"
            });
    }
    setVariable(context, prefix ~ "PinCircleDiameter", pinR * 2 * millimeter);
    setVariable(context, prefix ~ "Reduction", teeth + 1);
}
