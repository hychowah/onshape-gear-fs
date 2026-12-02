function makeSolid(context is Context, id is Id, stations is array, circles is array, place is CoordSystem, partName is string)
{
    if (stations[0].screw is map)
        screwGearSolid(context, id, stations[0], circles);
    else if (stations[0].runout is map)
        spurRunoutSolid(context, id, stations[0], circles);
    else if (size(stations) == 1)
    {
        const st = stations[0];
        if (st.spur is map)
            commitSpurProfile(context, id + "sk", st.spur, circles, st.z, st.angle);
        else
            commitProfile(context, id + "sk", [st.pts], circles, st.z, st.angle);
        const depth = st.depth;
        if (abs(depth) < 1e-6 * millimeter)
            throw regenError("Face width must be greater than zero.");
        opExtrude(context, id + "solid", {
                "entities" : qSketchRegion(id + "sk", true),
                "direction" : depth > 0 * meter ? vector(0, 0, 1) : vector(0, 0, -1),
                "endBound" : BoundingType.BLIND,
                "endDepth" : abs(depth)
            });
        if (st.spur is map && size(evaluateQuery(context, qBodyType(qCreatedBy(id + "solid", EntityType.BODY), BodyType.SOLID))) != 1)
            throw regenError("Spur profile did not produce a single solid. Check tooth and bore dimensions.");
        opDeleteBodies(context, id + "delsk", { "entities" : qCreatedBy(id + "sk", EntityType.BODY) });
    }
    else
        extrudeTranslatedProfiles(context, id, stations);
    // opTransform preserves the identity of the solid.
    const body = qBodyType(qCreatedBy(id + "solid", EntityType.BODY), BodyType.SOLID);
    opTransform(context, id + "move", {
            "bodies" : body,
            "transform" : toWorld(place)
        });
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.NAME, "value" : partName });
    opMateConnector(context, id + "mc", {
            "coordSystem" : place,
            "owner" : body
        });
    return body;
}

function twistOf(height is number, helix is number, pitchRadius is number) returns number
{
    if (abs(helix) < 1e-8 || pitchRadius <= 0)
        return 0;
    return height * fsTan(helix) / pitchRadius;
}

function mm(value is ValueWithUnits) returns number
{
    return value / millimeter;
}
