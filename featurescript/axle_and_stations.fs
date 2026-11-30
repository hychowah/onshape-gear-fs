function cutAxle(context is Context, id is Id, body is Query, place is CoordSystem, radiusMm is number, halfLen is number)
{
    const sk = newSketchOnPlane(context, id + "sk", {
            "sketchPlane" : plane(vector(0, 0, -(halfLen + 2)) * millimeter, vector(0, 0, 1))
        });
    skCircle(sk, "bore", { "center" : vector(0, 0) * millimeter, "radius" : radiusMm * millimeter });
    skSolve(sk);
    opExtrude(context, id + "ext", {
            "entities" : qSketchRegion(id + "sk", true),
            "direction" : vector(0, 0, 1),
            "endBound" : BoundingType.BLIND,
            "endDepth" : (2 * halfLen + 4) * millimeter
        });
    opDeleteBodies(context, id + "delsk", { "entities" : qCreatedBy(id + "sk", EntityType.BODY) });
    opTransform(context, id + "move", {
            "bodies" : qCreatedBy(id + "ext", EntityType.BODY),
            "transform" : toWorld(place)
        });
    opBoolean(context, id + "cut", {
            "tools" : qCreatedBy(id + "ext", EntityType.BODY),
            "targets" : body,
            "operationType" : BooleanOperationType.SUBTRACTION
        });
}
