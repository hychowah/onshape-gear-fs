const END_CHAMFER_BOUNDS = { (millimeter) : [0, 0, 500] } as LengthBoundSpec;

// In the meridian sketch, X is radius and Y is distance from Location
// along the extrusion. The diagonal crosses the nominal rim at (r, z+c)
// and the end plane at (r+c, z), with signs set by the rim and end.
function sketchEndChamfer(sk is Sketch, name is string, radius is number, z is number,
                          radialSign is number, axialSign is number, setback is number, margin is number)
{
    if (setback == 0)
        return;
    // Extend the diagonal into air at both ends to avoid coincident tool
    // faces. The common margin keeps even the extended regions disjoint.
    const extra = min(setback, margin);
    const outside = radius - radialSign * extra;
    const beyondEnd = z - axialSign * extra;
    const a = v2(radius + radialSign * (setback + extra), beyondEnd) * millimeter;
    const b = v2(outside, beyondEnd) * millimeter;
    const c = v2(outside, z + axialSign * (setback + extra)) * millimeter;
    skLineSegment(sk, name ~ "end", { "start" : a, "end" : b });
    skLineSegment(sk, name ~ "rim", { "start" : b, "end" : c });
    skLineSegment(sk, name ~ "slope", { "start" : c, "end" : a });
}

function cutGearEndChamfers(context is Context, id is Id, body is Query, place is CoordSystem,
                            zSign is number, tipRadius is number, definition is map)
{
    const nearTip = mm(definition.nearTipChamfer);
    const farTip = mm(definition.farTipChamfer);
    const bored = definition.axleHole == true;
    const nearBore = bored ? mm(definition.nearBoreChamfer) : 0;
    const farBore = bored ? mm(definition.farBoreChamfer) : 0;
    if (nearTip + farTip + nearBore + farBore == 0)
        return;
    var length = mm(definition.height);
    if (definition.toothRunout == true)
        length += mm(definition.runoutLength + definition.plainShaftLength);
    const boreRadius = bored ? mm(definition.axleDiameter) / 2 : 0;
    const tipLand = length - nearTip - farTip;
    const boreLand = length - nearBore - farBore;
    if (tipLand <= 0)
        throw regenError("The two outside chamfers must leave some unchamfered axial length.", ["nearTipChamfer", "farTipChamfer"]);
    if (boreLand <= 0)
        throw regenError("The two bore chamfers must leave some straight bore.", ["nearBoreChamfer", "farBoreChamfer"]);
    const nearWall = tipRadius - nearTip - boreRadius - nearBore;
    const farWall = tipRadius - farTip - boreRadius - farBore;
    if (nearWall <= 0 || farWall <= 0)
        throw regenError("The chamfers consume the end face. Reduce the chamfer size on that end.");

    var margin = min(min(tipLand, boreLand), min(nearWall, farWall)) / 4;
    if (bored)
        margin = min(margin, boreRadius / 2);
    const axis = line(place.origin, zSign * place.zAxis);
    const skId = id + "section";
    const sk = newSketchOnPlane(context, skId, { "sketchPlane" :
            plane(place.origin, cross(place.xAxis, axis.direction), place.xAxis) });
    sketchEndChamfer(sk, "nearTip", tipRadius, 0, -1, 1, nearTip, margin);
    sketchEndChamfer(sk, "farTip", tipRadius, length, -1, -1, farTip, margin);
    sketchEndChamfer(sk, "nearBore", boreRadius, 0, 1, 1, nearBore, margin);
    sketchEndChamfer(sk, "farBore", boreRadius, length, 1, -1, farBore, margin);
    skSolve(sk);
    opRevolve(context, id + "tools", { "entities" : qSketchRegion(skId, true),
            "axis" : axis, "angleForward" : 360 * degree });
    opBoolean(context, id + "cut", { "targets" : body, "tools" : qCreatedBy(id + "tools", EntityType.BODY),
            "operationType" : BooleanOperationType.SUBTRACTION });
    opDeleteBodies(context, id + "delSection", { "entities" : qCreatedBy(skId, EntityType.BODY) });
    if (size(evaluateQuery(context, body)) != 1)
        throw regenError("The end chamfers must leave a single gear solid.");
}
