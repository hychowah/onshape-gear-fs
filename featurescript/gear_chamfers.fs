const END_CHAMFER_BOUNDS = { (millimeter) : [0, 0, 500] } as LengthBoundSpec;

predicate ringChamferParameters(definition is map)
{
    annotation { "Name" : "Ring end chamfers", "Default" : false, "Description" : "Independent 45-degree chamfers on the outside rim and inward-facing tooth tips. A zero size leaves the edge sharp." }
    definition.ringEndChamfers is boolean;
    if (definition.ringEndChamfers)
    {
        annotation { "Name" : "Location end outside rim chamfer" }
        isLength(definition.nearRingOutside, END_CHAMFER_BOUNDS);
        annotation { "Name" : "Far end outside rim chamfer" }
        isLength(definition.farRingOutside, END_CHAMFER_BOUNDS);
        annotation { "Name" : "Location end internal tooth-tip chamfer" }
        isLength(definition.nearRingTip, END_CHAMFER_BOUNDS);
        annotation { "Name" : "Far end internal tooth-tip chamfer" }
        isLength(definition.farRingTip, END_CHAMFER_BOUNDS);
    }
}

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
    var length = mm(definition.height);
    if (definition.toothRunout == true)
        length += mm(definition.runoutLength + definition.plainShaftLength);
    const boreRadius = bored ? mm(definition.axleDiameter) / 2 : 0;
    cutGearRims(context, id, body, place, zSign, length,
        { "radius" : tipRadius, "near" : nearTip, "far" : farTip, "fields" : ["nearTipChamfer", "farTipChamfer"] },
        { "radius" : boreRadius, "near" : nearBore, "far" : farBore, "fields" : ["nearBoreChamfer", "farBoreChamfer"] });
}

function cutRingEndChamfers(context is Context, id is Id, body is Query, place is CoordSystem,
                            zSign is number, outerRadius is number, toothTipRadius is number, definition is map)
{
    if (definition.ringEndChamfers != true)
        return;
    cutGearRims(context, id, body, place, zSign, mm(definition.height),
        { "radius" : outerRadius, "near" : mm(definition.nearRingOutside), "far" : mm(definition.farRingOutside),
          "fields" : ["nearRingOutside", "farRingOutside"] },
        { "radius" : toothTipRadius, "near" : mm(definition.nearRingTip), "far" : mm(definition.farRingTip),
          "fields" : ["nearRingTip", "farRingTip"] });
}

function cutGearRims(context is Context, id is Id, body is Query, place is CoordSystem,
                     zSign is number, length is number, outer is map, inner is map)
{
    if (outer.near + outer.far + inner.near + inner.far == 0)
        return;
    const outerLand = length - outer.near - outer.far;
    const innerLand = length - inner.near - inner.far;
    if (outerLand <= 0)
        throw regenError("The two outside chamfers must leave some unchamfered axial length.", outer.fields);
    if (innerLand <= 0)
        throw regenError("The two inside chamfers must leave some unchamfered axial length.", inner.fields);
    const nearWall = outer.radius - outer.near - inner.radius - inner.near;
    const farWall = outer.radius - outer.far - inner.radius - inner.far;
    if (nearWall <= 0 || farWall <= 0)
        throw regenError("The chamfers consume the end face. Reduce the chamfer size on that end.");

    var margin = min(min(outerLand, innerLand), min(nearWall, farWall)) / 4;
    if (inner.radius > 0)
        margin = min(margin, inner.radius / 2);
    const axis = line(place.origin, zSign * place.zAxis);
    const skId = id + "section";
    const sk = newSketchOnPlane(context, skId, { "sketchPlane" :
            plane(place.origin, cross(place.xAxis, axis.direction), place.xAxis) });
    sketchEndChamfer(sk, "nearTip", outer.radius, 0, -1, 1, outer.near, margin);
    sketchEndChamfer(sk, "farTip", outer.radius, length, -1, -1, outer.far, margin);
    sketchEndChamfer(sk, "nearBore", inner.radius, 0, 1, 1, inner.near, margin);
    sketchEndChamfer(sk, "farBore", inner.radius, length, 1, -1, inner.far, margin);
    skSolve(sk);
    opRevolve(context, id + "tools", { "entities" : qSketchRegion(skId, true),
            "axis" : axis, "angleForward" : 360 * degree });
    opBoolean(context, id + "cut", { "targets" : body, "tools" : qCreatedBy(id + "tools", EntityType.BODY),
            "operationType" : BooleanOperationType.SUBTRACTION });
    opDeleteBodies(context, id + "delSection", { "entities" : qCreatedBy(skId, EntityType.BODY) });
    if (size(evaluateQuery(context, body)) != 1)
        throw regenError("The end chamfers must leave a single gear solid.");
}
