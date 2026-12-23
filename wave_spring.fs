FeatureScript 3095;
import(path : "onshape/std/common.fs", version : "3095.0");

// Bearing wave spring. GPL-3.0-or-later.
const SPRING_ID_BOUNDS = { (millimeter) : [0.1, 20, 1000] } as LengthBoundSpec;
const SPRING_OD_BOUNDS = { (millimeter) : [0.1, 26, 1000] } as LengthBoundSpec;
const SPRING_HEIGHT_BOUNDS = { (millimeter) : [0.01, 0.9, 1000] } as LengthBoundSpec;
const SPRING_THICKNESS_BOUNDS = { (millimeter) : [0.01, 0.3, 20] } as LengthBoundSpec;

// Uniform periodic cubic interpolation. At a knot the weights are (1, 4, 1)/6,
// so each harmonic needs its own correction to hit the specified extrema.
function springMidSurface(inner is ValueWithUnits, outer is ValueWithUnits, height is ValueWithUnits, t is ValueWithUnits) returns BSplineSurface
{
    const count = 96;
    const step = 360 * degree / count;
    const radialScale = 3 / (2 + cos(step));
    // At the extrema the two normal offsets add one strip thickness to the full height.
    const amplitude = (height - t) / 2 * 3 / (2 + cos(3 * step));
    var rows = [];
    for (var i = 0; i < count; i += 1)
    {
        const angle = i * step;
        const radial = radialScale * vector(cos(angle), sin(angle), 0);
        const rise = vector(0, 0, 1) * (height / 2 - amplitude * cos(3 * angle));
        // Leave stock on both edges for trimming after normal offset.
        rows = append(rows, [rise + radial * (inner - 0.2 * t), rise + radial * (outer + 0.2 * t)]);
    }
    return bSplineSurface({
            "uDegree" : 3, "vDegree" : 1, "isUPeriodic" : true, "isVPeriodic" : false,
            "controlPoints" : controlPointMatrix(rows)
        });
}

annotation { "Feature Type Name" : "Bearing wave spring" }
export const bearingWaveSpring = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Location", "Filter" : BodyType.MATE_CONNECTOR, "MaxNumberOfPicks" : 1,
                     "Description" : "Center of the seating plane. The spring extends along positive Z. Leave empty for the origin." }
        definition.location is Query;
        annotation { "Name" : "Inside diameter (ID)" }
        isLength(definition.innerDiameter, SPRING_ID_BOUNDS);
        annotation { "Name" : "Outside diameter (OD)" }
        isLength(definition.outerDiameter, SPRING_OD_BOUNDS);
        annotation { "Name" : "Free height", "Description" : "Overall uncompressed height from the seating plane to the highest crest." }
        isLength(definition.freeHeight, SPRING_HEIGHT_BOUNDS);
        annotation { "Name" : "Thickness", "Description" : "Strip thickness measured normal to the curved surface." }
        isLength(definition.thickness, SPRING_THICKNESS_BOUNDS);
    }
    {
        const inner = definition.innerDiameter / 2;
        const outer = definition.outerDiameter / 2;
        const height = definition.freeHeight;
        const t = definition.thickness;
        if (outer <= inner)
            throw regenError("Outside diameter must exceed inside diameter.", ["outerDiameter", "innerDiameter"]);
        if (height <= t)
            throw regenError("Free height must exceed material thickness.", ["freeHeight", "thickness"]);
        if (inner < 2.5 * t)
            throw regenError("For three waves, use an inside diameter at least five times the thickness.", ["innerDiameter", "thickness"]);
        // At the innermost crest the bend radius is about 2 r^2 / (9 (height - t)).
        // Leave 1% margin for spline curvature when offsetting by t/2.
        const r = inner - 0.2 * t;
        if (4 * r * r <= 1.01 * 9 * (height - t) * t)
            throw regenError("Bend too tight. Reduce free height or thickness, or increase inside diameter.", ["freeHeight", "thickness", "innerDiameter"]);

        opCreateBSplineSurface(context, id + "wave", { "bSplineSurface" : springMidSurface(inner, outer, height, t) });
        opThicken(context, id + "strip", {
                "entities" : qCreatedBy(id + "wave", EntityType.BODY),
                "thickness1" : t / 2, "thickness2" : t / 2, "keepTools" : false
            });

        // Normal offsets shift the edges. Cut both diameters with a true annulus.
        const z = vector(0, 0, 1);
        const sk = newSketchOnPlane(context, id + "limits", { "sketchPlane" : plane(-t * z, z) });
        const center = vector(0, 0) * millimeter;
        skCircle(sk, "outer", { "center" : center, "radius" : outer });
        skCircle(sk, "inner", { "center" : center, "radius" : inner });
        skSolve(sk);
        opExtrude(context, id + "annulus", {
                "entities" : qSketchRegion(id + "limits", true), "direction" : z,
                "endBound" : BoundingType.BLIND, "endDepth" : height + 2 * t
            });
        opDeleteBodies(context, id + "deleteSketch", { "entities" : qCreatedBy(id + "limits", EntityType.BODY) });
        opBoolean(context, id + "trim", {
                "tools" : qUnion([qCreatedBy(id + "strip", EntityType.BODY), qCreatedBy(id + "annulus", EntityType.BODY)]),
                "operationType" : BooleanOperationType.INTERSECTION
            });

        const bodies = qCreatedBy(id, EntityType.BODY);
        const spring = qBodyType(bodies, BodyType.SOLID);
        if (size(evaluateQuery(context, spring)) != 1 || !isQueryEmpty(context, qBodyType(bodies, BodyType.SHEET)))
            throw regenError("Could not form one solid wave spring.");
        if (!isQueryEmpty(context, definition.location))
        {
            const place = evMateConnector(context, { "mateConnector" : definition.location });
            opTransform(context, id + "place", { "bodies" : spring, "transform" : toWorld(place) });
        }
        setProperty(context, { "entities" : spring, "propertyType" : PropertyType.NAME, "value" : "Bearing wave spring" });
    }, { "location" : qNothing(), "innerDiameter" : 20 * millimeter,
         "outerDiameter" : 26 * millimeter, "freeHeight" : 0.9 * millimeter, "thickness" : 0.3 * millimeter });
