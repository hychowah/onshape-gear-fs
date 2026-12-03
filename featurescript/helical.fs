function helicalCurveEquation(spec is map, t is number) returns map
{
    if (spec.kind == "arc")
    {
        const point = rot2(v2(spec.radius, 0), spec.start + spec.span * t);
        return { "point" : spec.center is Vector ? spec.center + point : point, "derivative" : spec.span * v2(-point[1], point[0]) };
    }
    const span = spec.end - spec.start;
    var result = spurEquation(spec.equation, spec.start + span * t);
    result.derivative *= span;
    if (spec.mirror == true)
    {
        result.point = v2(result.point[0], -result.point[1]);
        result.derivative = v2(result.derivative[0], -result.derivative[1]);
    }
    return result;
}

function fitHelicalCurve(spec is map, initial is array, tolerance is number) returns map
{
    return fitSmoothEquation(t => helicalCurveEquation(spec, t), initial, tolerance);
}

function involuteSmoothCurves(p is map) returns array
{
    const cell = p.cell is array ? p.cell : smoothSpurCell(p);
    const tolerance = min(0.0005, p.size.mn * 0.0005);
    var curves = [];
    var i = 0;
    while (i < size(cell))
    {
        const c = cell[i];
        if (c.kind == "line")
        {
            curves = append(curves, { "kind" : "line", "degree" : 1, "controls" : c.controls, "knots" : [0, 0, 1, 1] });
            i += 1;
        }
        else if (c.kind == "arc")
        {
            var curve = fitHelicalCurve(c, [0, 1], tolerance);
            curve.kind = "arc";
            curve.arc = c;
            curves = append(curves, curve);
            i += 1;
        }
        else
        {
            var j = i + 1;
            while (j < size(cell) && cell[j].equation == c.equation && cell[j].mirror == c.mirror)
                j += 1;
            var spec = c;
            spec.end = cell[j - 1].end;
            var parameters = [0];
            for (var k = i; k < j; k += 1)
                parameters = append(parameters, (cell[k].end - spec.start) / (spec.end - spec.start));
            parameters[size(parameters) - 1] = 1;
            var curve = fitHelicalCurve(spec, parameters, tolerance);
            curve.kind = "spline";
            curves = append(curves, curve);
            i = j;
        }
    }
    return curves;
}

// Other sampled profiles retain their sharp corners, with chord-length C2
// splines on each smooth run. Involutes use the equation path above.
function toothCurveControls(cell is array) returns array
{
    var breaks = [0];
    for (var i = 1; i < size(cell) - 1; i += 1)
    {
        const before = cell[i] - cell[i - 1];
        const after = cell[i + 1] - cell[i];
        if (norm(before) < 1e-10 || norm(after) < 1e-10 || dot(normalize(before), normalize(after)) < fsCos(15 * PI / 180))
            breaks = append(breaks, i);
    }
    breaks = append(breaks, size(cell) - 1);
    var curves = [];
    for (var b = 0; b < size(breaks) - 1; b += 1)
    {
        const lo = breaks[b];
        const hi = breaks[b + 1];
        if (hi - lo == 1)
        {
            if (norm(cell[hi] - cell[lo]) > 1e-10)
                curves = append(curves, { "degree" : 1, "controls" : [cell[lo], cell[hi]], "knots" : [0, 0, 1, 1] });
            continue;
        }
        var points = [cell[lo]];
        var parameters = [0];
        var length = 0;
        for (var i = lo + 1; i <= hi; i += 1)
        {
            points = append(points, cell[i]);
            length += norm(cell[i] - cell[i - 1]);
            parameters = append(parameters, length);
        }
        for (var i = 0; i < size(parameters); i += 1)
            parameters[i] /= length;
        const d0 = (points[1] - points[0]) / parameters[1];
        const last = size(points) - 1;
        const d1 = (points[last] - points[last - 1]) / (1 - parameters[last - 1]);
        curves = append(curves, interpolateSmoothCurve(points, parameters, d0, d1));
    }
    return curves;
}

function screwGearSolid(context is Context, id is Id, st is map, circles is array)
{
    const p = st.screw;
    const perTooth = (size(st.pts) - 1) / p.teeth;
    if (abs(perTooth - round(perTooth)) > 1e-8)
        throw regenError("Gear profile does not have a repeating tooth cell.");
    var cell = [];
    for (var i = 0; i <= perTooth; i += 1)
        cell = append(cell, st.pts[i]);
    const curves = st.spur is map ? involuteSmoothCurves(st.spur) : toothCurveControls(cell);
    var radius = 0;
    for (var curve in curves)
        for (var point in curve.controls)
            radius = max(radius, norm(point));
    var sheets = [];
    const halves = p.doubleHelix ? 2 : 1;
    for (var half = 0; half < halves; half += 1)
    {
        const span = p.doubleHelix ? (half == 0 ? 1 : -1) * p.twist / 2 : p.twist;
        const start = half == 0 ? 0 : p.twist / 2;
        const vSteps = max(1, ceil(abs(span) * (radius / (384 * 0.0005)) ^ 0.25));
        if (vSteps > 1000)
            throw regenError("Helical gear has too many turns. Reduce face width or helix angle.");
        const rotation = wormSectionControls(1, 1, start, span, vSteps);
        for (var c = 0; c < size(curves); c += 1)
        {
            const curve = curves[c];
            var grid = [];
            for (var cp in curve.controls)
            {
                var row = [];
                for (var j = 0; j < size(rotation); j += 1)
                {
                    const r = rotation[j];
                    row = append(row, vector(cp[0] * r[0] - cp[1] * r[1], cp[0] * r[1] + cp[1] * r[0], p.zSign * p.height * (half + j / (3 * vSteps)) / halves) * millimeter);
                }
                grid = append(grid, row);
            }
            const sid = id + ("side" ~ half ~ "c" ~ c);
            opCreateBSplineSurface(context, sid, {
                    "bSplineSurface" : bSplineSurface({
                            "uDegree" : curve.degree, "vDegree" : 3, "isUPeriodic" : false, "isVPeriodic" : false,
                            "controlPoints" : controlPointMatrix(compactHermiteGrid(grid, false)), "uKnots" : knotArray(curve.knots),
                            "vKnots" : knotArray(wormSplineKnots(vSteps))
                        })
                });
            sheets = append(sheets, qCreatedBy(sid, EntityType.BODY));
        }
    }
    var transforms = [];
    var names = [];
    for (var k = 1; k < p.teeth; k += 1)
    {
        transforms = append(transforms, rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), 2 * PI * k / p.teeth * radian));
        names = append(names, "t" ~ k);
    }
    opPattern(context, id + "teeth", { "entities" : qUnion(sheets), "transforms" : transforms, "instanceNames" : names });
    sheets = append(sheets, qCreatedBy(id + "teeth", EntityType.BODY));
    const edges = qOwnedByBody(qUnion(sheets), EntityType.EDGE);
    for (var end = 0; end < 2; end += 1)
    {
        const cid = id + ("cap" ~ end);
        opFillSurface(context, cid, {
                "edgesG0" : qCoincidesWithPlane(edges, plane(vector(0, 0, end * p.zSign * p.height) * millimeter, vector(0, 0, 1))),
                "edgesG1" : qNothing(), "edgesG2" : qNothing(), "guideVertices" : qNothing()
            });
        sheets = append(sheets, qCreatedBy(cid, EntityType.BODY));
    }
    var profileRadius = 0;
    for (var point in st.pts)
        profileRadius = max(profileRadius, norm(point));
    var rim = -1;
    for (var i = 0; i < size(circles); i += 1)
        if (norm(circles[i].center) < 1e-10 && circles[i].radius > profileRadius)
            rim = i;
    if (rim >= 0 && circles[rim].radius <= radius)
        throw regenError("Rim thickness does not clear the smooth tooth curves. Increase thickness.");
    const solidId = rim < 0 ? id + "solid" : id + "toothSpace";
    opEnclose(context, solidId, { "entities" : qUnion(sheets) });
    const core = qBodyType(qCreatedBy(solidId, EntityType.BODY), BodyType.SOLID);
    if (size(evaluateQuery(context, core)) != 1)
        throw regenError("Helical gear surfaces could not be closed into a single solid.");
    opDeleteBodies(context, id + "delSheets", { "entities" : qBodyType(qUnion(sheets), BodyType.SHEET) });
    if (rim >= 0)
    {
        const sk = newSketchOnPlane(context, id + "rimSk", { "sketchPlane" : plane(vector(0, 0, 0) * meter, vector(0, 0, 1)) });
        skCircle(sk, "rim", { "center" : vector(0, 0) * millimeter, "radius" : circles[rim].radius * millimeter });
        skSolve(sk);
        opExtrude(context, id + "solid", { "entities" : qSketchRegion(id + "rimSk", true), "direction" : vector(0, 0, p.zSign), "endBound" : BoundingType.BLIND, "endDepth" : p.height * millimeter });
        opDeleteBodies(context, id + "delRim", { "entities" : qCreatedBy(id + "rimSk", EntityType.BODY) });
        opBoolean(context, id + "internalCut", { "tools" : core, "targets" : qCreatedBy(id + "solid", EntityType.BODY), "operationType" : BooleanOperationType.SUBTRACTION });
    }
    else
        for (var i = 0; i < size(circles); i += 1)
        {
            const hole = coordSystem(vector(circles[i].center[0], circles[i].center[1], 0) * millimeter, vector(1, 0, 0), vector(0, 0, 1));
            cutAxle(context, id + ("bore" ~ i), core, hole, circles[i].radius, p.height);
        }
}
