// Revolve an exact circular throat and optional cylindrical shoulders. The
// midplane radius stays tied to pitch/addendum; the rim can be larger.
function wormWheelBlank(context is Context, id is Id, p is map)
{
    if (!p.throated)
    {
        const sk = newSketchOnPlane(context, id + "blank", {
            "sketchPlane" : plane(vector(0, 0, -p.face / 2) * millimeter, vector(0, 0, 1)) });
        skCircle(sk, "rim", { "center" : v2(0, 0) * millimeter, "radius" : p.outer * millimeter });
        skSolve(sk);
        opExtrude(context, id + "solid", { "entities" : qSketchRegion(id + "blank", true),
            "direction" : vector(0, 0, 1), "endBound" : BoundingType.BLIND, "endDepth" : p.face * millimeter });
    }
    else
    {
        const circle = p.center - p.throat;
        const half = p.face / 2;
        const arcHalf = min(half, sqrt(circle ^ 2 - (p.center - p.outer) ^ 2));
        const endR = wheelBlankRadius(p, half);
        const sk = newSketchOnPlane(context, id + "blank", {
            "sketchPlane" : plane(vector(0, 0, 0) * millimeter, vector(0, -1, 0), vector(1, 0, 0)) });
        skLineSegment(sk, "bottom", { "start" : v2(0, -half) * millimeter, "end" : v2(endR, -half) * millimeter });
        if (half - arcHalf > 1e-9)
        {
            skLineSegment(sk, "lowerRim", { "start" : v2(endR, -half) * millimeter, "end" : v2(endR, -arcHalf) * millimeter });
            skLineSegment(sk, "upperRim", { "start" : v2(endR, arcHalf) * millimeter, "end" : v2(endR, half) * millimeter });
        }
        skArc(sk, "throat", { "start" : v2(endR, -arcHalf) * millimeter,
            "mid" : v2(p.throat, 0) * millimeter, "end" : v2(endR, arcHalf) * millimeter });
        skLineSegment(sk, "top", { "start" : v2(endR, half) * millimeter, "end" : v2(0, half) * millimeter });
        skLineSegment(sk, "axis", { "start" : v2(0, half) * millimeter, "end" : v2(0, -half) * millimeter });
        skSolve(sk);
        opRevolve(context, id + "solid", { "entities" : qSketchRegion(id + "blank", true),
            "axis" : line(vector(0, 0, 0) * millimeter, vector(0, 0, 1)), "angleForward" : 360 * degree });
    }
    opDeleteBodies(context, id + "delBlank", { "entities" : qCreatedBy(id + "blank", EntityType.BODY) });
}

function clippedConjugateWheel(context is Context, id is Id, p is map) returns Query
{
    const tool = wheelSpaceParameters(p);
    wormSetTimer("wheel fit", true);
    const fitted = fittedWheelSpace(tool);
    wormSetTimer("wheel fit", false);
    wormSetTimer("cutter solid", true);
    var sheets = [];
    for (var part = 0; part < 4; part += 1)
    {
        var grid = [];
        for (var r in compactHermiteGrid(fitted.grids[part], true))
        {
            var row = [];
            for (var pt in r)
                row = append(row, pt * millimeter);
            grid = append(grid, row);
        }
        const sid = id + ("spaceSide" ~ part);
        opCreateBSplineSurface(context, sid, { "bSplineSurface" : bSplineSurface({
            "uDegree" : 3, "vDegree" : 3, "isUPeriodic" : false, "isVPeriodic" : false,
            "controlPoints" : controlPointMatrix(grid), "uKnots" : knotArray(p.throated ? fitted.uKnotsByPart[part] : fitted.uKnots),
            "vKnots" : knotArray(fitted.vKnots) }) });
        sheets = append(sheets, qCreatedBy(sid, EntityType.BODY));
    }
    const edges = qOwnedByBody(qUnion(sheets), EntityType.EDGE);
    for (var end = 0; end < 2; end += 1)
    {
        const cid = id + ("spaceCap" ~ end);
        opFillSurface(context, cid, { "edgesG0" : qCoincidesWithPlane(edges,
            plane(vector(0, 0, (end - 0.5) * tool.face) * millimeter, vector(0, 0, 1))),
            "edgesG1" : qNothing(), "edgesG2" : qNothing(), "guideVertices" : qNothing() });
        sheets = append(sheets, qCreatedBy(cid, EntityType.BODY));
    }
    opEnclose(context, id + "space", { "entities" : qUnion(sheets) });
    const space = qBodyType(qCreatedBy(id + "space", EntityType.BODY), BodyType.SOLID);
    if (size(evaluateQuery(context, space)) != 1)
        throw regenError("Worm-wheel tooth-space cutter could not be closed into one solid.");
    opDeleteBodies(context, id + "delSpaceSheets", { "entities" : qBodyType(qUnion(sheets), BodyType.SHEET) });
    wormSetTimer("cutter solid", false);
    var transforms = [];
    var names = [];
    for (var k = 1; k < p.teeth; k += 1)
    {
        transforms = append(transforms, rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), -p.hand * 2 * PI * k / p.teeth * radian));
        names = append(names, "t" ~ k);
    }
    wormSetTimer("cutter pattern", true);
    opPattern(context, id + "spaces", { "entities" : space, "transforms" : transforms, "instanceNames" : names });
    wormSetTimer("cutter pattern", false);
    wormWheelBlank(context, id, p);
    const body = qBodyType(qCreatedBy(id + "solid", EntityType.BODY), BodyType.SOLID);
    wormSetTimer("wheel subtraction", true);
    opBoolean(context, id + "cutSpaces", { "tools" : qUnion([space, qCreatedBy(id + "spaces", EntityType.BODY)]),
        "targets" : body, "operationType" : BooleanOperationType.SUBTRACTION });
    wormSetTimer("wheel subtraction", false);
    if (size(evaluateQuery(context, body)) != 1)
        throw regenError("Clipped worm wheel did not produce a single solid.");
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.NAME, "value" : "Conjugate worm wheel" });
    opMateConnector(context, id + "mc", { "coordSystem" : coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1)), "owner" : body });
    return body;
}

function conjugateWheel(context is Context, id is Id, p is map) returns Query
{
    if (p.throated || p.standard || wheelNeedsClipping(p))
        return clippedConjugateWheel(context, id, p);
    wormSetTimer("wheel envelope checks", true);
    checkWheelEnvelope(p);
    wormSetTimer("wheel envelope checks", false);
    wormSetTimer("wheel fit", true);
    const fitted = fittedWheelEnvelope(p);
    wormSetTimer("wheel fit", false);
    wormSetTimer("wheel solid", true);
    var sheets = [];
    for (var part = 0; part < 6; part += 1)
    {
        var grid = [];
        for (var r in fitted.grids[part])
        {
            var row = [];
            for (var point in r)
                row = append(row, point * millimeter);
            grid = append(grid, row);
        }
        const sid = id + ("side" ~ part);
        opCreateBSplineSurface(context, sid, {
                "bSplineSurface" : bSplineSurface({
                        "uDegree" : 3, "vDegree" : 3, "isUPeriodic" : false, "isVPeriodic" : false,
                        "controlPoints" : controlPointMatrix(compactHermiteGrid(grid, true)),
                        "uKnots" : knotArray(wormSplineKnots(fitted.steps)),
                        "vKnots" : knotArray(wormSplineKnots(fitted.steps))
                    })
            });
        sheets = append(sheets, qCreatedBy(sid, EntityType.BODY));
    }
    var transforms = [];
    var names = [];
    for (var k = 1; k < p.teeth; k += 1)
    {
        transforms = append(transforms, rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), -p.hand * 2 * PI * k / p.teeth * radian));
        names = append(names, "t" ~ k);
    }
    opPattern(context, id + "teeth", { "entities" : qUnion(sheets), "transforms" : transforms, "instanceNames" : names });
    sheets = append(sheets, qCreatedBy(id + "teeth", EntityType.BODY));
    const edges = qOwnedByBody(qUnion(sheets), EntityType.EDGE);
    for (var end = 0; end < 2; end += 1)
    {
        const cid = id + ("cap" ~ end);
        opFillSurface(context, cid, {
                "edgesG0" : qCoincidesWithPlane(edges, plane(vector(0, 0, (end - 0.5) * p.face) * millimeter, vector(0, 0, 1))),
                "edgesG1" : qNothing(), "edgesG2" : qNothing(), "guideVertices" : qNothing()
            });
        sheets = append(sheets, qCreatedBy(cid, EntityType.BODY));
    }
    opEnclose(context, id + "solid", { "entities" : qUnion(sheets) });
    const body = qBodyType(qCreatedBy(id + "solid", EntityType.BODY), BodyType.SOLID);
    if (size(evaluateQuery(context, body)) != 1)
        throw regenError("Wheel surfaces could not be closed into a single solid.");
    opDeleteBodies(context, id + "delSheets", { "entities" : qBodyType(qUnion(sheets), BodyType.SHEET) });
    wormSetTimer("wheel solid", false);
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.NAME, "value" : "Conjugate worm wheel" });
    opMateConnector(context, id + "mc", { "coordSystem" : coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1)), "owner" : body });
    return body;
}

// Normal wheel profile shift: generating-center offset = x_n2 * module.
// The worm's reference profile and the wheel's reference pitch are unchanged.
function wormSetDistance(module is number, starts is number, teeth is number, diameter is number, wheelShift is number) returns number
{
    return diameter / 2 + module * teeth / (2 * fsCos(wormLeadAngle(module, starts, diameter))) + module * wheelShift;
}

// Worm plus the mating wheel, already at the center distance.
// Worm axis is Z. Wheel axis is X, and the throat faces the worm.
function buildWormWheel(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    wormSetTimer("total", true);
    const module = mm(definition.module);
    const teeth = definition.numTeeth;
    const starts = definition.wormStarts;
    const alpha = definition.pressureAngle / radian;
    const face = mm(definition.height);
    const wheelShift = definition.wheelShift == undefined ? 0 : definition.wheelShift;
    const shiftOffset = module * wheelShift;
    const wormLen = face + 2 * PI * module;
    const world = coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1));
    const minWormD = 2 * ((1 + definition.clearance) * module + 0.25);
    var wormD = 0;
    if (definition.wormSetSize == WormSetSize.AXIS_DISTANCE)
    {
        const axis = mm(definition.axisDistance);
        const b = module * starts;
        var lo = max(sqrt(b * b + (module * teeth * b * b) ^ (2 / 3)), minWormD);
        const minAxis = wormSetDistance(module, starts, teeth, lo, wheelShift);
        if (axis < minAxis)
            throw regenError("Axis distance is too small for this module, starts, tooth count and wheel profile shift. Minimum is " ~ (ceil(minAxis * 1000) / 1000) ~ " mm.");
        var hi = 2 * (axis - shiftOffset);
        for (var i = 0; i < 55; i += 1)
        {
            const mid = (lo + hi) / 2;
            if (wormSetDistance(module, starts, teeth, mid, wheelShift) < axis)
                lo = mid;
            else
                hi = mid;
        }
        wormD = (lo + hi) / 2;
    }
    else
        wormD = mm(definition.setWormDiameter);
    if (wormD < minWormD)
        throw regenError("Worm pitch diameter is too small for this module.");
    const wormGeometry = wormProfile(module, starts, wormD, alpha, definition.clearance, definition.head, definition.standardWorm == true);
    const wheelR = module * teeth / (2 * fsCos(wormGeometry.leadAngle));
    const center = wormD / 2 + wheelR + shiftOffset;
    const wheelOuter = wheelR + module * (1 + definition.head + wheelShift);
    if (center <= wormGeometry.tip || wheelOuter <= 0)
        throw regenError("Wheel profile shift leaves no positive wheel root or blank radius. Increase the shift or tooth count.");
    var envelope = wormGeometry;
    envelope.standard = definition.standardWorm == true;
    if (envelope.standard)
    {
        // Extend only the generating hob tip for root clearance. The actual
        // worm and both working-flank equations keep their original profiles.
        const extension = definition.clearance * module;
        const slope = envelope.flank / (envelope.tip - envelope.root);
        envelope.tip += extension;
        envelope.flank += slope * extension;
        envelope.fallStart -= slope * extension;
    }
    // Broaden the virtual hob symmetrically. A half phase of pi*j/lead
    // rotates each generated wheel flank by j/(2*wheelR) in opposite directions.
    const backlash = definition.wheelBacklash == undefined ? 0 : mm(definition.wheelBacklash);
    const halfPhase = PI * backlash / wormGeometry.lead;
    envelope.backlash = backlash;
    envelope.phase -= halfPhase;
    envelope.fallStart += 2 * halfPhase;
    if (envelope.fallStart <= envelope.flank + 1e-10)
        throw regenError("Wheel root-clearance cutter has no tip land. Reduce clearance or pressure angle.");
    if (envelope.fallStart + envelope.flank >= 2 * envelope.halfPitch - 1e-10)
        throw regenError("Wheel backlash leaves no land between generating threads. Reduce Wheel backlash.", ["wheelBacklash"]);
    wormSetTimer("worm solid", true);
    buildWorm(context, id + "worm", definition, world, 1, prefix, wormLen, wormD);
    wormSetTimer("worm solid", false);
    const wormLead = wormGeometry.lead;
    const wormHand = definition.reversePitch ? -1 : 1;
    const wormPhase = -PI / 2 - wormHand * PI * wormLen / wormLead;
    opTransform(context, id + "centerWorm", {
            "bodies" : qCreatedBy(id + "worm" + "core", EntityType.BODY),
            "transform" : transform(vector(0, 0, -wormLen / 2) * millimeter) * rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), wormPhase * radian)
        });

    envelope.teeth = teeth;
    envelope.starts = starts;
    envelope.face = face;
    envelope.center = center;
    envelope.q = -starts / teeth;
    envelope.kappa = 2 * PI / wormGeometry.lead;
    envelope.hand = wormHand;
    envelope.outer = wheelOuter;
    envelope.throat = wheelOuter;
    envelope.throated = definition.curvedWheel == true;
    if (envelope.throated)
    {
        envelope.outer = definition.customWheelRim == true ? mm(definition.wheelRimDiameter) / 2 : wheelOuter + module / 2;
        if (envelope.outer <= wheelOuter || envelope.outer >= center)
            throw regenError("Wheel rim diameter must exceed the throat diameter and be less than twice the axis distance.");
    }
    if (center <= envelope.tip)
        throw regenError("Wheel root clearance leaves no positive root radius. Increase tooth count or profile shift.");
    const wheel = conjugateWheel(context, id + "gear", envelope);
    if (definition.axleHole)
    {
        const minRoot = center - envelope.tip;
        if (mm(definition.axleDiameter) / 2 >= minRoot)
            throw regenError("Axle hole does not fit inside the worm wheel root.");
        cutAxle(context, id + "wheelBore", wheel, world, mm(definition.axleDiameter) / 2, face);
    }

    // Wheel axis was Z. Turn it onto X and set the throat against the worm.
    const spin = rotationAround(line(vector(0, 0, 0) * meter, vector(0, 1, 0)), 90 * degree);
    const slide = transform(vector(0, -center, 0) * millimeter);
    opTransform(context, id + "mesh", {
            "bodies" : qUnion([wheel, qCreatedBy(id + "gear" + "mc", EntityType.BODY)]),
            "transform" : slide * spin
        });

    var xf = toWorld(place);
    if (zSign < 0)
        xf = xf * scaleNonuniformly(1, 1, -1, world);
    opTransform(context, id + "place", {
            "bodies" : qUnion([
                        qCreatedBy(id + "worm" + "core", EntityType.BODY),
                        qCreatedBy(id + "worm" + "mc", EntityType.BODY),
                        wheel,
                        qCreatedBy(id + "gear" + "mc", EntityType.BODY)
                    ]),
            "transform" : xf
        });
    setVariable(context, prefix ~ "WormPitchDiameter", wormD * millimeter);
    setVariable(context, prefix ~ "WheelPitchDiameter", 2 * wheelR * millimeter);
    setVariable(context, prefix ~ "CenterDistance", center * millimeter);
    setVariable(context, prefix ~ "LeadAngle", wormGeometry.leadAngle * radian);
    setVariable(context, prefix ~ "WheelPerWormTurn", -wormHand * starts / teeth);
    setVariable(context, prefix ~ "WheelProfileShift", wheelShift);
    setVariable(context, prefix ~ "WheelProfileShiftDistance", shiftOffset * millimeter);
    setVariable(context, prefix ~ "WormOutsideDiameter", 2 * wormGeometry.tip * millimeter);
    setVariable(context, prefix ~ "WormRootDiameter", 2 * wormGeometry.root * millimeter);
    setVariable(context, prefix ~ "WheelThroatDiameter", 2 * wheelOuter * millimeter);
    setVariable(context, prefix ~ "WheelOutsideDiameter", 2 * wheelBlankRadius(envelope, face / 2) * millimeter);
    setVariable(context, prefix ~ "WheelRootDiameter", 2 * (center - envelope.tip) * millimeter);
    wormSetTimer("total", false);
}
