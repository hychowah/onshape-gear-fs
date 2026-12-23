FeatureScript 3132;
import(path : "onshape/std/common.fs", version : "3132.0");

// Cycloidal drive: discs, eccentric shaft, ring pins and output pins. GPL-3.0-or-later.
// Equations, sources and validation limits: docs/cycloidal-drive.md.
// Math helpers take plain numbers in millimeters and radians.

export enum CycloidEccentricity
{
    annotation { "Name" : "Length" }
    LENGTH,
    annotation { "Name" : "Coefficient K1" }
    COEFFICIENT
}

const CYCLOID_RATIO_BOUNDS = { (unitless) : [3, 20, 120] } as IntegerBoundSpec;
const CYCLOID_DISC_BOUNDS = { (unitless) : [1, 2, 2] } as IntegerBoundSpec;
const CYCLOID_OUTPUT_BOUNDS = { (unitless) : [3, 8, 24] } as IntegerBoundSpec;
const CYCLOID_K1_BOUNDS = { (unitless) : [0.05, 0.65, 0.98] } as RealBoundSpec;
const CYCLOID_ANGLE_BOUNDS = { (degree) : [-100000, 0, 100000] } as AngleBoundSpec;
const CYCLOID_PIN_CIRCLE_BOUNDS = { (millimeter) : [5, 62, 2000] } as LengthBoundSpec;
const CYCLOID_RING_PIN_BOUNDS = { (millimeter) : [0.2, 5, 200] } as LengthBoundSpec;
const CYCLOID_ECCENTRICITY_BOUNDS = { (millimeter) : [0.02, 1, 100] } as LengthBoundSpec;
const CYCLOID_THICKNESS_BOUNDS = { (millimeter) : [0.2, 13, 500] } as LengthBoundSpec;
const CYCLOID_GAP_BOUNDS = { (millimeter) : [0, 0.5, 200] } as LengthBoundSpec;
const CYCLOID_BORE_BOUNDS = { (millimeter) : [0.5, 24, 1000] } as LengthBoundSpec;
const CYCLOID_REDUCTION_BOUNDS = { (millimeter) : [0, 0.03, 5] } as LengthBoundSpec;
const CYCLOID_OFFSET_BOUNDS = { (millimeter) : [0, 0, 5] } as LengthBoundSpec;
const CYCLOID_HOLE_CLEARANCE_BOUNDS = { (millimeter) : [0, 0.05, 5] } as LengthBoundSpec;
const CYCLOID_OUTPUT_CIRCLE_BOUNDS = { (millimeter) : [2, 40, 2000] } as LengthBoundSpec;
const CYCLOID_OUTPUT_PIN_BOUNDS = { (millimeter) : [0.2, 8, 200] } as LengthBoundSpec;
const CYCLOID_JOURNAL_BOUNDS = { (millimeter) : [0.3, 18, 1000] } as LengthBoundSpec;
const CYCLOID_SHAFT_BOUNDS = { (millimeter) : [0.2, 15, 1000] } as LengthBoundSpec;
const CYCLOID_SHAFT_BORE_BOUNDS = { (millimeter) : [0, 0, 1000] } as LengthBoundSpec;
const CYCLOID_EXTENSION_BOUNDS = { (millimeter) : [0, 10, 1000] } as LengthBoundSpec;
const CYCLOID_OVERHANG_BOUNDS = { (millimeter) : [0, 4, 500] } as LengthBoundSpec;
const CYCLOID_RING_CORE_BOUNDS = { (millimeter) : [0.1, 3, 200] } as LengthBoundSpec;
const CYCLOID_OUTPUT_CORE_BOUNDS = { (millimeter) : [0.1, 5, 200] } as LengthBoundSpec;

// Largest distance allowed between the fitted disc edge and the exact curve is 1 um.
// The fourth-difference estimate reads low on coarse grids, so it gets a tighter limit.
const CYCLOID_FIT_ESTIMATE = 0.00025;

// Outline in the disc frame at parameter t. The pin-center path r u(t) - e u(n t),
// u(a) = (cos a, sin a), is offset inward by the pin radius p. slope is d/dt.
function cycloidPoint(r is number, p is number, e is number, n is number, t is number) returns map
{
    const c = cos(t * radian);
    const s = sin(t * radian);
    const cn = cos(n * t * radian);
    const sn = sin(n * t * radian);
    const dx = -r * s + n * e * sn;
    const dy = r * c - n * e * cn;
    const ddx = -r * c + n * n * e * cn;
    const ddy = -r * s + n * n * e * sn;
    const speed = sqrt(dx * dx + dy * dy);
    // The offset curve moves along the same tangent, scaled by 1 - p * curvature.
    const scale = 1 - p * (dx * ddy - dy * ddx) / speed ^ 3;
    return { "x" : r * c - e * cn - p * dy / speed, "y" : r * s - e * sn + p * dx / speed,
        "dx" : dx * scale, "dy" : dy * scale };
}

// Smallest convex radius on the pin-center path; the pin radius must stay below it.
// At low K1 the minimum sits on the lobe tip. Above (n-2)/(2n-1) it moves to the
// lobe shoulder, where Sensinger 2010 Eq. 4 applies.
function cycloidMinRadius(r is number, e is number, n is number) returns number
{
    const k = n * e / r;
    if (k <= (n - 2) / (2 * n - 1))
        return r * (1 + k) ^ 2 / (1 + n * k);
    return r * sqrt(27 * (n - 1) * (1 - k * k) / (n + 1) ^ 3);
}

// Exact points for one lobe, valley to valley, dense enough for a cubic spline.
function cycloidLobe(r is number, p is number, e is number, n is number) returns array
{
    var count = 32;
    while (count <= 256)
    {
        const step = 2 * PI / (n - 1) / count;
        var pts = [];
        for (var i = -2; i <= count + 2; i += 1)
            pts = append(pts, cycloidPoint(r, p, e, n, i * step));
        var worst = 0;
        for (var i = 2; i <= count + 2; i += 1)
        {
            const x = pts[i - 2].x - 4 * pts[i - 1].x + 6 * pts[i].x - 4 * pts[i + 1].x + pts[i + 2].x;
            const y = pts[i - 2].y - 4 * pts[i - 1].y + 6 * pts[i].y - 4 * pts[i + 1].y + pts[i + 2].y;
            worst = max(worst, sqrt(x * x + y * y) / 384);
        }
        if (worst <= CYCLOID_FIT_ESTIMATE)
        {
            var lobe = [];
            for (var i = 2; i <= count + 2; i += 1)
                lobe = append(lobe, pts[i]);
            return lobe;
        }
        count *= 2;
    }
    throw regenError("Lobe shoulder is too sharp. Reduce eccentricity or ring pin diameter.", ["eccentricity", "coefficient", "ringPinDiameter"]);
}

// Hole pitches to turn disc 1 so that it becomes disc 2, or 0 if no turn works.
// Disc 2 needs its lobes shifted by half a pitch relative to its holes.
function cycloidIndexSteps(z is number, holes is number) returns number
{
    for (var j = 1; j <= holes; j += 1)
        if ((2 * z * j) % (2 * holes) == holes)
            return j;
    return 0;
}

// Total output free play in degrees with the input locked, for perfect parts.
function cycloidFreePlay(r is number, e is number, n is number, reduction is number, offset is number,
    outputRadius is number, holeClearance is number) returns number
{
    const k = n * e / r;
    const ring = 2 * (offset + reduction * sqrt(1 - k * k)) / (e * (n - 1));
    return (ring + 2 * holeClearance / outputRadius) * 180 / PI;
}

function cycloidModel(definition is map) returns map
{
    const z = definition.ratio;
    const n = z + 1;
    const ringRadius = definition.pinCircleDiameter / millimeter / 2;
    const pinRadius = definition.ringPinDiameter / millimeter / 2;
    const e = definition.eccentricityFrom == CycloidEccentricity.COEFFICIENT
        ? definition.coefficient * ringRadius / n : definition.eccentricity / millimeter;
    const reduction = definition.pinCircleReduction / millimeter;
    const offset = definition.profileOffset / millimeter;
    const r = ringRadius - reduction;
    const p = pinRadius + offset;
    const k = n * e / r;
    const outputRadius = definition.outputCircleDiameter / millimeter / 2;
    const outputPinRadius = definition.outputPinDiameter / millimeter / 2;
    const holeClearance = definition.holeClearance / millimeter;
    const holeRadius = outputPinRadius + e + holeClearance;
    const boreRadius = definition.boreDiameter / millimeter / 2;
    const holes = definition.outputPinCount;
    const steps = cycloidIndexSteps(z, holes);

    if (2 * ringRadius * sin(PI / n * radian) <= 2 * pinRadius)
        throw regenError("Ring pins overlap. Reduce their diameter or the ratio, or enlarge the pin circle.", ["ringPinDiameter", "ratio", "pinCircleDiameter"]);
    if (k >= 1)
        throw regenError("Eccentricity must be below " ~ cycloidRound(r / n, 1000) ~ " mm for this pin circle and ratio.", ["eccentricity", "coefficient"]);
    const minRadius = cycloidMinRadius(r, e, n);
    if (p >= minRadius)
        throw regenError("Disc is undercut. With this eccentricity the ring pin diameter must be below " ~ cycloidRound(2 * (minRadius - offset), 100) ~ " mm.", ["ringPinDiameter", "eccentricity", "coefficient"]);

    const innerWall = outputRadius - holeRadius - boreRadius;
    // Measured to the valley circle, so it holds for any hole and lobe alignment.
    const outerWall = r - e - p - outputRadius - holeRadius;
    const betweenHoles = 2 * outputRadius * sin(PI / holes * radian) - 2 * holeRadius;
    if (innerWall <= 0)
        throw regenError("Output holes cut into the bearing bore. Enlarge the output pin circle or reduce the bore or output pins.", ["outputCircleDiameter", "boreDiameter", "outputPinDiameter"]);
    if (outerWall <= 0)
        throw regenError("Output holes reach the lobe valleys. Reduce the output pin circle or output pins.", ["outputCircleDiameter", "outputPinDiameter"]);
    if (betweenHoles <= 0)
        throw regenError("Output holes overlap. Use fewer or smaller output pins.", ["outputPinCount", "outputPinDiameter", "outputCircleDiameter"]);

    return { "z" : z, "n" : n, "ringRadius" : ringRadius, "pinRadius" : pinRadius, "e" : e, "r" : r, "p" : p, "k" : k,
        "outputRadius" : outputRadius, "outputPinRadius" : outputPinRadius, "holeRadius" : holeRadius,
        "boreRadius" : boreRadius, "holes" : holes, "steps" : steps,
        // A quarter-pitch offset makes the two discs mirror images when no turn works.
        "holePhase" : definition.discCount == 2 && steps == 0 ? -PI / (2 * z) : 0,
        "minRadius" : minRadius, "wall" : min(innerWall, min(outerWall, betweenHoles)),
        "sweep" : r + 2 * e - p,
        "play" : cycloidFreePlay(r, e, n, reduction, offset, outputRadius, holeClearance) };
}

function cycloidRound(value is number, places is number) returns number
{
    return round(value * places) / places;
}

// Point at polar (radius, angle) about a center, with length units.
function cycloidPolar(x is number, y is number, radius is number, angle is number) returns Vector
{
    return vector((x + radius * cos(angle * radian)) * millimeter, (y + radius * sin(angle * radian)) * millimeter);
}

function cycloidSketch(context is Context, id is Id, z is ValueWithUnits) returns Sketch
{
    return newSketchOnPlane(context, id, {
            "sketchPlane" : plane(vector(0 * millimeter, 0 * millimeter, z), vector(0, 0, 1), vector(1, 0, 0)) });
}

// Solve the sketch made under id + "sketch", extrude its regions along +Z and remove it.
function cycloidExtrude(context is Context, id is Id, sk is Sketch, depth is ValueWithUnits)
{
    skSolve(sk);
    opExtrude(context, id + "solid", {
            "entities" : qSketchRegion(id + "sketch", true), "direction" : vector(0, 0, 1),
            "endBound" : BoundingType.BLIND, "endDepth" : depth });
    opDeleteBodies(context, id + "clean", { "entities" : qCreatedBy(id + "sketch", EntityType.BODY) });
}

function cycloidName(context is Context, bodies is Query, name is string)
{
    setProperty(context, { "entities" : bodies, "propertyType" : PropertyType.NAME, "value" : name });
}

function cycloidExpect(context is Context, bodies is Query, count is number, name is string)
{
    if (size(evaluateQuery(context, qBodyType(bodies, BodyType.SOLID))) != count)
        throw regenError("Could not form the " ~ name ~ ".");
}

// One disc. crank is the direction of its eccentric; the disc turns back by crank / z.
function cycloidDisc(context is Context, id is Id, m is map, lobe is array, crank is number, input is number,
    z is ValueWithUnits, depth is ValueWithUnits)
{
    const cx = m.e * cos(crank * radian);
    const cy = m.e * sin(crank * radian);
    const sk = cycloidSketch(context, id + "sketch", z);
    const count = size(lobe) - 1;
    const span = 2 * PI / m.z;
    var parameters = [];
    for (var i = 0; i <= count; i += 1)
        parameters = append(parameters, i / count);
    // One spline per lobe, joined at the valleys with the exact tangent.
    for (var k = 0; k < m.z; k += 1)
    {
        const c = cos((k * span - crank / m.z) * radian);
        const s = sin((k * span - crank / m.z) * radian);
        var points = [];
        for (var q in lobe)
            points = append(points, vector((cx + c * q.x - s * q.y) * millimeter, (cy + s * q.x + c * q.y) * millimeter));
        const a = lobe[0];
        const b = lobe[count];
        skFitSpline(sk, "lobe" ~ k, {
                "points" : points, "parameters" : parameters,
                "startDerivative" : vector((c * a.dx - s * a.dy) * span * millimeter, (s * a.dx + c * a.dy) * span * millimeter),
                "endDerivative" : vector((c * b.dx - s * b.dy) * span * millimeter, (s * b.dx + c * b.dy) * span * millimeter) });
    }
    skCircle(sk, "bore", { "center" : vector(cx * millimeter, cy * millimeter), "radius" : m.boreRadius * millimeter });
    // Holes follow the output pins, so both discs share one output angle.
    for (var j = 0; j < m.holes; j += 1)
        skCircle(sk, "hole" ~ j, {
                "center" : cycloidPolar(cx, cy, m.outputRadius, 2 * PI * j / m.holes - input / m.z + m.holePhase),
                "radius" : m.holeRadius * millimeter });
    cycloidExtrude(context, id, sk, depth);
}

// A ring of pins, or of tubes when inner is above zero.
function cycloidPins(context is Context, id is Id, count is number, circle is number, phase is number,
    radius is number, inner is number, z is ValueWithUnits, depth is ValueWithUnits)
{
    const sk = cycloidSketch(context, id + "sketch", z);
    for (var i = 0; i < count; i += 1)
    {
        const center = cycloidPolar(0, 0, circle, 2 * PI * i / count + phase);
        skCircle(sk, "pin" ~ i, { "center" : center, "radius" : radius * millimeter });
        if (inner > 0)
            skCircle(sk, "core" ~ i, { "center" : center, "radius" : inner * millimeter });
    }
    cycloidExtrude(context, id, sk, depth);
}

// Pins that overhang the disc stack, with optional rollers spanning the stack.
function cycloidPinSet(context is Context, id is Id, count is number, circle is number, phase is number, radius is number,
    core is number, stack is ValueWithUnits, overhang is ValueWithUnits, name is string)
{
    const pinId = id + "pins";
    cycloidPins(context, pinId, count, circle, phase, core > 0 ? core : radius, 0, -overhang, stack + 2 * overhang);
    cycloidExpect(context, qCreatedBy(pinId, EntityType.BODY), count, name ~ " pins");
    cycloidName(context, qCreatedBy(pinId, EntityType.BODY), name ~ " pin");
    if (core > 0)
    {
        const rollerId = id + "rollers";
        cycloidPins(context, rollerId, count, circle, phase, radius, core, 0 * millimeter, stack);
        cycloidExpect(context, qCreatedBy(rollerId, EntityType.BODY), count, name ~ " rollers");
        cycloidName(context, qCreatedBy(rollerId, EntityType.BODY), name ~ " roller");
    }
}

function cycloidCylinder(context is Context, id is Id, x is number, y is number, radius is number,
    z is ValueWithUnits, depth is ValueWithUnits)
{
    const sk = cycloidSketch(context, id + "sketch", z);
    skCircle(sk, "circle", { "center" : vector(x * millimeter, y * millimeter), "radius" : radius * millimeter });
    cycloidExtrude(context, id, sk, depth);
}

function cycloidShaft(context is Context, id is Id, definition is map, m is map, input is number, stack is ValueWithUnits)
{
    const journal = definition.journalDiameter / millimeter / 2;
    const shaft = definition.shaftDiameter / millimeter / 2;
    const bore = definition.shaftBoreDiameter / millimeter / 2;
    if (journal >= m.boreRadius)
        throw regenError("Eccentric diameter must be smaller than the disc bore to leave room for the bearing.", ["journalDiameter", "boreDiameter"]);
    if (shaft + m.e >= journal)
        throw regenError("The bearing cannot slide over the shaft. Shaft diameter must be below " ~ cycloidRound(2 * (journal - m.e), 100) ~ " mm.", ["shaftDiameter", "journalDiameter"]);
    if (bore >= shaft)
        throw regenError("Shaft bore must be smaller than the shaft.", ["shaftBoreDiameter", "shaftDiameter"]);

    const start = -definition.inputExtension;
    const length = stack + definition.inputExtension + definition.farExtension;
    cycloidCylinder(context, id + "core", 0, 0, shaft, start, length);
    var bodies = [qCreatedBy(id + "core", EntityType.BODY)];
    for (var k = 0; k < definition.discCount; k += 1)
    {
        const crank = input + k * PI;
        const journalId = id + ("journal" ~ k);
        cycloidCylinder(context, journalId, m.e * cos(crank * radian), m.e * sin(crank * radian), journal,
            k * (definition.discThickness + definition.discGap), definition.discThickness);
        bodies = append(bodies, qCreatedBy(journalId, EntityType.BODY));
    }
    opBoolean(context, id + "join", { "tools" : qUnion(bodies), "operationType" : BooleanOperationType.UNION });
    const solid = qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.SOLID);
    cycloidExpect(context, solid, 1, "eccentric shaft");
    if (bore > 0)
    {
        const drillId = id + "drill";
        cycloidCylinder(context, drillId, 0, 0, bore, start, length);
        const drill = qCreatedBy(drillId, EntityType.BODY);
        opBoolean(context, id + "bore", { "tools" : drill, "targets" : qSubtraction(solid, drill),
                "operationType" : BooleanOperationType.SUBTRACTION });
        cycloidExpect(context, solid, 1, "eccentric shaft");
    }
    cycloidName(context, solid, "Eccentric shaft");
}

function cycloidReport(context is Context, id is Id, definition is map, m is map)
{
    var text = m.z ~ ":1, output reversed, " ~ m.n ~ " ring pins. Eccentricity " ~ cycloidRound(m.e, 1000)
        ~ " mm, K1 " ~ cycloidRound(m.k, 100) ~ ". Thinnest disc wall " ~ cycloidRound(m.wall, 100)
        ~ " mm. Disc sweeps " ~ cycloidRound(2 * m.sweep, 100) ~ " mm diameter. Free play from clearances "
        ~ cycloidRound(m.play, 100) ~ " deg.";
    if (definition.discCount == 2)
        text = text ~ (m.steps > 0 ? " Disc 2 is disc 1 turned " ~ cycloidRound(360 * m.steps / m.holes, 100) ~ " deg."
            : " Disc 2 is disc 1 flipped over.");
    if (m.k < 0.4 || m.k > 0.9)
        reportFeatureWarning(context, id, "K1 is outside the usual 0.4 to 0.9. " ~ text);
    else
        reportFeatureInfo(context, id, text);

    const prefix = definition.varPrefix;
    setVariable(context, prefix ~ "Ratio", m.z);
    setVariable(context, prefix ~ "RingPins", m.n);
    setVariable(context, prefix ~ "Eccentricity", m.e * millimeter);
    setVariable(context, prefix ~ "K1", m.k);
    setVariable(context, prefix ~ "OutputHoleDiameter", 2 * m.holeRadius * millimeter);
    setVariable(context, prefix ~ "SweepDiameter", 2 * m.sweep * millimeter);
    setVariable(context, prefix ~ "MinimumWall", m.wall * millimeter);
    setVariable(context, prefix ~ "FreePlay", m.play * degree);
}

annotation { "Feature Type Name" : "Cycloidal drive" }
export const cycloidalDrive = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Location", "Filter" : BodyType.MATE_CONNECTOR, "MaxNumberOfPicks" : 1,
                     "Description" : "Input axis and lower face of disc 1. The stack extends along positive Z. Leave empty for the origin." }
        definition.location is Query;

        annotation { "Name" : "Ratio (disc lobes)", "Description" : "Input turns per output turn. The ring has one more pin than this." }
        isInteger(definition.ratio, CYCLOID_RATIO_BOUNDS);
        annotation { "Name" : "Ring pin circle diameter" }
        isLength(definition.pinCircleDiameter, CYCLOID_PIN_CIRCLE_BOUNDS);
        annotation { "Name" : "Ring pin diameter", "Description" : "Diameter that touches the disc. Use the roller or bushing outside diameter if fitted." }
        isLength(definition.ringPinDiameter, CYCLOID_RING_PIN_BOUNDS);
        annotation { "Name" : "Eccentricity from", "UIHint" : UIHint.SHOW_LABEL }
        definition.eccentricityFrom is CycloidEccentricity;
        if (definition.eccentricityFrom == CycloidEccentricity.LENGTH)
        {
            annotation { "Name" : "Eccentricity", "Description" : "Center offset of the eccentric. The disc moves twice this distance." }
            isLength(definition.eccentricity, CYCLOID_ECCENTRICITY_BOUNDS);
        }
        else
        {
            annotation { "Name" : "Coefficient K1", "Description" : "Eccentricity x ring pins / ring pin circle radius. Typical 0.5 to 0.75. Higher gives deeper lobes." }
            isReal(definition.coefficient, CYCLOID_K1_BOUNDS);
        }

        annotation { "Group Name" : "Discs", "Collapsed By Default" : false }
        {
            annotation { "Name" : "Number of discs", "Description" : "Two discs run on opposite eccentrics and cancel the main imbalance." }
            isInteger(definition.discCount, CYCLOID_DISC_BOUNDS);
            annotation { "Name" : "Disc thickness" }
            isLength(definition.discThickness, CYCLOID_THICKNESS_BOUNDS);
            // Dialog conditions may only branch on booleans and enums. Disc count is an integer.
            annotation { "Name" : "Gap between discs", "Description" : "Applies only to a two-disc drive. Ignored for one disc." }
            isLength(definition.discGap, CYCLOID_GAP_BOUNDS);
            annotation { "Name" : "Disc bore diameter", "Description" : "Outside diameter of the eccentric bearing, plus any fit allowance." }
            isLength(definition.boreDiameter, CYCLOID_BORE_BOUNDS);
        }

        annotation { "Group Name" : "Output pins", "Collapsed By Default" : false }
        {
            annotation { "Name" : "Number of output pins" }
            isInteger(definition.outputPinCount, CYCLOID_OUTPUT_BOUNDS);
            annotation { "Name" : "Output pin circle diameter" }
            isLength(definition.outputCircleDiameter, CYCLOID_OUTPUT_CIRCLE_BOUNDS);
            annotation { "Name" : "Output pin diameter", "Description" : "Diameter that touches the disc. Use the roller or bushing outside diameter if fitted." }
            isLength(definition.outputPinDiameter, CYCLOID_OUTPUT_PIN_BOUNDS);
        }

        annotation { "Group Name" : "Clearances", "Collapsed By Default" : false }
        {
            annotation { "Name" : "Pin circle reduction", "Description" : "Cuts the disc for a pin circle radius smaller by this amount. Allows for position errors with less free play." }
            isLength(definition.pinCircleReduction, CYCLOID_REDUCTION_BOUNDS);
            annotation { "Name" : "Profile offset", "Description" : "Moves the whole disc edge inward by this amount. Allows for print growth, coating or oversize pins." }
            isLength(definition.profileOffset, CYCLOID_OFFSET_BOUNDS);
            annotation { "Name" : "Output hole clearance (radial)", "Description" : "Added to output pin radius + eccentricity." }
            isLength(definition.holeClearance, CYCLOID_HOLE_CLEARANCE_BOUNDS);
        }

        annotation { "Name" : "Eccentric shaft", "Default" : true }
        definition.makeShaft is boolean;
        annotation { "Group Name" : "Eccentric shaft", "Driving Parameter" : "makeShaft", "Collapsed By Default" : false }
        {
            if (definition.makeShaft)
            {
                annotation { "Name" : "Eccentric diameter", "Description" : "Inside diameter of the eccentric bearing." }
                isLength(definition.journalDiameter, CYCLOID_JOURNAL_BOUNDS);
                annotation { "Name" : "Shaft diameter", "Description" : "Must be below eccentric diameter - 2 x eccentricity so the bearing slides on." }
                isLength(definition.shaftDiameter, CYCLOID_SHAFT_BOUNDS);
                annotation { "Name" : "Shaft bore diameter", "Description" : "Through bore, for example a motor shaft. 0 for a solid shaft." }
                isLength(definition.shaftBoreDiameter, CYCLOID_SHAFT_BORE_BOUNDS);
                annotation { "Name" : "Extension below discs" }
                isLength(definition.inputExtension, CYCLOID_EXTENSION_BOUNDS);
                annotation { "Name" : "Extension above discs" }
                isLength(definition.farExtension, CYCLOID_EXTENSION_BOUNDS);
            }
        }

        annotation { "Name" : "Pins", "Default" : true }
        definition.makePins is boolean;
        annotation { "Group Name" : "Pins", "Driving Parameter" : "makePins", "Collapsed By Default" : false }
        {
            if (definition.makePins)
            {
                annotation { "Name" : "Ring pin overhang", "Description" : "Length beyond the disc stack at each end." }
                isLength(definition.ringOverhang, CYCLOID_OVERHANG_BOUNDS);
                annotation { "Name" : "Output pin overhang", "Description" : "Length beyond the disc stack at each end." }
                isLength(definition.outputOverhang, CYCLOID_OVERHANG_BOUNDS);
                annotation { "Name" : "Rollers on pins", "Description" : "Model each pin as a core with a separate roller or bushing." }
                definition.rollers is boolean;
                if (definition.rollers)
                {
                    annotation { "Name" : "Ring pin core diameter" }
                    isLength(definition.ringCoreDiameter, CYCLOID_RING_CORE_BOUNDS);
                    annotation { "Name" : "Output pin core diameter" }
                    isLength(definition.outputCoreDiameter, CYCLOID_OUTPUT_CORE_BOUNDS);
                }
            }
        }

        annotation { "Name" : "Input angle", "Description" : "Turns the eccentric to inspect the mesh. The output turns back by this angle / ratio." }
        isAngle(definition.inputAngle, CYCLOID_ANGLE_BOUNDS);
        annotation { "Name" : "Variable prefix", "Default" : "cycloid" }
        definition.varPrefix is string;
    }
    {
        const m = cycloidModel(definition);
        const input = definition.inputAngle / radian;
        const pitch = definition.discThickness + definition.discGap;
        const stack = definition.discThickness + (definition.discCount - 1) * pitch;
        const ringCore = definition.rollers ? definition.ringCoreDiameter / millimeter / 2 : 0;
        const outputCore = definition.rollers ? definition.outputCoreDiameter / millimeter / 2 : 0;
        if (ringCore >= m.pinRadius || outputCore >= m.outputPinRadius)
            throw regenError("Pin core diameters must be smaller than the pin diameters.", ["ringCoreDiameter", "outputCoreDiameter"]);

        const lobe = cycloidLobe(m.r, m.p, m.e, m.n);
        for (var k = 0; k < definition.discCount; k += 1)
        {
            const discId = id + ("disc" ~ k);
            cycloidDisc(context, discId, m, lobe, input + k * PI, input, k * pitch, definition.discThickness);
            cycloidExpect(context, qCreatedBy(discId, EntityType.BODY), 1, "cycloid disc");
            cycloidName(context, qCreatedBy(discId, EntityType.BODY), "Cycloid disc " ~ (k + 1));
        }
        if (definition.makeShaft)
            cycloidShaft(context, id + "shaft", definition, m, input, stack);
        if (definition.makePins)
        {
            cycloidPinSet(context, id + "ring", m.n, m.ringRadius, 0, m.pinRadius, ringCore, stack, definition.ringOverhang, "Ring");
            cycloidPinSet(context, id + "output", m.holes, m.outputRadius, m.holePhase - input / m.z, m.outputPinRadius,
                outputCore, stack, definition.outputOverhang, "Output");
        }
        if (!isQueryEmpty(context, definition.location))
        {
            const place = evMateConnector(context, { "mateConnector" : definition.location });
            opTransform(context, id + "place", {
                    "bodies" : qCreatedBy(id, EntityType.BODY), "transform" : toWorld(place) });
        }
        cycloidReport(context, id, definition, m);
    }, { "location" : qNothing(), "ratio" : 20, "pinCircleDiameter" : 62 * millimeter, "ringPinDiameter" : 5 * millimeter,
         "eccentricityFrom" : CycloidEccentricity.LENGTH, "eccentricity" : 1 * millimeter, "coefficient" : 0.65,
         "discCount" : 2, "discThickness" : 13 * millimeter, "discGap" : 0.5 * millimeter, "boreDiameter" : 24 * millimeter,
         "outputPinCount" : 8, "outputCircleDiameter" : 40 * millimeter, "outputPinDiameter" : 8 * millimeter,
         "pinCircleReduction" : 0.03 * millimeter, "profileOffset" : 0 * millimeter, "holeClearance" : 0.05 * millimeter,
         "makeShaft" : true, "journalDiameter" : 18 * millimeter, "shaftDiameter" : 15 * millimeter, "shaftBoreDiameter" : 0 * millimeter,
         "inputExtension" : 10 * millimeter, "farExtension" : 10 * millimeter,
         "makePins" : true, "ringOverhang" : 4 * millimeter, "outputOverhang" : 4 * millimeter,
         "rollers" : false, "ringCoreDiameter" : 3 * millimeter, "outputCoreDiameter" : 5 * millimeter,
         "inputAngle" : 0 * degree, "varPrefix" : "cycloid" });
