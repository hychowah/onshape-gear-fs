FeatureScript 3095;
import(path : "onshape/std/common.fs", version : "3095.0");

// Edit the files in featurescript/ and rebuild gear.fs with tools/build_featurescript.py.

// Enable temporarily to print worm-set stage times in FeatureScript notices.
const WORM_SET_TIMING = false;

function wormSetTimer(stage is string, begin is boolean)
{
    if (WORM_SET_TIMING)
    {
        if (begin)
            startTimer("Worm set: " ~ stage);
        else
            printTimer("Worm set: " ~ stage);
    }
}

/*
 * Gear workbench for Onshape.
 *
 * FeatureScript port of the FreeCAD Gear workbench (FCGear, freecad.gears).
 * Involute, rack, cycloid, lantern, crown, timing (GT and HTD),
 * hypocycloid, and planetary layout follow that workbench's geometry.
 * The Python checks in python/test_gear_math.py compare the same profiles
 * to pygears.
 * Legacy worm profiles and lead follow Getriebe.scad v2.3 by Dr Jörg Janssen
 * (janssen86). Upstream library license: CC BY-NC-SA.
 * https://www.thingiverse.com/thing:1604369
 *
 * Straight bevels use a developed back-cone involute approximation.
 * The tooth spaces taper toward the apex and are cut from a conical blank. A bevel set builds both gears on one apex: the pinion axis
 * is Z, and the gear axis is swung toward X by the shaft angle.
 *
 * GPL-3.0-or-later. Derived from https://github.com/looooo/freecad.gears
 * Full license: https://www.gnu.org/licenses/gpl-3.0.txt
 */

export enum GearType
{
    annotation { "Name" : "External involute" }
    EXTERNAL,
    annotation { "Name" : "Internal involute" }
    INTERNAL,
    annotation { "Name" : "Involute rack" }
    RACK,
    annotation { "Name" : "Rack and pinion" }
    RACK_PINION,
    annotation { "Name" : "Cycloid" }
    CYCLOID,
    annotation { "Name" : "Cycloid rack" }
    CYCLOID_RACK,
    annotation { "Name" : "Straight bevel" }
    BEVEL,
    annotation { "Name" : "Bevel set" }
    BEVEL_SET,
    annotation { "Name" : "Crown" }
    CROWN,
    annotation { "Name" : "Worm" }
    WORM,
    annotation { "Name" : "Worm set" }
    WORM_WHEEL,
    annotation { "Name" : "Timing pulley" }
    TIMING,
    annotation { "Name" : "Lantern" }
    LANTERN,
    annotation { "Name" : "Hypocycloid drive" }
    HYPOCYCLOID,
    annotation { "Name" : "Planetary" }
    PLANETARY
}

export enum WormSetSize
{
    annotation { "Name" : "Worm pitch diameter" }
    PITCH_DIAMETER,
    annotation { "Name" : "Axis distance" }
    AXIS_DISTANCE
}

export enum TimingProfile
{
    annotation { "Name" : "GT2" }
    GT2,
    annotation { "Name" : "GT3" }
    GT3,
    annotation { "Name" : "GT5" }
    GT5,
    annotation { "Name" : "GT8" }
    GT8,
    annotation { "Name" : "HTD 3 mm" }
    HTD3,
    annotation { "Name" : "HTD 5 mm" }
    HTD5,
    annotation { "Name" : "HTD 8 mm" }
    HTD8
}

const DEFAULT_SPUR_CUTTER_TIP_COEFFICIENT = 0.38;

const MODULE_BOUNDS = { (millimeter) : [0.1, 1, 30] } as LengthBoundSpec;
const WIDTH_BOUNDS = { (millimeter) : [0.2, 5, 500] } as LengthBoundSpec;
const TEETH_BOUNDS = { (unitless) : [4, 20, 300] } as IntegerBoundSpec;
const SHIFT_BOUNDS = { (unitless) : [-1.5, 0, 1.5] } as RealBoundSpec;
const CLEARANCE_BOUNDS = { (unitless) : [0, 0.25, 1] } as RealBoundSpec;
const HEAD_BOUNDS = { (unitless) : [-1, 0, 1] } as RealBoundSpec;
const GEAR_PRESSURE_ANGLE_BOUNDS = { (degree) : [5, 20, 45] } as AngleBoundSpec;
const HELIX_BOUNDS = { (degree) : [-60, 0, 60] } as AngleBoundSpec;
const POINT_BOUNDS = { (unitless) : [4, 12, 30] } as IntegerBoundSpec;
const MATE_BOUNDS = { (unitless) : [0, 0, 300] } as IntegerBoundSpec;

function fsSin(a is number) returns number { return sin(a * radian); }
function fsCos(a is number) returns number { return cos(a * radian); }
function fsTan(a is number) returns number { return tan(a * radian); }
function fsAtan(x is number) returns number { return atan(x) / radian; }
function fsAtan2(y is number, x is number) returns number { return atan2(y, x) / radian; }
function fsAcos(x is number) returns number
{
    const c = max(-1, min(1, x));
    return acos(c) / radian;
}
function fsAsin(x is number) returns number
{
    const c = max(-1, min(1, x));
    return asin(c) / radian;
}

function v2(x is number, y is number) returns Vector { return vector(x, y); }

function rot2(p is Vector, angle is number) returns Vector
{
    const c = fsCos(angle);
    const s = fsSin(angle);
    return vector(p[0] * c - p[1] * s, p[0] * s + p[1] * c);
}

function rotMany(pts is array, angle is number) returns array
{
    var out = [];
    for (var p in pts)
        out = append(out, rot2(p, angle));
    return out;
}

function reflectXMany(pts is array) returns array
{
    var out = [];
    for (var p in pts)
        out = append(out, vector(p[0], -p[1]));
    return out;
}

function dedupe2(pts is array) returns array
{
    if (size(pts) == 0)
        return pts;
    var out = [pts[0]];
    for (var i = 1; i < size(pts); i += 1)
    {
        if (squaredNorm(pts[i] - out[size(out) - 1]) > 1e-16)
            out = append(out, pts[i]);
    }
    return out;
}

function closeLoop(pts is array) returns array
{
    var out = dedupe2(pts);
    if (size(out) > 1 && squaredNorm(out[0] - out[size(out) - 1]) > 1e-16)
        out = append(out, out[0]);
    return out;
}

function linspace(a is number, b is number, n is number) returns array
{
    var out = [];
    const count = max(2, n);
    for (var i = 0; i < count; i += 1)
        out = append(out, a + (b - a) * i / (count - 1));
    return out;
}

function concatSkip(acc is array, extra is array) returns array
{
    var out = acc;
    const start = (size(acc) > 0 && size(extra) > 0 && squaredNorm(extra[0] - acc[size(acc) - 1]) < 1e-12) ? 1 : 0;
    for (var i = start; i < size(extra); i += 1)
        out = append(out, extra[i]);
    return out;
}

function gearFromTooth(tooth is array, teeth is number) returns array
{
    const step = 2 * PI / teeth;
    var chain = tooth;
    var acc = tooth;
    for (var k = 0; k < teeth - 1; k += 1)
    {
        chain = rotMany(chain, step);
        acc = concatSkip(acc, chain);
    }
    return closeLoop(acc);
}

function solveInvolute(target is number, guess is number) returns number
{
    var x = guess;
    for (var i = 0; i < 60; i += 1)
    {
        const fx = fsTan(x) - x - target;
        if (abs(fx) < 1e-10)
            return x;
        const dfx = 1 / fsCos(x) - 1;
        if (abs(dfx) < 1e-12)
            return x;
        x = x - fx / dfx / 2;
    }
    return x;
}

function externalCenter(module is number, alpha is number, z1 is number, z2 is number, x1 is number, x2 is number) returns number
{
    const target = (fsTan(alpha) - alpha) + 2 * fsTan(alpha) * (x1 + x2) / (z1 + z2);
    const alphaW = solveInvolute(target, alpha);
    return module * (z1 + z2) / 2 * fsCos(alpha) / fsCos(alphaW);
}

function internalCenter(module is number, alpha is number, zRing is number, zPinion is number, xRing is number, xPinion is number) returns number
{
    const delta = zRing - zPinion;
    const target = (fsTan(alpha) - alpha) + 2 * fsTan(alpha) * (xRing - xPinion) / delta;
    const alphaW = solveInvolute(target, alpha);
    return module * delta / 2 * fsCos(alpha) / fsCos(alphaW);
}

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

function involuteSize(module is number, teeth is number, alpha is number, shift is number, clearance is number, head is number, helix is number, fromTool is boolean) returns map
{
    var alphaT = alpha;
    var mt = module;
    var mn = module;
    if (fromTool)
    {
        alphaT = fsAtan(fsTan(alpha) / fsCos(helix));
        mt = module / fsCos(helix);
        mn = module;
    }
    const d = teeth * mt;
    const da = d + 2 * mn + 2 * (shift + head) * mn;
    const df = d - 2 * mn - 2 * clearance * mn + 2 * shift * mn;
    const dg = d * fsCos(alphaT);
    return { "mt" : mt, "mn" : mn, "alphaT" : alphaT, "d" : d, "da" : da, "df" : df, "dg" : dg };
}

function nearestJoin(involute is array, undercut is array) returns map
{
    var iout = 0;
    var jout = 0;
    var outmin = 1000;
    var ik = 0;
    for (var ii = 1; ii < size(involute); ii += 1)
    {
        const ip = involute[ii];
        const ri = norm(ip);
        var jk = 0;
        for (var jj = 1; jj < size(undercut); jj += 1)
        {
            const jp = undercut[jj];
            const dd = norm(ip - jp);
            if (dd < outmin && ri > norm(jp))
            {
                outmin = dd;
                iout = ik;
                jout = jk;
            }
            jk += 1;
        }
        ik += 1;
    }
    var u = [];
    for (var j = 0; j < jout; j += 1)
        u = append(u, undercut[j]);
    u = append(u, involute[iout]);
    var e = [];
    for (var i = iout; i < size(involute); i += 1)
        e = append(e, involute[i]);
    return { "u" : u, "e" : e };
}

function involuteTooth(module is number, teeth is number, alpha is number, shift is number, clearance is number, head is number, helix is number, backlash is number, fromTool is boolean, undercut is boolean, n is number) returns map
{
    const sz = involuteSize(module, teeth, alpha, shift, clearance, head, helix, fromTool);
    if (sz.da <= sz.dg)
        throw regenError("Tip circle is inside the base circle. Reduce the negative profile shift or the pressure angle.");
    if (sz.df <= 0)
        throw regenError("Root diameter is not positive.");
    const d = sz.d;
    const da = sz.da;
    const df = sz.df;
    const dg = sz.dg;
    const phipart = 2 * PI / teeth;
    const undercutEnd = sqrt(max(-(df * df) + da * da, 0)) / da;
    const underArg = (2 * ((sz.mt * PI) / 4 - (clearance * sz.mn + sz.mn) * fsTan(sz.alphaT))) / df;
    const undercutRot = -df / d * fsTan(fsAtan(underArg));
    const involuteEnd = sqrt(max(da * da - dg * dg, 0)) / dg;
    const pitchRoll = sqrt(max(-(dg * dg) + d * d, 0)) / dg;
    const involuteRot1 = pitchRoll - fsAtan(pitchRoll);
    const shiftTerm = fromTool ? shift * fsCos(helix) : shift;
    const involuteRot2 = (PI / 2 + 2 * shiftTerm * fsTan(sz.alphaT)) / teeth;
    const involuteRot = involuteRot1 + involuteRot2;
    const angBack = backlash / (d / 2);
    var involuteStart = 0;
    if (dg <= df)
        involuteStart = sqrt(max(df * df - dg * dg, 0)) / dg;

    var l1 = [];
    for (var psi in linspace(0, undercutEnd, n))
    {
        const ang = psi - (df * fsTan(psi)) / d;
        const rad = sqrt(df * df / 4 + (df * df * fsTan(psi) * fsTan(psi)) / 4);
        l1 = append(l1, v2(fsCos(ang) * rad, fsSin(ang) * rad));
    }
    l1 = rotMany(l1, -undercutRot - phipart / 2 + angBack / 2);

    var l2 = [];
    for (var phi in linspace(involuteStart, involuteEnd, n))
        l2 = append(l2, v2(dg / 2 * fsCos(phi) + phi * dg / 2 * fsSin(phi), dg / 2 * fsSin(phi) - phi * dg / 2 * fsCos(phi)));
    l2 = rotMany(l2, -involuteRot + angBack / 2);

    var u1 = [];
    var e1 = l2;
    if (undercut)
    {
        const joined = nearestJoin(l2, l1);
        u1 = joined.u;
        e1 = joined.e;
    }
    else if (dg > df)
    {
        const p0 = l2[0];
        const nrm = norm(p0);
        u1 = [p0 * df / (nrm * 2), p0];
    }

    const e2 = reversePts(reflectXMany(e1));
    var chain = [];
    if (size(u1) == 0)
        chain = concatSkip(e1, e2);
    else
    {
        const u2 = reversePts(reflectXMany(u1));
        chain = concatSkip(concatSkip(u1, e1), e2);
        chain = concatSkip(chain, u2);
    }
    return { "tooth" : dedupe2(chain), "size" : sz };
}

function reversePts(pts is array) returns array
{
    var out = [];
    for (var i = size(pts) - 1; i >= 0; i -= 1)
        out = append(out, pts[i]);
    return out;
}

function involuteProfile(module is number, teeth is number, alpha is number, shift is number, clearance is number, head is number, helix is number, backlash is number, fromTool is boolean, undercut is boolean, n is number) returns map
{
    const tooth = involuteTooth(module, teeth, alpha, shift, clearance, head, helix, backlash, fromTool, undercut, n);
    return { "pts" : gearFromTooth(tooth.tooth, teeth), "size" : tooth.size,
        "spur" : { "size" : tooth.size, "teeth" : teeth, "shift" : shift,
            "clearance" : clearance, "backlash" : backlash, "undercut" : undercut,
            "shiftTerm" : fromTool ? shift * fsCos(helix) : shift } };
}

function buildInvoluteGear(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const internal = definition.gearType == GearType.INTERNAL;
    const module = mm(definition.module);
    const teeth = definition.numTeeth;
    const alpha = definition.pressureAngle / radian;
    const helix = definition.helixAngle / radian;
    const clearance = internal ? definition.head : definition.clearance;
    const head = internal ? definition.clearance : definition.head;
    const backlash = mm(definition.backlash) * (internal ? -1 : 1);
    var doUndercut = false;
    if (!internal)
        doUndercut = definition.undercut;
    var built = involuteProfile(module, teeth, alpha, definition.shift, clearance, head, helix, backlash, definition.fromTool, doUndercut, definition.flankPoints);
    if (doUndercut && helix == 0 && definition.cutterTipCoefficient is number)
        built.spur.cutterTip = module * definition.cutterTipCoefficient;
    const pitchR = built.size.d / 2;
    var circles = [];
    if (internal)
    {
        const outerR = pitchR + mm(definition.thickness);
        var maxR = 0;
        for (var p in built.pts)
            maxR = max(maxR, norm(p));
        if (maxR >= outerR - 0.01)
            throw regenError("Rim thickness does not clear the teeth. Increase thickness.");
        circles = append(circles, { "center" : v2(0, 0), "radius" : outerR });
    }
    if (definition.axleHole)
    {
        const holeR = mm(definition.axleDiameter) / 2;
        const limitR = internal ? pitchR * 0.5 : built.size.df / 2;
        if (holeR >= limitR)
            throw regenError("Axle hole does not fit inside the gear.");
        circles = append(circles, { "center" : v2(0, 0), "radius" : holeR });
    }
    const twist = twistOf(mm(definition.height), helix, pitchR);
    var stations = involuteStations(built, mm(definition.height), twist, definition.doubleHelix, zSign, teeth);
    if (!internal && definition.toothRunout == true)
    {
        if (helix != 0)
            throw regenError("Tooth runout requires straight teeth. Set the helix angle to zero.", ["helixAngle", "toothRunout"]);
        stations[0].runout = { "length" : definition.runoutLength, "shaft" : definition.plainShaftLength };
    }
    const body = makeSolid(context, id + "gear", stations, circles, place, internal ? "Internal gear" : "Involute gear");
    if (internal)
        cutRingEndChamfers(context, id + "ringChamfers", body, place, zSign, circles[0].radius, built.size.df / 2, definition);
    else if (definition.endChamfers == true)
        cutGearEndChamfers(context, id + "endChamfers", body, place, zSign, built.size.da / 2, definition);
    setVariable(context, prefix ~ "PitchDiameter", built.size.d * millimeter);
    setVariable(context, prefix ~ "TipDiameter", (internal ? built.size.df : built.size.da) * millimeter);
    setVariable(context, prefix ~ "RootDiameter", (internal ? built.size.da : built.size.df) * millimeter);
    if (definition.mateTeeth > 0)
    {
        if (internal && definition.mateTeeth >= teeth)
            throw regenError("The mating pinion needs fewer teeth than the ring.");
        const center = internal
            ? internalCenter(module, alpha, teeth, definition.mateTeeth, definition.shift, definition.mateShift)
            : externalCenter(module, alpha, teeth, definition.mateTeeth, definition.shift, definition.mateShift);
        setVariable(context, prefix ~ "CenterDistance", center * millimeter);
        opMateConnector(context, id + "mate", {
                "coordSystem" : coordSystem(place.origin + place.xAxis * center * millimeter, place.xAxis, place.zAxis),
                "owner" : body
            });
    }
}

// Spur flanks use equations directly, independently of Points per flank.
// Squared involute roll parameter gives a regular tangent at the base circle.
function spurEquation(curve is map, t is number) returns map
{
    const r = curve.radius;
    if (curve.kind == "involute")
    {
        const roll = sqrt(max(0, t));
        return { "point" : rot2(r * v2(fsCos(roll) + roll * fsSin(roll), fsSin(roll) - roll * fsCos(roll)), curve.rotation),
            "derivative" : rot2(r / 2 * v2(fsCos(roll), fsSin(roll)), curve.rotation) };
    }
    if (curve.kind == "roundedRack")
    {
        // Parameter t is the angle of the outward normal on the cutter arc.
        const travel = curve.depth * fsTan(t);
        const speed = curve.depth / (fsCos(t) ^ 2);
        const local = v2(r - curve.tip * fsCos(t), travel + curve.tip * fsSin(t));
        const tangent = v2(curve.tip * fsSin(t), speed + curve.tip * fsCos(t));
        const turn = curve.rotation - travel / curve.pitch;
        return { "point" : rot2(local, turn),
            "derivative" : rot2(tangent + v2(local[1], -local[0]) * speed / curve.pitch, turn) };
    }
    const k = curve.ratio;
    return { "point" : rot2(r * v2(1, t), curve.rotation - k * t),
        "derivative" : rot2(r * v2(k * t, 1 - k), curve.rotation - k * t) };
}

function spurBezier(controls is array, t is number) returns Vector
{
    var points = controls;
    while (size(points) > 1)
    {
        var next = [];
        for (var i = 0; i < size(points) - 1; i += 1)
            next = append(next, (1 - t) * points[i] + t * points[i + 1]);
        points = next;
    }
    return points[0];
}

// Seven interior checks plus a factor-of-two margin; dense independent
// numerical checks cover the accepted spans in python/test_spur_profile.py.
function fitSpurEquation(curve is map, tolerance is number) returns array
{
    var pending = [{ "a" : curve.start, "b" : curve.end, "depth" : 0 }];
    var spans = [];
    while (size(pending) > 0)
    {
        const interval = pending[size(pending) - 1];
        pending = resize(pending, size(pending) - 1);
        const a = interval.a;
        const b = interval.b;
        const p = spurEquation(curve, a);
        const q = spurEquation(curve, b);
        const controls = [p.point, p.point + p.derivative * (b - a) / 3,
            q.point - q.derivative * (b - a) / 3, q.point];
        var error = 0;
        for (var t in [0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875])
            error = max(error, norm(spurBezier(controls, t) - spurEquation(curve, a + (b - a) * t).point));
        if (error <= tolerance / 2)
            spans = append(spans, { "kind" : "bezier", "controls" : controls,
                "equation" : curve, "start" : a, "end" : b, "mirror" : false });
        else
        {
            if (interval.depth >= 24)
                throw regenError("Cannot approximate the spur tooth within tolerance.");
            const mid = (a + b) / 2;
            pending = append(pending, { "a" : mid, "b" : b, "depth" : interval.depth + 1 });
            pending = append(pending, { "a" : a, "b" : mid, "depth" : interval.depth + 1 });
        }
    }
    return spans;
}

function spurRootDifference(radius is number, root is map, involute is map) returns number
{
    const t = sqrt(max(0, (radius / root.radius) ^ 2 - 1));
    const roll = sqrt(max(0, (radius / involute.radius) ^ 2 - 1));
    return fsAtan(t) - root.ratio * t + root.rotation - (roll - fsAtan(roll) + involute.rotation);
}

// Roll a rounded rack tip against the blank. In the translating rack frame,
// its circular corner is tangent to the flat tip and the pressure-angle flank.
function roundedRackRoot(p is map, tip is number, involute is map) returns map
{
    const sz = p.size;
    const pitch = sz.d / 2;
    const rf = sz.df / 2;
    const alpha = sz.alphaT;
    const depth = pitch - rf - tip;
    const setback = tip * (1 - fsSin(alpha)) / fsCos(alpha);
    const landHalf = PI * sz.mn / 4 - (1 + p.clearance) * sz.mn * fsTan(alpha) - setback;
    if (depth <= 0 || landHalf <= 0)
        throw regenError("Cutter tip radius exceeds the available depth or cutter tip land.");
    var root = { "kind" : "roundedRack", "radius" : rf + tip, "tip" : tip,
        "depth" : depth, "pitch" : pitch, "start" : 0, "end" : PI / 2 - alpha,
        "rotation" : -PI / p.teeth + landHalf / pitch + p.backlash / (2 * pitch) };
    const flankDepth = pitch - rf - tip * (1 - fsSin(alpha));
    if (flankDepth > pitch * fsSin(alpha) ^ 2)
    {
        // The tangency lies on the returning involute. Start at the base
        // circle and find the intersection with the positive-roll flank.
        var lo = 0;
        var hi = root.end;
        for (var i = 0; i < 55; i += 1)
        {
            const mid = (lo + hi) / 2;
            if (norm(spurEquation(root, mid).point) < involute.radius)
                lo = mid;
            else
                hi = mid;
        }
        lo = hi;
        hi = root.end;
        for (var i = 0; i < 55; i += 1)
        {
            const mid = (lo + hi) / 2;
            const pt = spurEquation(root, mid).point;
            const roll = sqrt(max(0, (norm(pt) / involute.radius) ^ 2 - 1));
            if (fsAtan2(pt[1], pt[0]) > involute.rotation + roll - fsAtan(roll))
                lo = mid;
            else
                hi = mid;
        }
        root.end = (lo + hi) / 2;
    }
    return root;
}

function smoothSpurCell(p is map) returns array
{
    const sz = p.size;
    const rp = sz.d / 2;
    const rb = sz.dg / 2;
    const rf = sz.df / 2;
    const ra = sz.da / 2;
    if (rf <= 0 || ra <= max(rb, rf))
        throw regenError("Root, tip and base circles do not leave a working involute.");
    const alpha = sz.alphaT;
    const pitchRoll = sqrt(max(0, (rp / rb) ^ 2 - 1));
    const angle = -(pitchRoll - fsAtan(pitchRoll) + (PI / 2 + 2 * p.shiftTerm * fsTan(alpha)) / p.teeth) + p.backlash / (2 * rp);
    var involute = { "kind" : "involute", "radius" : rb, "rotation" : angle,
        "start" : max(0, (rf / rb) ^ 2 - 1), "end" : (ra / rb) ^ 2 - 1 };
    const tolerance = min(0.0005, sz.mn * 0.0005);
    var left = [];
    const h = rp - rf;
    if (p.undercut && p.cutterTip is number && p.cutterTip > 0)
    {
        const root = roundedRackRoot(p, p.cutterTip, involute);
        const join = spurEquation(root, root.end).point;
        if (norm(join) >= ra - 1e-9)
            throw regenError("Undercut removes the working involute. Increase teeth or profile shift.");
        involute.start = max(0, (norm(join) / rb) ^ 2 - 1);
        if (norm(join - spurEquation(involute, involute.start).point) > 1e-9 * sz.mn)
            throw regenError("Rounded rack root does not meet the working involute.");
        left = fitSpurEquation(root, tolerance);
        left[size(left) - 1].controls[3] = spurEquation(involute, involute.start).point;
    }
    else if (p.undercut && h > 0)
    {
        // Trajectory of the sharp rack-cutter corner, in the gear frame.
        const rootAngle = -PI / (2 * p.teeth) - (1 + p.clearance) * sz.mn * fsTan(alpha) / rp + p.backlash / (2 * rp);
        var root = { "kind" : "trochoid", "radius" : rf, "ratio" : rf / rp, "rotation" : rootAngle, "start" : 0 };
        const signedRoll = (rp * fsSin(alpha) - h / fsSin(alpha)) / rb;
        var joinR;
        if (signedRoll >= 0)
            // A tangency does not change sign, so use its analytic location.
            joinR = sqrt(rb * rb + (rb * signedRoll) ^ 2);
        else
        {
            var lo = max(rf, rb);
            var hi = ra;
            if (spurRootDifference(lo, root, involute) < -1e-10 || spurRootDifference(hi, root, involute) >= 0)
                throw regenError("Undercut removes the working involute. Increase teeth or profile shift.");
            for (var i = 0; i < 60; i += 1)
            {
                const mid = (lo + hi) / 2;
                if (spurRootDifference(mid, root, involute) > 0)
                    lo = mid;
                else
                    hi = mid;
            }
            joinR = (lo + hi) / 2;
        }
        if (joinR >= ra - 1e-9)
            throw regenError("Undercut removes the working involute. Increase teeth or profile shift.");
        involute.start = max(0, (joinR / rb) ^ 2 - 1);
        root.end = sqrt(max(0, (joinR / rf) ^ 2 - 1));
        if (root.end > 1e-10)
        {
            left = fitSpurEquation(root, tolerance);
            // Give the sketch exactly coincident endpoints at the join.
            left[size(left) - 1].controls[3] = spurEquation(involute, involute.start).point;
        }
    }
    else if (rf < rb)
    {
        const base = spurEquation(involute, 0).point;
        left = append(left, { "kind" : "line", "controls" : [base * rf / rb, base] });
    }
    var fillet;
    if (p.ringRootFillet is number && p.ringRootFillet > 0)
    {
        fillet = planetaryRingFillet(involute, ra, p.ringRootFillet);
        involute.end = fillet.rollSquared;
    }
    left = concatenateArrays(left, fitSpurEquation(involute, tolerance));
    const tip = left[size(left) - 1].controls[3];
    const first = left[0].controls[0];
    const tipAngle = fillet is map ? fillet.landAngle : fsAtan2(tip[1], tip[0]);
    const rootAngle = fsAtan2(first[1], first[0]);
    const step = 2 * PI / p.teeth;
    if (!(tipAngle > -step / 2 && tipAngle < -1e-10 && rootAngle > -step / 2 && rootAngle < tipAngle))
        throw regenError("Tooth tips or adjacent root transitions overlap. Adjust shift, addendum or backlash.");
    var cell = left;
    if (fillet is map)
        cell = append(cell, fillet);
    cell = append(cell, { "kind" : "arc", "role" : "tipLand", "radius" : ra, "start" : tipAngle, "span" : -2 * tipAngle });
    if (fillet is map)
        cell = append(cell, { "kind" : "arc", "radius" : fillet.radius,
                "center" : v2(fillet.center[0], -fillet.center[1]), "start" : -fillet.landAngle, "span" : fillet.span });
    for (var i = size(left) - 1; i >= 0; i -= 1)
    {
        var reflected = { "kind" : left[i].kind, "controls" : reflectXMany(reversePts(left[i].controls)) };
        if (left[i].equation is map)
        {
            reflected.equation = left[i].equation;
            reflected.start = left[i].end;
            reflected.end = left[i].start;
            reflected.mirror = true;
        }
        cell = append(cell, reflected);
    }
    cell = append(cell, { "kind" : "arc", "radius" : rf, "start" : -rootAngle, "span" : step + 2 * rootAngle });
    return cell;
}

function sketchSpurCurve(sk is Sketch, name is string, curve is map, rotation is number)
{
    if (curve.kind == "arc")
    {
        const arc = curve.arc;
        var points = [];
        for (var t in [0, 0.5, 1])
            points = append(points, rot2(helicalCurveEquation(arc, t).point, rotation) * millimeter);
        skArc(sk, name, { "start" : points[0], "mid" : points[1], "end" : points[2] });
    }
    else if (curve.kind == "line")
    {
        skLineSegment(sk, name, {
            "start" : rot2(curve.controls[0], rotation) * millimeter,
            "end" : rot2(curve.controls[1], rotation) * millimeter });
    }
    else
    {
        var points = [];
        for (var pt in curve.samples)
            points = append(points, rot2(pt, rotation) * millimeter);
        skFitSpline(sk, name, {
            "points" : points, "parameters" : curve.parameters,
            "startDerivative" : rot2(curve.startDerivative, rotation) * millimeter,
            "endDerivative" : rot2(curve.endDerivative, rotation) * millimeter });
    }
}

function commitSpurProfile(context is Context, id is Id, p is map, circles is array, z is ValueWithUnits, angle is number)
{
    // Share the merged flank definitions with helicals. One sketch entity
    // per flank is essential: separate Bezier entities extrude into seams.
    const cell = involuteSmoothCurves(p);
    const sk = newSketchOnPlane(context, id, {
        "sketchPlane" : plane(vector(0 * meter, 0 * meter, z), vector(0, 0, 1), vector(fsCos(angle), fsSin(angle), 0)) });
    for (var k = 0; k < p.teeth; k += 1)
    {
        const rotation = 2 * PI * k / p.teeth;
        for (var c = 0; c < size(cell); c += 1)
        {
            const curve = cell[c];
            const name = "t" ~ k ~ "c" ~ c;
            sketchSpurCurve(sk, name, curve, rotation);
        }
    }
    var internal = false;
    for (var circle in circles)
        if (norm(circle.center) < 1e-10 && circle.radius > p.size.da / 2)
            internal = true;
    for (var i = 0; i < size(circles); i += 1)
    {
        // An axle hole inside an internal gear's existing opening adds no cut.
        if (internal && norm(circles[i].center) + circles[i].radius < p.size.df / 2)
            continue;
        skCircle(sk, "c" ~ i, { "center" : circles[i].center * millimeter, "radius" : circles[i].radius * millimeter });
    }
    skSolve(sk);
}

function involuteStations(built is map, height is number, twist is number, doubleHelix is boolean, zSign is number, teeth is number) returns array
{
    var stations = helicalStations(built.pts, height, twist, doubleHelix, zSign, teeth);
    stations[0].spur = built.spur;
    return stations;
}

// One tooth space centered on the sketch X axis. The two flanks belong to
// neighboring teeth. The three closing lines lie outside the shaft blank.
function spurRunoutSpace(context is Context, id is Id, p is map, radial is Vector) returns Query
{
    const sk = newSketchOnPlane(context, id, {
            "sketchPlane" : plane(vector(0, 0, 0) * meter, vector(0, 0, 1), radial) });
    const halfPitch = PI / p.teeth;
    const cell = involuteSmoothCurves(p);
    var rotation = halfPitch;
    for (var i = 0; i < size(cell); i += 1)
    {
        const curve = cell[i];
        if (curve.kind == "arc" && curve.arc.role == "tipLand")
        {
            // Replace the tip land with a closure across
            // its two tip corners, then draw the neighboring tooth's flank.
            const corner = rot2(v2(curve.arc.radius, 0), halfPitch + curve.arc.start) * millimeter;
            const roof = (curve.arc.radius + p.size.mn) * millimeter;
            skLineSegment(sk, "upper", { "start" : corner, "end" : vector(roof, corner[1]) });
            skLineSegment(sk, "roof", { "start" : vector(roof, corner[1]), "end" : vector(roof, -corner[1]) });
            skLineSegment(sk, "lower", { "start" : vector(roof, -corner[1]), "end" : vector(corner[0], -corner[1]) });
            rotation = -halfPitch;
        }
        else
            sketchSpurCurve(sk, "c" ~ i, curve, rotation);
    }
    skSolve(sk);
    return qSketchRegion(id, true);
}

// Find the radial translation that clears the outside cylinder, including
// the edges of the root land. Measuring from the opposite translated origin
// is equivalent to translating the entire face. Its sector is within ±pi/N.
function spurRunoutTravel(context is Context, space is Query, radial is Vector, p is map) returns ValueWithUnits
{
    const tip = p.size.da / 2 * millimeter;
    var travel = (p.size.da - p.size.df) / 2 * millimeter;
    const minSlope = fsCos(PI / p.teeth);
    for (var i = 0; i < 32; i += 1)
    {
        const nearest = evDistance(context, { "side0" : -radial * travel, "side1" : space });
        const remaining = tip - nearest.distance;
        if (remaining <= 1e-7 * millimeter)
            return travel + max(0 * millimeter, remaining) / minSlope;
        // Translating by the shortfall cannot move any point past the tip
        // circle by more than that shortfall; converge from inside.
        travel += remaining;
    }
    throw regenError("Could not resolve the end of the tooth runout.", ["runoutLength"]);
}

// Form-relief model: keep the transverse cutter fixed in orientation.
// Its radial withdrawal is quadratic in axial distance and starts tangent
// to the straight teeth. The shaft blank keeps its identity and through-bore.
function spurRunoutSolid(context is Context, id is Id, st is map, circles is array)
{
    const p = st.spur;
    const zSign = st.depth > 0 * meter ? 1 : -1;
    const zDir = vector(0, 0, zSign);
    const halfPitch = PI / p.teeth;
    const radial = vector(fsCos(halfPitch), fsSin(halfPitch), 0);
    const space = spurRunoutSpace(context, id + "space", p, radial);
    const travel = spurRunoutTravel(context, space, radial, p);
    const width = abs(st.depth);
    const length = st.runout.length;
    // Start inside the tool section for shifted gears as well.
    const pathRadius = (p.size.df + p.size.da) / 4 * millimeter;
    const pathId = id + "path";
    const path = newSketchOnPlane(context, pathId, {
            "sketchPlane" : plane(vector(0, 0, 0) * meter, cross(radial, zDir), radial) });
    skLineSegment(path, "fullDepth", { "start" : vector(pathRadius, 0 * meter),
            "end" : vector(pathRadius, width) });
    // Continue the same parabola outside the blank so the cut has no end
    // cap coincident with the shaft end when plain shaft length is zero.
    const overrun = 1.05;
    skBezier(path, "withdraw", { "points" : [vector(pathRadius, width),
            vector(pathRadius, width + length * overrun / 2),
            vector(pathRadius + travel * overrun ^ 2, width + length * overrun)] });
    skSolve(path);
    opSweep(context, id + "cutter", { "profiles" : space, "path" : qCreatedBy(pathId, EntityType.EDGE),
            "keepProfileOrientation" : true });
    opDeleteBodies(context, id + "delToolSketches", { "entities" : qUnion([
            qCreatedBy(id + "space", EntityType.BODY), qCreatedBy(pathId, EntityType.BODY)]) });

    var transforms = [];
    var names = [];
    const axis = line(vector(0, 0, 0) * meter, vector(0, 0, 1));
    for (var k = 1; k < p.teeth; k += 1)
    {
        transforms = append(transforms, rotationAround(axis, 2 * halfPitch * k * radian));
        names = append(names, "t" ~ k);
    }
    const cutter = qCreatedBy(id + "cutter", EntityType.BODY);
    opPattern(context, id + "spaces", { "entities" : cutter, "transforms" : transforms, "instanceNames" : names });
    commitProfile(context, id + "sk", [], append(circles, { "center" : v2(0, 0), "radius" : p.size.da / 2 }), 0 * meter, 0);
    opExtrude(context, id + "solid", { "entities" : qSketchRegion(id + "sk", true), "direction" : zDir,
            "endBound" : BoundingType.BLIND, "endDepth" : width + length + st.runout.shaft });
    opDeleteBodies(context, id + "delsk", { "entities" : qCreatedBy(id + "sk", EntityType.BODY) });
    const body = qBodyType(qCreatedBy(id + "solid", EntityType.BODY), BodyType.SOLID);
    opBoolean(context, id + "cutSpaces", { "targets" : body, "operationType" : BooleanOperationType.SUBTRACTION,
            "tools" : qUnion([cutter, qCreatedBy(id + "spaces", EntityType.BODY)]) });
    if (size(evaluateQuery(context, body)) != 1)
        throw regenError("Spur tooth runout did not produce one solid.");
}

function involuteRack(module is number, teeth is number, alpha is number, thickness is number, helix is number, head is number, clearance is number, fromTool is boolean) returns array
{
    var alphaT = alpha;
    var m = module;
    var mn = module;
    if (fromTool)
    {
        alphaT = fsAtan(fsTan(alpha) / fsCos(helix));
        m = module / fsCos(helix);
        mn = module;
    }
    const pitch = m * PI;
    const a = (2 + head + clearance) * mn * fsTan(alphaT);
    const b = pitch / 4 - (1 + head) * mn * fsTan(alphaT);
    const tooth = [
            v2(-mn * (1 + clearance), -a - b),
            v2(mn * (1 + head), -b),
            v2(mn * (1 + head), b),
            v2(-mn * (1 + clearance), a + b)
        ];
    var pts = [];
    for (var i = 0; i < teeth; i += 1)
        for (var p in tooth)
            pts = append(pts, v2(p[0], p[1] + i * pitch));
    const ext1 = v2(pts[0][0], pts[0][1] + a + b - pitch / 2);
    const ext2 = v2(pts[size(pts) - 1][0], pts[size(pts) - 1][1] - (a + b - pitch / 2));
    var closed = [ext1, ext1];
    for (var p in pts)
        closed = append(closed, p);
    closed = append(closed, ext2);
    closed = append(closed, ext2);
    closed[0] = v2(closed[0][0] - thickness, closed[0][1]);
    closed[size(closed) - 1] = v2(closed[size(closed) - 1][0] - thickness, closed[size(closed) - 1][1]);
    closed = append(closed, closed[0]);
    return closed;
}

// Rack on the pitch line, pinion above it with a tooth space in the rack tooth.
function buildRackPinion(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const module = mm(definition.module);
    const pinionTeeth = definition.pinionTeeth;
    const rackTeeth = definition.rackTeeth;
    const alpha = definition.pressureAngle / radian;
    const helix = definition.helixAngle / radian;
    const shift = definition.pinionShift;
    const face = mm(definition.height);
    const fromTool = definition.fromTool;
    var pinionProfile = involuteProfile(module, pinionTeeth, alpha, shift, definition.clearance, definition.head, helix, 0, fromTool, definition.undercut, 12);
    if (helix == 0 && definition.cutterTipCoefficient is number)
        pinionProfile.spur.cutterTip = module * definition.cutterTipCoefficient;
    const pitchR = pinionProfile.size.d / 2;
    const centerX = pitchR + shift * module;
    const pitch = (fromTool ? module / fsCos(helix) : module) * PI;
    const meshY = (rackTeeth - 1) * pitch / 2;
    // Odd rack length puts a tooth on the centerline. Even length puts a space there.
    const rackTooth = (rackTeeth % 2) == 1;
    const pinionToothOnFarSide = (pinionTeeth % 2) == 0;
    const meshAngle = (rackTooth == pinionToothOnFarSide) ? PI / pinionTeeth : 0;
    var circles = [];
    if (definition.axleHole)
        circles = append(circles, { "center" : v2(0, 0), "radius" : mm(definition.axleDiameter) / 2 });
    const world = coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1));
    const rackPts = involuteRack(module, rackTeeth, alpha, mm(definition.thickness), helix, definition.head, definition.clearance, fromTool);
    const rackShift = definition.doubleHelix ? 0 : face * fsTan(helix);
    var rackStations = translatedStations(rackPts, face, rackShift, zSign);
    if (definition.doubleHelix && abs(helix) > 1e-6)
    {
        const half = face * fsTan(helix) / 2;
        rackStations = [];
        for (var t in [0, 0.5, 1])
        {
            const dy = t <= 0.5 ? t / 0.5 * half : half - (t - 0.5) / 0.5 * half;
            var moved = [];
            for (var p in rackPts)
                moved = append(moved, v2(p[0], p[1] + dy));
            rackStations = append(rackStations, { "pts" : moved, "z" : zSign * face * t * millimeter, "angle" : 0, "depth" : 0 * millimeter });
        }
    }
    const rack = makeSolid(context, id + "rack", rackStations, [], world, "Rack");
    // Negate the pinion twist so the tooth moves with the rack at the mesh.
    const pinionTwist = -twistOf(face, helix, pitchR);
    const pinionBody = makeSolid(context, id + "pin", involuteStations(pinionProfile, face, pinionTwist, definition.doubleHelix, zSign, pinionTeeth), circles, world, "Pinion");
    const spin = rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), meshAngle * radian);
    const slide = transform(vector(centerX, meshY, 0) * millimeter);
    opTransform(context, id + "mesh", {
            "bodies" : qUnion([pinionBody, qCreatedBy(id + "pin" + "mc", EntityType.BODY)]),
            "transform" : slide * spin
        });
    var xf = toWorld(place);
    opTransform(context, id + "place", {
            "bodies" : qUnion([
                        rack,
                        qCreatedBy(id + "rack" + "mc", EntityType.BODY),
                        pinionBody,
                        qCreatedBy(id + "pin" + "mc", EntityType.BODY)
                    ]),
            "transform" : xf
        });
    setVariable(context, prefix ~ "Pitch", pitch * millimeter);
    setVariable(context, prefix ~ "PinionPitchDiameter", pinionProfile.size.d * millimeter);
    setVariable(context, prefix ~ "CenterDistance", centerX * millimeter);
}

function buildInvoluteRack(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const module = mm(definition.module);
    const pts = involuteRack(module, definition.numTeeth, definition.pressureAngle / radian, mm(definition.thickness), definition.helixAngle / radian, definition.head, definition.clearance, definition.fromTool);
    const shift = mm(definition.height) * fsTan(definition.helixAngle / radian);
    var stations = translatedStations(pts, mm(definition.height), definition.doubleHelix ? 0 : shift, zSign);
    if (definition.doubleHelix && abs(definition.helixAngle / radian) > 1e-6)
    {
        const h = mm(definition.height);
        const half = h * fsTan(definition.helixAngle / radian) / 2;
        stations = [];
        for (var t in [0, 0.5, 1])
        {
            const dy = t <= 0.5 ? t / 0.5 * half : half - (t - 0.5) / 0.5 * half;
            var moved = [];
            for (var p in pts)
                moved = append(moved, v2(p[0], p[1] + dy));
            stations = append(stations, { "pts" : moved, "z" : zSign * h * t * millimeter, "angle" : 0, "depth" : 0 * millimeter });
        }
    }
    makeSolid(context, id + "gear", stations, [], place, "Involute rack");
    setVariable(context, prefix ~ "Pitch", (definition.fromTool ? module / fsCos(definition.helixAngle / radian) : module) * PI * millimeter);
}

function cycloidTooth(module is number, teeth is number, teethInner is number, teethOuter is number, clearance is number, backlash is number, head is number, n is number) returns array
{
    const d1 = teethInner * module;
    const d2 = teethOuter * module;
    const d = teeth * module;
    const da = d + 2 * (1 + head) * module;
    const di = d - 2 * (1 + clearance) * module;
    const tInner = -(d1 * fsAcos((2 * d1 * d1 - di * di - 2 * d1 * d + d * d) / (2 * d1 * (d1 - d))) / d);
    const tOuter = d2 * fsAcos((2 * d2 * d2 - da * da + 2 * d2 * d + d * d) / (2 * d2 * (d2 + d))) / d;
    var inner = [];
    for (var t in linspace(tInner, 0, n))
        inner = append(inner, v2((d - d1) * fsCos(t) / 2 + d1 / 2 * fsCos((d / d1 - 1) * t), (d - d1) * fsSin(t) / 2 - d1 / 2 * fsSin((d / d1 - 1) * t)));
    var outer = [];
    for (var t in linspace(0, tOuter, n))
        outer = append(outer, v2((d2 + d) * fsCos(t) / 2 - d2 * fsCos((1 + d / d2) * t) / 2, (d2 + d) * fsSin(t) / 2 - d2 * fsSin((1 + d / d2) * t) / 2));
    var pts1 = [];
    for (var i = 0; i < size(inner) - 2; i += 1)
        pts1 = append(pts1, inner[i]);
    for (var p in outer)
        pts1 = append(pts1, p);
    const angBack = backlash / (d / 2);
    pts1 = rotMany(pts1, -2 * PI / teeth / 4 + angBack / 2);
    return dedupe2(concatSkip(pts1, reversePts(reflectXMany(pts1))));
}

function cycloidRack(module is number, teeth is number, thickness is number, innerFactor is number, outerFactor is number, clearance is number, head is number, n is number) returns array
{
    const rI = innerFactor / 2 * module;
    const rO = outerFactor / 2 * module;
    const phiI = fsAcos(1 - module / rI * (1 + clearance));
    const phiO = fsAcos(1 - module / rO * (1 + head));
    const root = -(1 + clearance) * module;
    var samples = [];
    const innerPhis = linspace(phiI, 0, n);
    for (var i = 0; i < size(innerPhis) - 1; i += 1)
    {
        const phi = innerPhis[i];
        samples = append(samples, v2(rI * (fsCos(phi) - 1), rI * (fsSin(phi) - phi) - module * PI / 4));
    }
    for (var phi in linspace(0, phiO, n))
        samples = append(samples, v2(rO * (1 - fsCos(phi)), rO * (phi - fsSin(phi)) - module * PI / 4));
    var tooth = [v2(root, -module * PI / 2)];
    for (var p in samples)
        tooth = append(tooth, p);
    for (var p in reversePts(reflectXMany(samples)))
        tooth = append(tooth, p);
    tooth = append(tooth, v2(root, module * PI / 2));
    tooth = dedupe2(tooth);
    var all = [];
    for (var i = 0; i < teeth; i += 1)
    {
        var seg = [];
        for (var p in tooth)
            seg = append(seg, v2(p[0], p[1] + i * PI * module));
        all = concatSkip(all, seg);
    }
    const p0 = all[0];
    const p1 = all[size(all) - 1];
    all = append(all, v2(p1[0] - thickness, p1[1]));
    all = append(all, v2(p0[0] - thickness, p0[1]));
    return closeLoop(all);
}

function buildCycloidGear(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const module = mm(definition.module);
    const tooth = cycloidTooth(module, definition.numTeeth, definition.innerFactor, definition.outerFactor, definition.clearance, mm(definition.backlash), definition.head, definition.flankPoints);
    const pts = gearFromTooth(tooth, definition.numTeeth);
    const pitchR = module * definition.numTeeth / 2;
    var circles = definition.axleHole ? [{ "center" : v2(0, 0), "radius" : mm(definition.axleDiameter) / 2 }] : [];
    const twist = twistOf(mm(definition.height), definition.helixAngle / radian, pitchR);
    makeSolid(context, id + "gear", helicalStations(pts, mm(definition.height), twist, definition.doubleHelix, zSign, definition.numTeeth), circles, place, "Cycloid gear");
    setVariable(context, prefix ~ "PitchDiameter", pitchR * 2 * millimeter);
}

function buildCycloidRack(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number)
{
    const module = mm(definition.module);
    const pts = cycloidRack(module, definition.numTeeth, mm(definition.thickness), definition.innerFactor, definition.outerFactor, definition.clearance, definition.head, definition.flankPoints);
    const shift = mm(definition.height) * fsTan(definition.helixAngle / radian);
    makeSolid(context, id + "gear", translatedStations(pts, mm(definition.height), shift, zSign), [], place, "Cycloid rack");
}

function minorArc(center is Vector, a is Vector, b is Vector, n is number) returns array
{
    const ax = a[0] - center[0];
    const ay = a[1] - center[1];
    const bx = b[0] - center[0];
    const by = b[1] - center[1];
    var ra = fsAtan2(ay, ax);
    var rb = fsAtan2(by, bx);
    while (rb - ra > PI)
        rb -= 2 * PI;
    while (ra - rb > PI)
        ra -= 2 * PI;
    if (rb < ra && ra - rb > PI)
        rb += 2 * PI;
    const r = (sqrt(ax * ax + ay * ay) + sqrt(bx * bx + by * by)) / 2;
    var out = [];
    for (var t in linspace(ra, rb, max(3, n)))
        out = append(out, v2(center[0] + r * fsCos(t), center[1] + r * fsSin(t)));
    return out;
}

function arcThrough(center is Vector, start is Vector, mid is Vector, end is Vector, n is number) returns array
{
    const a = minorArc(center, start, mid, max(3, n / 2));
    const b = minorArc(center, mid, end, max(3, n / 2));
    return concatSkip(a, b);
}

function reflectAngle(p is Vector, angle is number) returns Vector
{
    const a = 2 * angle;
    const c = fsCos(a);
    const s = fsSin(a);
    return v2(p[0] * c + p[1] * (-s), p[0] * (-s) + p[1] * (-c));
}

function timingData(profile is TimingProfile) returns map
{
    if (profile == TimingProfile.GT2)
        return { "pitch" : 2, "u" : 0.254, "h" : 0.75, "r0" : 0.555, "r1" : 1.0, "rs" : 0.15, "offset" : 0.40 };
    if (profile == TimingProfile.GT3)
        return { "pitch" : 3, "u" : 0.381, "h" : 1.14, "r0" : 0.85, "r1" : 1.52, "rs" : 0.25, "offset" : 0.61 };
    if (profile == TimingProfile.GT5)
        return { "pitch" : 5, "u" : 0.5715, "h" : 1.93, "r0" : 1.44, "r1" : 2.57, "rs" : 0.416, "offset" : 1.03 };
    if (profile == TimingProfile.GT8)
        return { "pitch" : 8, "u" : 0.9144, "h" : 3.088, "r0" : 2.304, "r1" : 4.112, "rs" : 0.6656, "offset" : 1.648 };
    if (profile == TimingProfile.HTD3)
        return { "pitch" : 3, "u" : 0.381, "h" : 1.21, "r0" : 0.89, "r1" : 0.89, "rs" : 0.26, "offset" : 0 };
    if (profile == TimingProfile.HTD5)
        return { "pitch" : 5, "u" : 0.5715, "h" : 2.16, "r0" : 1.6, "r1" : 1.6, "rs" : 0.48, "offset" : 0 };
    return { "pitch" : 8, "u" : 0.686, "h" : 3.45, "r0" : 2.46, "r1" : 2.46, "rs" : 0.70, "offset" : 0 };
}

function timingTooth(profile is TimingProfile, teeth is number) returns map
{
    const data = timingData(profile);
    const pitch = data.pitch;
    const u = data.u;
    const h = data.h;
    const r12 = data.r0;
    const r23 = data.r1;
    const r34 = data.rs;
    const offset = data.offset;
    const n = 6;
    if (offset == 0)
    {
        const phi5 = PI / teeth;
        const rp = pitch * teeth / PI / 2 - u;
        const rootY = rp - h;
        const c0 = v2(0, rootY + r12);
        const big = r12 + r34;
        const small = rp - r34;
        const d = norm(c0);
        const a = (d * d + big * big - small * small) / (2 * d);
        const b = sqrt(max(big * big - a * a, 0));
        const toOrigin = -c0 / d;
        const perp = v2(-toOrigin[1], toOrigin[0]);
        const m34 = c0 + a * toOrigin - b * perp;
        const step = m34 - c0;
        const x2 = c0 + r12 * step / norm(step);
        const x4 = rp * m34 / norm(m34);
        const x6 = reflectAngle(x4, -phi5 - PI / 2);
        const xn2 = v2(-x2[0], x2[1]);
        const xn4 = v2(-x4[0], x4[1]);
        const mn34 = v2(-m34[0], m34[1]);
        var chain = minorArc(mn34, xn4, xn2, n);
        chain = concatSkip(chain, arcThrough(c0, xn2, v2(0, rootY), x2, n));
        chain = concatSkip(chain, minorArc(m34, x2, x4, n));
        chain = concatSkip(chain, minorArc(v2(0, 0), x4, x6, n));
        return { "tooth" : dedupe2(chain), "rp" : rp, "pitch" : pitch };
    }
    const phi12 = fsAtan(sqrt(1 / (((r12 - r23) / offset) * ((r12 - r23) / offset) - 1)));
    const rp = pitch * teeth / PI / 2;
    const r4 = rp - u;
    const m12 = v2(0, r4 - h + r12);
    const m23 = v2(offset, offset / fsTan(phi12) + m12[1]);
    const m23y = m23[1];
    const disc = -(m23y * m23y * m23y * m23y) - 2 * m23y * m23y * offset * offset + 2 * m23y * m23y * r4 * r4 - 4 * m23y * m23y * r4 * r34 + 2 * m23y * m23y * r23 * r23 + 4 * m23y * m23y * r23 * r34 + 4 * m23y * m23y * r34 * r34 - offset * offset * offset * offset + 2 * offset * offset * r4 * r4 - 4 * offset * offset * r4 * r34 + 2 * offset * offset * r23 * r23 + 4 * offset * offset * r23 * r34 + 4 * offset * offset * r34 * r34 - r4 * r4 * r4 * r4 + 4 * r4 * r4 * r4 * r34 + 2 * r4 * r4 * r23 * r23 + 4 * r4 * r4 * r23 * r34 - 4 * r4 * r4 * r34 * r34 - 4 * r4 * r23 * r23 * r34 - 8 * r4 * r23 * r34 * r34 - r23 * r23 * r23 * r23 - 4 * r23 * r23 * r23 * r34 - 4 * r23 * r23 * r34 * r34;
    const numer = -2 * offset * r4 + 2 * offset * r34 + sqrt(max(disc, 0));
    const denom = m23y * m23y + 2 * m23y * r4 - 2 * m23y * r34 + offset * offset + r4 * r4 - 2 * r4 * r34 - r23 * r23 - 2 * r23 * r34;
    const phi4 = 2 * fsAtan(numer / denom);
    const m34 = v2((r4 - r34) * -fsSin(phi4), (r4 - r34) * fsCos(phi4));
    const x2 = v2(-r12 * fsSin(phi12), m12[1] - r12 * fsCos(phi12));
    const x3 = m34 + r34 / (r34 + r23) * (m23 - m34);
    const x4 = v2(r4 * -fsSin(phi4), r4 * fsCos(phi4));
    const x6 = reflectAngle(x4, -PI / teeth - PI / 2);
    var chain = minorArc(v2(-m34[0], m34[1]), v2(-x4[0], x4[1]), v2(-x3[0], x3[1]), n);
    chain = concatSkip(chain, minorArc(v2(-m23[0], m23[1]), v2(-x3[0], x3[1]), v2(-x2[0], x2[1]), n));
    chain = concatSkip(chain, minorArc(m12, v2(-x2[0], x2[1]), x2, n));
    chain = concatSkip(chain, minorArc(m23, x2, x3, n));
    chain = concatSkip(chain, minorArc(m34, x3, x4, n));
    chain = concatSkip(chain, minorArc(v2(0, 0), x4, x6, n));
    return { "tooth" : dedupe2(chain), "rp" : rp, "pitch" : pitch };
}

function buildTimingPulley(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const built = timingTooth(definition.timingProfile, definition.numTeeth);
    const pts = gearFromTooth(built.tooth, definition.numTeeth);
    var circles = definition.axleHole ? [{ "center" : v2(0, 0), "radius" : mm(definition.axleDiameter) / 2 }] : [];
    makeSolid(context, id + "gear", [{ "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : zSign * definition.height }], circles, place, "Timing pulley");
    setVariable(context, prefix ~ "PitchDiameter", built.rp * 2 * millimeter);
    setVariable(context, prefix ~ "Pitch", built.pitch * millimeter);
}

function lanternPhiMin(r0 is number, bolt is number, phiMax is number) returns number
{
    var x = (phiMax + bolt / r0 * 4) / 5;
    for (var i = 0; i < 60; i += 1)
    {
        const fx = r0 * (x * x * r0 - 2 * x * r0 * fsSin(x) - 2 * x * bolt - 2 * r0 * fsCos(x) + 2 * r0 + 2 * bolt * fsSin(x));
        if (abs(fx) < 1e-9)
            return x;
        const dfx = 2 * r0 * (1 - fsCos(x)) * (x * r0 - bolt);
        if (abs(dfx) < 1e-12)
            return x;
        x = x - fx / dfx / 2;
    }
    return x;
}

function lanternTooth(module is number, teeth is number, bolt is number, head is number, n is number) returns array
{
    const r0 = module * teeth / 2;
    const rMax = r0 + bolt + head * module;
    const phiMax = (bolt + sqrt(max(rMax * rMax - r0 * r0, 0))) / r0;
    const phiMin = lanternPhiMin(r0, bolt, phiMax);
    var flank = [];
    for (var phi in linspace(phiMin, phiMax, n))
        flank = append(flank, v2(r0 * (fsCos(phi) + phi * fsSin(phi)) - bolt * fsSin(phi), r0 * (fsSin(phi) - phi * fsCos(phi)) + bolt * fsCos(phi)));
    const neg = reflectXMany(flank);
    var chain = neg;
    chain = append(chain, v2(r0 - bolt, 0));
    chain = concatSkip(chain, flank);
    const otherEnd = rot2(neg[size(neg) - 1], 2 * PI / teeth);
    chain = concatSkip(chain, minorArc(v2(0, 0), flank[size(flank) - 1], otherEnd, 6));
    return dedupe2(chain);
}

function buildLanternGear(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const module = mm(definition.module);
    const tooth = lanternTooth(module, definition.numTeeth, mm(definition.boltRadius), definition.head, 14);
    const pts = gearFromTooth(tooth, definition.numTeeth);
    var circles = definition.axleHole ? [{ "center" : v2(0, 0), "radius" : mm(definition.axleDiameter) / 2 }] : [];
    makeSolid(context, id + "gear", [{ "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : zSign * definition.height }], circles, place, "Lantern gear");
    setVariable(context, prefix ~ "PitchDiameter", module * definition.numTeeth * millimeter);
}

// OpenSCAD schnecke: Archimedean flanks in the transverse plane.
// Reference equations: Dr Jörg Janssen, Getriebe.scad v2.3 (2018-10-29).
// Module and diameter determine sin(lead angle), not tan(lead angle).
function wormLeadAngle(module is number, starts is number, diameter is number) returns number
{
    if (diameter <= module * starts)
        throw regenError("Worm pitch diameter must be greater than module times starts.");
    return fsAsin(module * starts / diameter);
}

function wormProfile(module is number, starts is number, diameter is number, alpha is number, clearance is number, head is number, standard is boolean) returns map
{
    const leadAngle = wormLeadAngle(module, starts, diameter);
    const root = diameter / 2 - (1 + clearance) * module;
    const tip = standard ? diameter / 2 + (1 + head) * module : root + (2 + head) * module;
    if (root <= 0.05)
        throw regenError("Worm root radius is not positive. Increase the pitch diameter or reduce the module.");
    const halfPitch = PI / starts;
    var flank = halfPitch * fsTan(alpha) * (2 + head) / 2;
    var fallStart = halfPitch;
    var phase = -(halfPitch + flank) / 2;
    if (standard)
    {
        // Straight axial flanks, normal pressure angle, and half-pitch thread
        // thickness at the reference cylinder. Keep unequal tip/root heights.
        const slope = 2 * fsTan(alpha) / (module * starts);
        flank = slope * (tip - root);
        phase = -halfPitch / 2 - slope * (diameter / 2 - root);
        fallStart = -2 * phase - flank;
    }
    if (flank <= 0 || fallStart <= flank + 1e-10 || fallStart + flank >= 2 * halfPitch - 1e-10)
        throw regenError("Pressure angle or addendum is too large for this worm profile.");
    // Center a tooth on +X, as for the other gears in this studio.
    return { "root" : root, "tip" : tip, "halfPitch" : halfPitch,
        "flank" : flank, "fallStart" : fallStart, "phase" : phase,
        "leadAngle" : leadAngle, "lead" : PI * diameter * fsTan(leadAngle) };
}

// The Hermite control grids below are assembled as cubic Bezier spans.
// Remove each redundant shared endpoint before sending them to the kernel:
// matching derivatives make it an interval-weighted average of its neighbors. Double
// interior knots then express C1 continuity directly, without C0 seams.
function wormSplineKnots(spans is number) returns array
{
    var knots = [0, 0, 0, 0];
    for (var i = 1; i < spans; i += 1)
        for (var j = 0; j < 2; j += 1)
            knots = append(knots, i / spans);
    for (var j = 0; j < 4; j += 1)
        knots = append(knots, 1);
    return knots;
}

function compactHermiteControls(controls is array) returns array
{
    var out = [];
    for (var i = 0; i < size(controls); i += 1)
        if (i == 0 || i == size(controls) - 1 || i % 3 != 0)
            out = append(out, controls[i]);
    return out;
}

function compactHermiteGrid(grid is array, compactU is boolean) returns array
{
    var out = [];
    for (var i = 0; i < size(grid); i += 1)
        if (!compactU || i == 0 || i == size(grid) - 1 || i % 3 != 0)
            out = append(out, compactHermiteControls(grid[i]));
    return out;
}

// C(u) = r(u) * [cos(theta(u)), sin(theta(u))], with linear r and theta.
// The same equation describes the two Archimedean flanks and the two arcs.
function wormSectionControls(r0 is number, r1 is number, theta0 is number, span is number, steps is number) returns array
{
    var out = [];
    const dr = r1 - r0;
    for (var i = 0; i < steps; i += 1)
    {
        const u0 = i / steps;
        const u1 = (i + 1) / steps;
        const a0 = theta0 + span * u0;
        const a1 = theta0 + span * u1;
        const ra = r0 + dr * u0;
        const rb = r0 + dr * u1;
        const p0 = v2(ra * fsCos(a0), ra * fsSin(a0));
        const p1 = v2(rb * fsCos(a1), rb * fsSin(a1));
        const d0 = v2(dr * fsCos(a0) - ra * span * fsSin(a0), dr * fsSin(a0) + ra * span * fsCos(a0));
        const d1 = v2(dr * fsCos(a1) - rb * span * fsSin(a1), dr * fsSin(a1) + rb * span * fsCos(a1));
        if (i == 0)
            out = append(out, p0);
        out = append(out, p0 + d0 / (3 * steps));
        out = append(out, p1 - d1 / (3 * steps));
        out = append(out, p1);
    }
    return out;
}

// Rotation and Z controls share the same parameter. Tensor multiplying these
// by the section controls produces S(u,v) = [R(omega*v) C(u), height*v].
// No sketches, cross-section lofts, or pitch-by-pitch Boolean unions.
function wormSurfaceSolid(context is Context, id is Id, profile is map, starts is number, height is number, hand is number) returns Query
{
    const twist = hand * 2 * PI * height / profile.lead;
    // Cubic Hermite error <= maximum fourth derivative / (384*n^4).
    // Budget 0.00025 mm to each parameter, below 0.001 mm combined error.
    const budget = 0.00025;
    const vSteps = max(1, ceil(abs(twist) * (profile.tip / (384 * budget)) ^ 0.25));
    if (vSteps > 1000)
        throw regenError("Worm has too many turns. Reduce its length or increase module or starts.");
    const rotation = wormSectionControls(1, 1, 0, twist, vSteps);
    var sheets = [];
    const angles = [0, profile.flank, profile.fallStart, profile.fallStart + profile.flank, 2 * profile.halfPitch];
    const radii = [profile.root, profile.tip, profile.tip, profile.root, profile.root];
    for (var k = 0; k < starts; k += 1)
    {
        for (var section = 0; section < 4; section += 1)
        {
            const span = angles[section + 1] - angles[section];
            const dr = radii[section + 1] - radii[section];
            const bound = profile.tip * span ^ 4 + 4 * abs(dr) * span ^ 3;
            const uSteps = max(1, ceil((bound / (384 * budget)) ^ 0.25));
            const curve = wormSectionControls(radii[section], radii[section + 1], profile.phase + 2 * profile.halfPitch * k + angles[section], span, uSteps);
            var grid = [];
            for (var c in curve)
            {
                var row = [];
                for (var j = 0; j < size(rotation); j += 1)
                {
                    const r = rotation[j];
                    row = append(row, vector(c[0] * r[0] - c[1] * r[1], c[0] * r[1] + c[1] * r[0], height * j / (3 * vSteps)) * millimeter);
                }
                grid = append(grid, row);
            }
            const sid = id + ("side" ~ k ~ "s" ~ section);
            opCreateBSplineSurface(context, sid, {
                    "bSplineSurface" : bSplineSurface({
                            "uDegree" : 3, "vDegree" : 3,
                            "isUPeriodic" : false, "isVPeriodic" : false,
                            "controlPoints" : controlPointMatrix(compactHermiteGrid(grid, true)),
                            "uKnots" : knotArray(wormSplineKnots(uSteps)),
                            "vKnots" : knotArray(wormSplineKnots(vSteps))
                        })
                });
            sheets = append(sheets, qCreatedBy(sid, EntityType.BODY));
        }
    }
    const sideBodies = qUnion(sheets);
    // These patches already share their entire boundary curves. Sew those
    // edges instead of asking opEnclose to intersect the many-turn surfaces.
    // UNION retains a tool body's identity; qCreatedBy on the Boolean itself
    // is not a reliable query for the surviving body.
    opBoolean(context, id + "sewSides", {
            "tools" : sideBodies,
            "operationType" : BooleanOperationType.UNION,
            "makeSolid" : false
        });
    if (size(evaluateQuery(context, qBodyType(sideBodies, BodyType.SHEET))) != 1)
        throw regenError("Worm side surfaces could not be joined into one shell.");
    const edges = qEdgeTopologyFilter(qOwnedByBody(sideBodies, EntityType.EDGE), EdgeTopology.ONE_SIDED);
    var rims = [];
    for (var end = 0; end < 2; end += 1)
    {
        const rim = qCoincidesWithPlane(edges, plane(vector(0, 0, end * height) * millimeter, vector(0, 0, 1)));
        if (isQueryEmpty(context, rim))
            throw regenError("Worm shell is missing an end boundary.");
        rims = append(rims, rim);
    }
    if (!isQueryEmpty(context, qSubtraction(edges, qUnion(rims))))
        throw regenError("Worm side surfaces contain an unjoined seam.");
    for (var end = 0; end < 2; end += 1)
    {
        const cid = id + ("cap" ~ end);
        opFillSurface(context, cid, {
                "edgesG0" : rims[end],
                "edgesG1" : qNothing(), "edgesG2" : qNothing(), "guideVertices" : qNothing()
            });
        sheets = append(sheets, qCreatedBy(cid, EntityType.BODY));
    }
    const joinedBodies = qUnion(sheets);
    opBoolean(context, id + "solid", {
            "tools" : joinedBodies,
            "operationType" : BooleanOperationType.UNION,
            "makeSolid" : true
        });
    const solid = qBodyType(joinedBodies, BodyType.SOLID);
    if (size(evaluateQuery(context, solid)) != 1 || !isQueryEmpty(context, qBodyType(joinedBodies, BodyType.SHEET)))
        throw regenError("Worm surfaces could not be closed into a single solid.");
    return solid;
}

function buildWorm(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string, height is number, diameter is number)
{
    const module = mm(definition.module);
    const starts = definition.wormStarts;
    const profile = wormProfile(module, starts, diameter, definition.pressureAngle / radian, definition.clearance, definition.head, definition.standardWorm == true);
    if (definition.axleHole && mm(definition.axleDiameter) / 2 >= profile.root)
        throw regenError("Axle hole does not fit inside the worm root.");
    const hand = definition.reversePitch ? -1 : 1;
    const body = wormSurfaceSolid(context, id + "core", profile, starts, height, hand);
    if (definition.axleHole)
    {
        const local = coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1));
        cutAxle(context, id + "bore", body, local, mm(definition.axleDiameter) / 2, height);
    }
    var xf = toWorld(place);
    if (zSign < 0)
        xf = xf * scaleNonuniformly(1, 1, -1, coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1)));
    opTransform(context, id + "move", { "bodies" : body, "transform" : xf });
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.NAME, "value" : "Worm" });
    opMateConnector(context, id + "mc", { "coordSystem" : place, "owner" : body });
    setVariable(context, prefix ~ "LeadAngle", profile.leadAngle * radian);
    setVariable(context, prefix ~ "PitchDiameter", diameter * millimeter);
}

// Conjugate wheel: envelope of the actual worm, not a tilted spur gear.
// Axes in the generating frame: worm Z, wheel X through (0,-center,0).
// q = -starts/teeth. The equation n.(v_worm-v_wheel)=0 gives contact Z.
function wheelContact(p is map, r is number, w is number, side is number) returns map
{
    const theta = -fsAcos(w / r);
    const b = (side == 0 ? 1 : -1) * p.flank / (p.tip - p.root);
    var a = p.phase + b * (r - p.root);
    if (side == 1)
        a += p.fallStart + p.flank;
    const den = -fsCos(theta) + r * fsSin(theta) * b;
    if (abs(den) < 1e-10)
        throw regenError("Singular worm-wheel contact. Reduce face width or increase worm diameter.");
    const z = (r / p.q + r * p.kappa * (r * fsSin(theta) + p.center)) / den;
    const phi = theta - a - p.kappa * z + PI / 2;
    return { "point" : wheelFramePoint(p, r, theta, z, phi), "z" : z, "phi" : phi };
}

function wheelFramePoint(p is map, r is number, theta is number, z is number, phi is number) returns Vector
{
    const psi = p.q * phi;
    const y = p.center + r * fsSin(theta);
    return vector(fsSin(psi) * y - fsCos(psi) * z, fsCos(psi) * y + fsSin(psi) * z, r * fsCos(theta));
}

function wheelTipEdge(p is map, w is number, side is number, z is number) returns Vector
{
    const theta = -fsAcos(w / p.tip);
    const a = p.phase + (side == 0 ? p.flank : p.fallStart);
    const phi = theta - a - p.kappa * z + PI / 2;
    return wheelFramePoint(p, p.tip, theta, z, phi);
}

function wheelSlice(p is map, w is number) returns map
{
    var top = [];
    var zTip = [];
    for (var side = 0; side < 2; side += 1)
    {
        const tip = wheelContact(p, p.tip, w, side);
        if (norm(v2(tip.point[0], tip.point[1])) >= p.outer)
            throw regenError("Wheel face or addendum leaves no usable contact flank. Reduce face width.");
        var hi = p.tip;
        var lo = p.root;
        var found = false;
        // First crossing from the tip selects the local branch before a pole.
        for (var i = 1; i <= 64; i += 1)
        {
            lo = p.tip + (p.root - p.tip) * i / 64;
            const at = wheelContact(p, lo, w, side).point;
            if (norm(v2(at[0], at[1])) >= p.outer)
            {
                found = true;
                break;
            }
            hi = lo;
        }
        if (!found)
            throw regenError("No contact flank reaches the wheel rim. Adjust addendum or worm diameter.");
        for (var i = 0; i < 45; i += 1)
        {
            const mid = (lo + hi) / 2;
            const at = wheelContact(p, mid, w, side).point;
            if (norm(v2(at[0], at[1])) >= p.outer)
                lo = mid;
            else
                hi = mid;
        }
        top = append(top, (lo + hi) / 2);
        zTip = append(zTip, tip.z);
    }
    const a = wheelContact(p, top[0], w, 0).point;
    const b = wheelContact(p, top[1], w, 1).point;
    const angles = [fsAtan2(a[1], a[0]), fsAtan2(b[1], b[0])];
    if (angles[0] - angles[1] <= 0 || angles[0] - angles[1] >= 2 * PI / p.teeth - 1e-5)
        throw regenError("Generated tooth spaces overlap. Reduce face width or addendum.");
    return { "top" : top, "zTip" : zTip, "angles" : angles };
}

// One tooth cell: two contact flanks, two tip-edge sweeps, root and top land.
function wheelEnvelopePoint(p is map, row is map, part is number, u is number, w is number) returns Vector
{
    var pt;
    if (part == 0)
        pt = wheelContact(p, row.top[0] + (p.tip - row.top[0]) * u, w, 0).point;
    else if (part == 1)
        pt = wheelTipEdge(p, w, 0, row.zTip[0] * (1 - u));
    else if (part == 2)
    {
        const a = wheelTipEdge(p, w, 0, 0);
        const b = wheelTipEdge(p, w, 1, 0);
        const theta = fsAtan2(a[1], a[0]) + (fsAtan2(b[1], b[0]) - fsAtan2(a[1], a[0])) * u;
        const rho = norm(v2(a[0], a[1]));
        pt = vector(rho * fsCos(theta), rho * fsSin(theta), w);
    }
    else if (part == 3)
        pt = wheelTipEdge(p, w, 1, row.zTip[1] * u);
    else if (part == 4)
        pt = wheelContact(p, p.tip + (row.top[1] - p.tip) * u, w, 1).point;
    else
    {
        const theta = row.angles[1] + (row.angles[0] - 2 * PI / p.teeth - row.angles[1]) * u;
        pt = vector(p.outer * fsCos(theta), p.outer * fsSin(theta), w);
    }
    return vector(p.hand * pt[0], pt[1], w);
}

function wheelEnvelopeGrid(p is map, part is number, steps is number, slices is array) returns array
{
    const eps = 1e-4;
    var nodes = [];
    for (var i = 0; i <= steps; i += 1)
    {
        const u = i / steps;
        var row = [];
        for (var j = 0; j <= steps; j += 1)
        {
            const w = p.face * (j / steps - 0.5);
            var value = [];
            var du = [];
            for (var k = 0; k < 3; k += 1)
            {
                const wk = w + (k - 1) * p.face * eps;
                value = append(value, wheelEnvelopePoint(p, slices[j][k], part, u, wk));
                du = append(du, (wheelEnvelopePoint(p, slices[j][k], part, u + eps, wk) - wheelEnvelopePoint(p, slices[j][k], part, u - eps, wk)) / (2 * eps));
            }
            row = append(row, { "p" : value[1], "du" : du[1], "dv" : (value[2] - value[0]) / (2 * eps), "mixed" : (du[2] - du[0]) / (2 * eps) });
        }
        nodes = append(nodes, row);
    }
    var grid = [];
    for (var i = 0; i <= 3 * steps; i += 1)
    {
        const ni = floor((i + 1) / 3);
        const ou = (i % 3 == 1 ? 1 : (i % 3 == 2 ? -1 : 0)) / (3 * steps);
        var row = [];
        for (var j = 0; j <= 3 * steps; j += 1)
        {
            const nj = floor((j + 1) / 3);
            const ov = (j % 3 == 1 ? 1 : (j % 3 == 2 ? -1 : 0)) / (3 * steps);
            const n = nodes[ni][nj];
            row = append(row, n.p + n.du * ou + n.dv * ov + n.mixed * ou * ov);
        }
        grid = append(grid, row);
    }
    return grid;
}

function fittedWheelEnvelope(p is map) returns map
{
    for (var steps in [4, 8, 16])
    {
        var slices = [];
        var mids = [];
        for (var j = 0; j <= steps; j += 1)
        {
            var row = [];
            for (var k = -1; k <= 1; k += 1)
                row = append(row, wheelSlice(p, p.face * (j / steps - 0.5 + k * 1e-4)));
            slices = append(slices, row);
            if (j < steps)
                mids = append(mids, wheelSlice(p, p.face * ((j + 0.5) / steps - 0.5)));
        }
        var grids = [];
        var error = 0;
        const weights = [1, 3, 3, 1];
        for (var part = 0; part < 6; part += 1)
        {
            const grid = wheelEnvelopeGrid(p, part, steps, slices);
            grids = append(grids, grid);
            for (var i = 0; i < steps; i += 1)
                for (var j = 0; j < steps; j += 1)
                {
                    var at = vector(0, 0, 0);
                    for (var a = 0; a < 4; a += 1)
                        for (var b = 0; b < 4; b += 1)
                            at += grid[3 * i + a][3 * j + b] * weights[a] * weights[b] / 64;
                    error = max(error, norm(at - wheelEnvelopePoint(p, mids[j], part, (i + 0.5) / steps, p.face * ((j + 0.5) / steps - 0.5))));
                }
        }
        if (error < 0.0005)
            return { "grids" : grids, "steps" : steps, "error" : error };
    }
    throw regenError("Contact surface exceeds approximation tolerance. Reduce face width.");
}

// Check the selected envelope branch against the swept worm volume. A local
// equation-of-meshing solution can be covered by another phase (undercutting).
function checkWheelEnvelope(p is map)
{
    for (var iv = 0; iv <= 8; iv += 1)
    {
        const w = p.face * (iv / 8 - 0.5);
        const row = wheelSlice(p, w);
        const floorR = p.center - sqrt(p.tip * p.tip - w * w);
        for (var part = 0; part < 6; part += 1)
            for (var u in [0, 0.5, 1])
            {
                var pt = wheelEnvelopePoint(p, row, part, u, w);
                pt[0] *= p.hand; // validate the right-handed generating frame
                const rho = norm(v2(pt[0], pt[1]));
                if (rho <= floorR + 1e-9)
                    continue;
                const theta = fsAtan2(pt[1], pt[0]);
                const limit = fsAcos(floorR / rho);
                const phiA = (PI / 2 - theta - limit) / p.q;
                const phiB = (PI / 2 - theta + limit) / p.q;
                const n = max(16, ceil(abs(phiB - phiA) * p.starts * 64 / (2 * PI)));
                if (n > 4096)
                    throw regenError("Tooth count requires too many contact checks. Reduce tooth count.");
                for (var j = 0; j <= n; j += 1)
                {
                    const phi = phiA + (phiB - phiA) * j / n;
                    const psi = p.q * phi;
                    const y = fsCos(psi) * pt[1] + fsSin(psi) * pt[0] - p.center;
                    const z = fsSin(psi) * pt[1] - fsCos(psi) * pt[0];
                    const r = sqrt(w * w + y * y);
                    const period = 2 * p.halfPitch;
                    const raw = fsAtan2(y, w) - p.kappa * z - phi + PI / 2 - p.phase;
                    const eta = (raw % period + period) % period;
                    var toolR = p.root;
                    if (eta < p.flank)
                        toolR = p.root + (p.tip - p.root) * eta / p.flank;
                    else if (eta < p.fallStart)
                        toolR = p.tip;
                    else if (eta < p.fallStart + p.flank)
                        toolR = p.tip - (p.tip - p.root) * (eta - p.fallStart) / p.flank;
                    if (toolR - r > 0.0005)
                        throw regenError("Worm-wheel envelope is undercut or self-interfering. Reduce face width or starts, or increase worm diameter.");
                }
            }
    }
}

// A full-width six-patch cell is only valid while both contact flanks
// reach the blank at every axial slice. Wider blanks need bounded cutters.
function wheelNeedsClipping(p is map) returns boolean
{
    if (p.face / 2 >= p.root * 0.9)
        return true;
    for (var i = 0; i <= 8; i += 1)
        for (var side = 0; side < 2; side += 1)
        {
            const at = wheelContact(p, p.tip, p.face * (i / 8 - 0.5), side).point;
            if (norm(v2(at[0], at[1])) >= p.outer)
                return true;
        }
    return false;
}

function wheelSpaceParameters(p is map) returns map
{
    var tool = p;
    tool.blankFace = p.face;
    tool.pitchRadius = -1 / (p.q * p.kappa);
    tool.contactSlope = p.flank / ((p.tip - p.root) * p.kappa);
    const throat = p.throated ? p.throat : p.outer;
    const gap = p.center - p.root - throat;
    if (gap <= 1e-5 || p.center - throat <= 0 || p.center - throat >= p.tip)
        throw regenError("Wide-wheel blank must clear the worm root cylinder. Reduce addendum.");
    const margin = min(gap / 4, max(0.01, (p.tip - p.root) * 0.025));
    tool.roof = p.outer + gap / 2;
    // End caps are either beyond the side face or radially outside the blank.
    var end = sqrt(p.tip ^ 2 - (p.center - p.outer - gap / 4) ^ 2);
    if (p.throated)
    {
        tool.roof = (p.center + p.outer) / 2;
        tool.roofCircle = p.center - p.throat - gap / 2;
        // Smooth closure outside the blank. This blend stays above both the
        // toroidal throat and rim, and below the worm-root exclusion surface.
        tool.roofBlendSquared = 2 * ((p.center - p.throat) ^ 2 - tool.roofCircle ^ 2) *
            ((p.center - p.outer) ^ 2 - (p.center - tool.roof) ^ 2);
        end = sqrt(p.tip ^ 2 - (p.center - p.outer - margin / 2) ^ 2);
    }
    tool.face = 2 * min(p.face / 2 + margin, end);
    if (tool.face / 2 >= p.tip * 0.999)
        throw regenError("Wide-wheel cutter reaches the worm axis branch limit.");
    tool.axialRadius = sqrt(p.tip ^ 2 - (p.center - tool.roof) ^ 2);
    tool.axialAngle = fsAsin(tool.face / (2 * tool.axialRadius));
    return tool;
}

function wheelBlankRadius(p is map, w is number) returns number
{
    if (!p.throated)
        return p.outer;
    const circle = p.center - p.throat;
    return min(p.outer, p.center - sqrt(max(0, circle * circle - w * w)));
}

function wheelSpaceRoof(p is map, w is number) returns number
{
    if (!p.throated)
        return p.roof;
    const b = p.center - p.roof;
    const a = p.roofCircle ^ 2 - w * w;
    return p.center - sqrt((a + b * b + sqrt((a - b * b) ^ 2 + p.roofBlendSquared)) / 2);
}

function wheelSpaceAngularValue(p is map, rho is number, w is number, z is number, side is number) returns map
{
    const y = sqrt(max(0, rho * rho - z * z));
    const r = sqrt(w * w + (p.center - y) ^ 2);
    const b = (side == 0 ? 1 : -1) * p.flank / (p.tip - p.root);
    var a = p.phase + b * (r - p.root);
    if (side == 1)
        a += p.fallStart + p.flank;
    const theta = fsAtan2(y - p.center, w);
    const phi = theta - a - p.kappa * z + PI / 2;
    return { "angle" : fsAtan2(y, -z) - p.q * phi,
        "derivative" : (1 + p.q * p.kappa * y + p.q * z * (w / (r * r) + b * (p.center - y) / r)) / y };
}

// Bisection only needs the derivative. Avoid atan2 calls and result maps at
// every root-refinement step; keep the same formula and iteration count.
function wheelSpaceAngularDerivative(p is map, rho is number, w is number, z is number, side is number) returns number
{
    const y = sqrt(max(0, rho * rho - z * z));
    const r = sqrt(w * w + (p.center - y) ^ 2);
    const b = (side == 0 ? 1 : -1) * p.flank / (p.tip - p.root);
    return (1 + p.q * p.kappa * y + p.q * z * (w / (r * r) + b * (p.center - y) / r)) / y;
}

// The union of worm positions at fixed wheel radius is an angular interval.
// Its extremes include stationary flank contacts and thread-tip endpoints.
// Choosing the global extremes removes the folded local edge branches.
function wheelSweptSpaceAngles(p is map, rho is number, w is number, cache is box) returns array
{
    const key = [rho, w];
    if (cache[][key] is array)
        return cache[][key];
    const floorR = p.center - sqrt(p.tip * p.tip - w * w);
    const zMax = sqrt(max(0, rho * rho - floorR * floorR));
    var angles = [];
    for (var side = 0; side < 2; side += 1)
    {
        var za = -zMax;
        var at = wheelSpaceAngularValue(p, rho, w, za, side);
        var best = at.angle;
        for (var i = 1; i <= 16; i += 1)
        {
            const zb = -zMax + 2 * zMax * i / 16;
            const next = wheelSpaceAngularValue(p, rho, w, zb, side);
            best = side == 0 ? max(best, next.angle) : min(best, next.angle);
            if (at.derivative * next.derivative < 0)
            {
                var lo = za;
                var hi = zb;
                var dlo = at.derivative;
                for (var j = 0; j < 36; j += 1)
                {
                    const mid = (lo + hi) / 2;
                    const derivative = wheelSpaceAngularDerivative(p, rho, w, mid, side);
                    if (dlo * derivative <= 0)
                        hi = mid;
                    else
                    {
                        lo = mid;
                        dlo = derivative;
                    }
                }
                const candidate = wheelSpaceAngularValue(p, rho, w, (lo + hi) / 2, side).angle;
                best = side == 0 ? max(best, candidate) : min(best, candidate);
            }
            za = zb;
            at = next;
        }
        angles = append(angles, best);
    }
    cache[][key] = angles;
    return angles;
}

// Direct section contact follows the generating-rack method illustrated by
// Younseo Lee, Worm Gear v2.0. These equations
// are rederived for this studio's normal module, phase and wheel coordinates.
// Intersect the contact normal with the reference pitch point. The result
// supplies the wheel radius and its derivative without a worm-motion search.
function wheelContactRadius(p is map, x is number, w is number, side is number) returns map
{
    const r2 = x * x + w * w;
    const r = sqrt(r2);
    const slope = p.contactSlope * (side == 0 ? 1 : -1);
    const dx = -slope * x / r - w / (p.kappa * r2);
    if (abs(dx) < 1e-14)
        return {};
    const ddx = -slope * w * w / (r2 * r) + 2 * w * x / (p.kappa * r2 * r2);
    const numerator = p.center - p.pitchRadius - x;
    const along = numerator / dx;
    const derivative = (-dx - numerator * ddx) / (dx * dx);
    const y = x - p.center;
    return { "radiusSquared" : along * along + y * y,
        "derivative" : 2 * (along * derivative + y), "along" : along, "slope" : dx };
}

// Cache monotone radial branches once per section. A pole makes the direct
// parameterization unsuitable; an empty result selects the swept solver.
function wheelContactSection(p is map, w is number, side is number, cache is box) returns array
{
    const key = ["contactSection", w, side];
    if (cache[][key] is array)
        return cache[][key];
    const lo = sqrt(max(p.root * p.root - w * w, 0));
    const hi = sqrt(p.tip * p.tip - w * w);
    const a = wheelContactRadius(p, lo, w, side);
    const b = wheelContactRadius(p, hi, w, side);
    if (a.slope == undefined || b.slope == undefined || a.slope * b.slope <= 0)
    {
        cache[][key] = [];
        return [];
    }
    var points = [[lo, a.radiusSquared]];
    var previous = lo;
    var value = a;
    for (var i = 1; i <= 16; i += 1)
    {
        const x = lo + (hi - lo) * i / 16;
        const current = wheelContactRadius(p, x, w, side);
        if (current.slope == undefined)
        {
            cache[][key] = [];
            return [];
        }
        if (current.derivative * value.derivative < 0)
        {
            var lower = previous;
            var upper = x;
            var derivative = value.derivative;
            for (var j = 0; j < 40; j += 1)
            {
                const mid = (lower + upper) / 2;
                const at = wheelContactRadius(p, mid, w, side);
                if (at.derivative * derivative <= 0)
                    upper = mid;
                else
                {
                    lower = mid;
                    derivative = at.derivative;
                }
            }
            const root = (lower + upper) / 2;
            points = append(points, [root, wheelContactRadius(p, root, w, side).radiusSquared]);
        }
        previous = x;
        value = current;
    }
    points = append(points, [hi, b.radiusSquared]);
    cache[][key] = points;
    return points;
}

function wheelDirectSpaceAngles(p is map, rho is number, w is number, cache is box) returns array
{
    const sections = [wheelContactSection(p, w, 0, cache), wheelContactSection(p, w, 1, cache)];
    if (size(sections[0]) == 0 || size(sections[1]) == 0)
        return [];
    const floorR = p.center - sqrt(p.tip * p.tip - w * w);
    const zMax = sqrt(max(0, rho * rho - floorR * floorR));
    const target = rho * rho;
    // At both tip endpoints y = floorR and the worm radius is p.tip.
    // Reversing z reverses only the azimuth and screw-motion offsets.
    const halfSpread = abs(fsAtan2(zMax, floorR) + p.q * p.kappa * zMax);
    const tipTheta = fsAtan2(floorR - p.center, w);
    var angles = [];
    for (var side = 0; side < 2; side += 1)
    {
        const tipPhase = p.phase + (side == 0 ? p.flank : p.fallStart);
        const middle = PI / 2 - p.q * (tipTheta - tipPhase + PI / 2);
        var best = side == 0 ? middle + halfSpread : middle - halfSpread;
        const section = sections[side];
        for (var i = 0; i < size(section) - 1; i += 1)
        {
            var lo = section[i][0];
            var hi = section[i + 1][0];
            const rl = section[i][1];
            const rh = section[i + 1][1];
            if (target < min(rl, rh) || target > max(rl, rh))
                continue;
            var fl = rl - target;
            var x = (lo + hi) / 2;
            for (var j = 0; j < 48; j += 1)
            {
                const at = wheelContactRadius(p, x, w, side);
                const residual = at.radiusSquared - target;
                if (abs(residual) < 1e-12)
                    break;
                if (fl * residual <= 0)
                    hi = x;
                else
                {
                    lo = x;
                    fl = residual;
                }
                if (hi - lo < 1e-12)
                {
                    x = (lo + hi) / 2;
                    break;
                }
                const trial = at.derivative == 0 ? inf : x - residual / at.derivative;
                x = trial > lo && trial < hi ? trial : (lo + hi) / 2;
            }
            const at = wheelContactRadius(p, x, w, side);
            // An unresolved inverse uses the original solver, never an
            // unchecked contact point or a relaxed surface-fit tolerance.
            if (abs(at.radiusSquared - target) > 1e-10 * (1 + target))
                return [];
            const r = sqrt(x * x + w * w);
            var phase = p.phase + (side == 0 ? 1 : -1) * p.flank / (p.tip - p.root) * (r - p.root);
            if (side == 1)
                phase += p.fallStart + p.flank;
            const rackX = (fsAtan2(w, x) - phase) / p.kappa;
            const shift = at.along - rackX;
            var angle = fsAtan2(p.center - x, -at.along) - shift / p.pitchRadius;
            angle += 2 * PI * round((PI / 2 - angle) / (2 * PI));
            best = side == 0 ? max(best, angle) : min(best, angle);
        }
        angles = append(angles, best);
    }
    return angles;
}

function wheelSpaceAngles(p is map, rho is number, w is number, cache is box) returns array
{
    // The centered hob has opposite flank phases. Reversing w and worm
    // axial position exchanges the flanks and reflects the angle about pi/2.
    if (p.standard == true && w < 0)
    {
        const opposite = wheelSpaceAngles(p, rho, -w, cache);
        return [PI - opposite[1], PI - opposite[0]];
    }
    const key = [rho, w];
    if (cache[][key] is array)
        return cache[][key];
    if (p.standard == true)
    {
        const direct = wheelDirectSpaceAngles(p, rho, w, cache);
        if (size(direct) == 2)
        {
            cache[][key] = direct;
            return direct;
        }
    }
    return wheelSweptSpaceAngles(p, rho, w, cache);
}

function wheelSpacePoint(p is map, part is number, u is number, v is number, cache is box) returns Vector
{
    // One-sided continuation for regular boundary derivatives in the fit.
    if (u < 0)
        return 2 * wheelSpacePoint(p, part, 0, v, cache) - wheelSpacePoint(p, part, -u, v, cache);
    if (u > 1)
        return 2 * wheelSpacePoint(p, part, 1, v, cache) - wheelSpacePoint(p, part, 2 - u, v, cache);
    const w = p.axialRadius * fsSin((2 * v - 1) * p.axialAngle);
    const floorR = p.center - sqrt(p.tip * p.tip - w * w);
    const roof = wheelSpaceRoof(p, w);
    var rho;
    var theta;
    if (part == 0 || part == 2)
    {
        const t = part == 0 ? 1 - u : u;
        rho = sqrt(floorR * floorR + (roof * roof - floorR * floorR) * t * t);
        theta = wheelSpaceAngles(p, rho, w, cache)[part == 0 ? 0 : 1];
    }
    else
    {
        rho = part == 1 ? floorR : roof;
        const angles = wheelSpaceAngles(p, rho, w, cache);
        theta = part == 1 ? angles[0] + (angles[1] - angles[0]) * u : angles[1] + (angles[0] - angles[1]) * u;
    }
    return vector(p.hand * rho * fsCos(theta), rho * fsSin(theta), w);
}

// Dyadic refinement revisits existing (u,v) nodes. Their values and
// derivatives do not depend on the grid spacing, so retain the full jet.
function wheelSpaceNode(p is map, part is number, u is number, v is number, cache is box) returns map
{
    const key = ["node", part, u, v];
    if (cache[][key] is map)
        return cache[][key];
    const eps = 1e-4;
    const pt = wheelSpacePoint(p, part, u, v, cache);
    const du = (wheelSpacePoint(p, part, u + eps, v, cache) - wheelSpacePoint(p, part, u - eps, v, cache)) / (2 * eps);
    const dv = (wheelSpacePoint(p, part, u, v + eps, cache) - wheelSpacePoint(p, part, u, v - eps, cache)) / (2 * eps);
    const mixed = (wheelSpacePoint(p, part, u + eps, v + eps, cache) - wheelSpacePoint(p, part, u - eps, v + eps, cache)
        - wheelSpacePoint(p, part, u + eps, v - eps, cache) + wheelSpacePoint(p, part, u - eps, v - eps, cache)) / (4 * eps * eps);
    const node = { "p" : pt, "du" : du, "dv" : dv, "mixed" : mixed };
    cache[][key] = node;
    return node;
}

function wheelSpaceGridNodes(p is map, part is number, us is array, vs is array, cache is box) returns array
{
    var nodes = [];
    for (var u in us)
    {
        var row = [];
        for (var v in vs)
            row = append(row, wheelSpaceNode(p, part, u, v, cache));
        nodes = append(nodes, row);
    }
    var grid = [];
    for (var i = 0; i <= 3 * (size(us) - 1); i += 1)
    {
        const ni = floor((i + 1) / 3);
        const ou = i % 3 == 1 ? (us[ni + 1] - us[ni]) / 3 :
            (i % 3 == 2 ? -(us[ni] - us[ni - 1]) / 3 : 0);
        var row = [];
        for (var j = 0; j <= 3 * (size(vs) - 1); j += 1)
        {
            const nj = floor((j + 1) / 3);
            const ov = j % 3 == 1 ? (vs[nj + 1] - vs[nj]) / 3 :
                (j % 3 == 2 ? -(vs[nj] - vs[nj - 1]) / 3 : 0);
            const n = nodes[ni][nj];
            row = append(row, n.p + n.du * ou + n.dv * ov + n.mixed * ou * ov);
        }
        grid = append(grid, row);
    }
    return grid;
}

function wheelSpaceGrid(p is map, part is number, steps is number, cache is box) returns array
{
    var nodes = [];
    for (var i = 0; i <= steps; i += 1)
        nodes = append(nodes, i / steps);
    return wheelSpaceGridNodes(p, part, nodes, nodes, cache);
}

function wheelNodeKnots(nodes is array) returns array
{
    var knots = [0, 0, 0, 0];
    for (var i = 1; i < size(nodes) - 1; i += 1)
        knots = concatenateArrays(knots, [nodes[i], nodes[i]]);
    return concatenateArrays(knots, [1, 1, 1, 1]);
}

function wheelRefineNodes(nodes is array, marked is map) returns array
{
    var result = [];
    for (var i = 0; i < size(nodes) - 1; i += 1)
    {
        result = append(result, nodes[i]);
        if (marked[i] == true)
            result = append(result, (nodes[i] + nodes[i + 1]) / 2);
    }
    return append(result, nodes[size(nodes) - 1]);
}

function wheelBezierPoint(grid is array, i is number, j is number, u is number, v is number) returns Vector
{
    const bu = [(1 - u) ^ 3, 3 * u * (1 - u) ^ 2, 3 * u ^ 2 * (1 - u), u ^ 3];
    const bv = [(1 - v) ^ 3, 3 * v * (1 - v) ^ 2, 3 * v ^ 2 * (1 - v), v ^ 3];
    var point = vector(0, 0, 0);
    for (var a = 0; a < 4; a += 1)
        for (var b = 0; b < 4; b += 1)
            point += grid[3 * i + a][3 * j + b] * bu[a] * bv[b];
    return point;
}

// The joins run in V. Share those knots, but size U independently for each
// surface. The circular floor and roof usually need just one cubic in U.
function fittedThroatedSpace(p is map, cache is box) returns map
{
    var vs = [];
    for (var i = 0; i <= 8; i += 1)
        vs = append(vs, i / 8);
    var usByPart = [vs, [0, 1], vs, [0, 1]];
    var passedCells = {};
    for (var pass = 0; pass < 10; pass += 1)
    {
        var grids = [];
        var nextUs = [];
        var badV = {};
        var rejected = false;
        var worst = 0;
        for (var part = 0; part < 4; part += 1)
        {
            var badU = {};
            const us = usByPart[part];
            const grid = wheelSpaceGridNodes(p, part, us, vs, cache);
            grids = append(grids, grid);
            for (var i = 0; i < size(us) - 1; i += 1)
                for (var j = 0; j < size(vs) - 1; j += 1)
                {
                    const hu = us[i + 1] - us[i];
                    const hv = vs[j + 1] - vs[j];
                    // The four corner jets and interval lengths completely
                    // determine this cell, even if neighboring cells split.
                    const key = [part, us[i], us[i + 1], vs[j], vs[j + 1]];
                    if (passedCells[key] is number)
                    {
                        worst = max(worst, passedCells[key]);
                        continue;
                    }
                    var error = 0;
                    for (var uv in [[0.5, 0.5], [0.2113, 0.7887], [0.7887, 0.2113]])
                        error = max(error, norm(wheelBezierPoint(grid, i, j, uv[0], uv[1]) -
                            wheelSpacePoint(p, part, us[i] + hu * uv[0], vs[j] + hv * uv[1], cache)));
                    worst = max(worst, error);
                    if (error < 0.000125)
                    {
                        passedCells[key] = error;
                        continue;
                    }
                    rejected = true;
                    const u = (us[i] + us[i + 1]) / 2;
                    const v = (vs[j] + vs[j + 1]) / 2;
                    const exact = wheelSpacePoint(p, part, u, v, cache);
                    const ua = wheelSpaceNode(p, part, us[i], v, cache);
                    const ub = wheelSpaceNode(p, part, us[i + 1], v, cache);
                    const va = wheelSpaceNode(p, part, u, vs[j], cache);
                    const vb = wheelSpaceNode(p, part, u, vs[j + 1], cache);
                    const eu = norm((ua.p + ub.p) / 2 + (ua.du - ub.du) * hu / 8 - exact);
                    const ev = norm((va.p + vb.p) / 2 + (va.dv - vb.dv) * hv / 8 - exact);
                    if (eu >= ev || eu > 0.0000625)
                        badU[i] = true;
                    if (ev >= eu || ev > 0.0000625)
                        badV[j] = true;
                }
            nextUs = append(nextUs, wheelRefineNodes(us, badU));
        }
        if (!rejected)
        {
            var uKnots = [];
            for (var nodes in usByPart)
                uKnots = append(uKnots, wheelNodeKnots(nodes));
            return { "grids" : grids, "uKnotsByPart" : uKnots, "vKnots" : wheelNodeKnots(vs), "error" : worst };
        }
        usByPart = nextUs;
        vs = wheelRefineNodes(vs, badV);
        var largest = 0;
        for (var nodes in usByPart)
            largest = max(largest, size(nodes));
        if (largest > 129 || size(vs) > 129 || largest * size(vs) > 10000)
            break;
    }
    throw regenError("Curved-wheel cutting surfaces exceed approximation tolerance.");
}

function fittedWheelSpace(p is map) returns map
{
    const cache = new box({});
    // At a curved blank's shoulder the top land can be narrower than at
    // either neighboring sample. A narrow blank can also end inside the cutter.
    const checkFace = p.backlash > 0 ? min(p.face, p.blankFace) : p.face;
    var sections = [];
    for (var i = 0; i <= 32; i += 1)
        sections = append(sections, checkFace * (i / 32 - 0.5));
    if (p.backlash > 0 && p.throated)
    {
        const shoulder = sqrt((p.center - p.throat) ^ 2 - (p.center - p.outer) ^ 2);
        if (shoulder < checkFace / 2)
            sections = concatenateArrays(sections, [-shoulder, shoulder]);
    }
    for (var w in sections)
    {
        const floorR = p.center - sqrt(p.tip * p.tip - w * w);
        const rim = wheelBlankRadius(p, w);
        if (floorR < rim)
        {
            const angles = wheelSpaceAngles(p, rim, w, cache);
            if (angles[0] - angles[1] >= 2 * PI / p.teeth - 1e-5)
                throw regenError("Generated tooth spaces remove the wheel top lands. Reduce wheel backlash or adjust addendum or worm diameter.");
        }
    }
    if (p.throated)
        return fittedThroatedSpace(p, cache);
    // Some shifted cutters need finer resolution near changes between the
    // active flank and thread-tip branches. Keep the same error threshold.
    for (var steps in [4, 8, 16, 32, 64])
    {
        var grids = [];
        var error = 0;
        const weights = [1, 3, 3, 1];
        for (var part = 0; part < 4; part += 1)
        {
            const grid = wheelSpaceGrid(p, part, steps, cache);
            grids = append(grids, grid);
            for (var i = 0; i < steps; i += 1)
            {
                for (var j = 0; j < steps; j += 1)
                {
                    var at = vector(0, 0, 0);
                    for (var a = 0; a < 4; a += 1)
                        for (var b = 0; b < 4; b += 1)
                            at += grid[3 * i + a][3 * j + b] * weights[a] * weights[b] / 64;
                    error = max(error, norm(at - wheelSpacePoint(p, part, (i + 0.5) / steps, (j + 0.5) / steps, cache)));
                    if (error >= 0.00025)
                        break;
                }
                if (error >= 0.00025)
                    break;
            }
            // A rejected grid will be rebuilt at higher resolution. Do not
            // fit its remaining patches; every patch is checked on acceptance.
            if (error >= 0.00025)
                break;
        }
        if (error < 0.00025)
            return { "grids" : grids, "steps" : steps, "uKnots" : wormSplineKnots(steps), "vKnots" : wormSplineKnots(steps), "error" : error };
    }
    throw regenError("Wide-wheel cutting surfaces exceed approximation tolerance.");
}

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

function hypoCalcYp(p is number, a is number, e is number, n is number) returns number
{
    return fsAtan(fsSin(n * a) / (fsCos(n * a) + (n * p) / (e * (n + 1))));
}

function hypoPoint(p is number, d is number, e is number, n is number, a is number) returns Vector
{
    const yp = hypoCalcYp(p, a, e, n);
    return v2((n * p) * fsCos(a) + e * fsCos((n + 1) * a) - d / 2 * fsCos(yp + a),
        (n * p) * fsSin(a) + e * fsSin((n + 1) * a) - d / 2 * fsSin(yp + a));
}

function hypoPressureDeg(p is number, d is number, n is number, a is number) returns number
{
    const ex = sqrt(2);
    const r3 = p * n;
    const rg = r3 / ex;
    const pp = rg * sqrt(ex * ex + 1 - 2 * ex * fsCos(a)) - d / 2;
    return fsAsin((r3 * fsCos(a) - rg) / (pp + d / 2)) * 180 / PI;
}

function hypoLimitRadius(p is number, d is number, e is number, n is number, a is number) returns number
{
    const ex = sqrt(2);
    const r3 = p * n;
    const rg = r3 / ex;
    const q = sqrt(r3 * r3 + rg * rg - 2 * r3 * rg * fsCos(a));
    const x = rg - e + (q - d / 2) * (r3 * fsCos(a) - rg) / q;
    const y = (q - d / 2) * r3 * fsSin(a) / q;
    return sqrt(x * x + y * y);
}

function hypocycloidCam(pinRadius is number, roller is number, ecc is number, teeth is number, segments is number, limitDeg is number, offset is number) returns array
{
    const n = teeth;
    const p = pinRadius / n;
    const q = 2 * PI / segments;
    var minAngle = -1;
    var maxAngle = -1;
    for (var i = 0; i < 180; i += 1)
    {
        const x = hypoPressureDeg(p, roller, n, i * PI / 180);
        if (x < limitDeg && minAngle < 0)
            minAngle = i;
        if (x < -limitDeg && maxAngle < 0)
            maxAngle = i - 1;
    }
    var minR = 0;
    var maxR = 1e9;
    if (minAngle >= 0 && maxAngle >= 0)
    {
        minR = hypoLimitRadius(p, roller, ecc, n, minAngle * PI / 180);
        maxR = hypoLimitRadius(p, roller, ecc, n, maxAngle * PI / 180);
    }
    var lobe = [];
    for (var i = 0; i < segments; i += 1)
    {
        var pt = hypoPoint(p, roller, ecc, n, q * (i + 1) / n);
        const rad = norm(pt);
        if (minAngle >= 0 && (rad > maxR || rad < minR))
            pt = pt * (rad - offset) / rad;
        lobe = append(lobe, v2(pt[0] - ecc, pt[1]));
    }
    const center = v2(-ecc, 0);
    var all = lobe;
    for (var k = 1; k < n; k += 1)
    {
        var turned = [];
        for (var pt in lobe)
            turned = append(turned, center + rot2(pt - center, k * 2 * PI / n));
        all = concatSkip(all, turned);
    }
    return closeLoop(all);
}

function helicalStations(pts is array, height is number, twist is number, doubleHelix is boolean, zSign is number, teeth is number) returns array
{
    if (abs(twist) < 1e-5)
        return [{ "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : zSign * height * millimeter }];
    return [{ "pts" : pts, "screw" : { "height" : height, "twist" : twist, "doubleHelix" : doubleHelix, "zSign" : zSign, "teeth" : teeth } }];
}

function translatedStations(pts is array, height is number, shift is number, zSign is number) returns array
{
    if (abs(shift) < 1e-6)
        return [{ "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : zSign * height * millimeter }];
    var moved = [];
    for (var p in pts)
        moved = append(moved, p + v2(0, shift));
    return [
        { "pts" : pts, "z" : 0 * millimeter, "angle" : 0, "depth" : 0 * millimeter },
        { "pts" : moved, "z" : zSign * height * millimeter, "angle" : 0, "depth" : 0 * millimeter }
    ];
}

function extrudeTranslatedProfiles(context is Context, id is Id, stations is array)
{
    var bodies = [];
    for (var i = 0; i < size(stations) - 1; i += 1)
    {
        const st = stations[i];
        const next = stations[i + 1];
        const delta = rot2(next.pts[0] - st.pts[0], st.angle);
        const travel = vector(delta[0], delta[1], (next.z - st.z) / millimeter);
        const skId = id + ("sk" ~ i);
        commitProfile(context, skId, [st.pts], [], st.z, st.angle);
        const solidId = i == 0 ? id + "solid" : id + ("piece" ~ i);
        opExtrude(context, solidId, {
                "entities" : qSketchRegion(skId, true),
                "direction" : normalize(travel), "endBound" : BoundingType.BLIND,
                "endDepth" : norm(travel) * millimeter
            });
        bodies = append(bodies, qCreatedBy(solidId, EntityType.BODY));
        opDeleteBodies(context, id + ("del" ~ i), { "entities" : qCreatedBy(skId, EntityType.BODY) });
    }
    if (size(bodies) > 1)
        opBoolean(context, id + "join", { "tools" : qUnion(bodies), "operationType" : BooleanOperationType.UNION });
}

function drawLoop(sk is Sketch, prefix is string, pts is array)
{
    var count = 0;
    for (var i = 0; i < size(pts) - 1; i += 1)
    {
        const a = pts[i] * millimeter;
        const b = pts[i + 1] * millimeter;
        if (squaredNorm(b - a) < 1e-8 * millimeter * millimeter)
            continue;
        skLineSegment(sk, prefix ~ count, { "start" : a, "end" : b });
        count += 1;
    }
}

function commitProfile(context is Context, id is Id, loops is array, circles is array, z is ValueWithUnits, angle is number)
{
    const xDir = vector(fsCos(angle), fsSin(angle), 0);
    const sk = newSketchOnPlane(context, id, {
            "sketchPlane" : plane(vector(0 * meter, 0 * meter, z), vector(0, 0, 1), xDir)
        });
    for (var li = 0; li < size(loops); li += 1)
        drawLoop(sk, "l" ~ li ~ "e", loops[li]);
    for (var ci = 0; ci < size(circles); ci += 1)
        skCircle(sk, "c" ~ ci, {
                "center" : circles[ci].center * millimeter,
                "radius" : circles[ci].radius * millimeter
            });
    skSolve(sk);
}

predicate gearPlacementParameters(definition is map)
{
    annotation { "Name" : "Location", "Filter" : BodyType.MATE_CONNECTOR, "MaxNumberOfPicks" : 1 }
    definition.location is Query;
    annotation { "Name" : "Offset distance", "Description" : "Move the entire gear or set along the Location Z axis, or world Z if Location is empty. Use a negative distance to move the other way." }
    isLength(definition.offsetDistance, ZERO_DEFAULT_LENGTH_BOUNDS);
}

function placeOf(context is Context, definition is map) returns CoordSystem
{
    const base = isQueryEmpty(context, definition.location) ? WORLD_COORD_SYSTEM
            : evMateConnector(context, { "mateConnector" : definition.location });
    if (definition.offsetDistance == undefined || definition.offsetDistance == 0 * meter)
        return base;
    return coordSystem(base.origin + base.zAxis * definition.offsetDistance, base.xAxis, base.zAxis);
}

// Simple interior knots give a structurally C2 flank. Unlike a chain with
// degree-multiplicity knots, it does not ask the kernel to retain each span
// as a separate face boundary.
function smoothSplineBasis(knots is array, t is number, degree is number) returns array
{
    const count = size(knots) - degree - 1;
    if (t == 1)
    {
        var end = makeArray(count, 0);
        end[count - 1] = 1;
        return end;
    }
    var values = [];
    for (var i = 0; i < size(knots) - 1; i += 1)
        values = append(values, knots[i] <= t && t < knots[i + 1] ? 1 : 0);
    for (var d = 1; d <= degree; d += 1)
    {
        var next = [];
        for (var i = 0; i < size(values) - 1; i += 1)
        {
            const a = knots[i + d] - knots[i];
            const b = knots[i + d + 1] - knots[i + 1];
            next = append(next, (a > 0 ? (t - knots[i]) * values[i] / a : 0)
                + (b > 0 ? (knots[i + d + 1] - t) * values[i + 1] / b : 0));
        }
        values = next;
    }
    return values;
}

function smoothSplineValue(curve is map, t is number) returns Vector
{
    const basis = smoothSplineBasis(curve.knots, t, curve.degree);
    var point = v2(0, 0);
    for (var i = 0; i < size(basis); i += 1)
        point += basis[i] * curve.controls[i];
    return point;
}

function interpolateSmoothCurve(points is array, parameters is array, d0 is Vector, d1 is Vector) returns map
{
    var knots = [0, 0, 0, 0];
    for (var i = 1; i < size(parameters) - 1; i += 1)
        knots = append(knots, parameters[i]);
    knots = concatenateArrays(knots, [1, 1, 1, 1]);
    const count = size(points) + 2;
    var rows = [];
    var rhs = [];
    for (var i = 0; i < count; i += 1)
    {
        if (i <= 1 || i >= count - 2)
        {
            var row = makeArray(count, 0);
            row[i] = 1;
            rows = append(rows, row);
            if (i == 0)
                rhs = append(rhs, points[0]);
            else if (i == 1)
                rhs = append(rhs, points[0] + d0 * parameters[1] / 3);
            else if (i == count - 2)
                rhs = append(rhs, points[size(points) - 1] - d1 * (1 - parameters[size(parameters) - 2]) / 3);
            else
                rhs = append(rhs, points[size(points) - 1]);
        }
        else
        {
            rows = append(rows, smoothSplineBasis(knots, parameters[i - 1], 3));
            rhs = append(rhs, points[i - 1]);
        }
    }
    for (var k = 0; k < count; k += 1)
    {
        var pivot = k;
        for (var i = k + 1; i < count; i += 1)
            if (abs(rows[i][k]) > abs(rows[pivot][k]))
                pivot = i;
        const tempRow = rows[k];
        rows[k] = rows[pivot];
        rows[pivot] = tempRow;
        const tempRhs = rhs[k];
        rhs[k] = rhs[pivot];
        rhs[pivot] = tempRhs;
        const diagonal = rows[k][k];
        if (abs(diagonal) < 1e-12)
            throw regenError("Singular smooth tooth interpolation.");
        for (var j = k; j < count; j += 1)
            rows[k][j] /= diagonal;
        rhs[k] /= diagonal;
        for (var i = k + 1; i < count; i += 1)
        {
            const factor = rows[i][k];
            if (factor == 0)
                continue;
            for (var j = k; j < count; j += 1)
                rows[i][j] -= factor * rows[k][j];
            rhs[i] -= factor * rhs[k];
        }
    }
    var controls = makeArray(count, v2(0, 0));
    for (var i = count - 1; i >= 0; i -= 1)
    {
        var point = rhs[i];
        for (var j = i + 1; j < count; j += 1)
            point -= rows[i][j] * controls[j];
        controls[i] = point;
    }
    return { "degree" : 3, "controls" : controls, "knots" : knots,
        "samples" : points, "parameters" : parameters,
        "startDerivative" : d0, "endDerivative" : d1 };
}

function fitSmoothEquation(equation is function, initial is array, tolerance is number) returns map
{
    var parameters = initial;
    for (var iteration = 0; iteration < 9; iteration += 1)
    {
        var points = [];
        for (var t in parameters)
            points = append(points, equation(t).point);
        const curve = interpolateSmoothCurve(points, parameters, equation(0).derivative, equation(1).derivative);
        var refined = [0];
        for (var i = 0; i < size(parameters) - 1; i += 1)
        {
            const a = parameters[i];
            const b = parameters[i + 1];
            var error = 0;
            for (var f in [0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875])
            {
                const t = a + (b - a) * f;
                error = max(error, norm(smoothSplineValue(curve, t) - equation(t).point));
            }
            if (error > tolerance / 2)
                refined = append(refined, (a + b) / 2);
            refined = append(refined, b);
        }
        if (size(refined) == size(parameters))
            return curve;
        parameters = refined;
        if (size(parameters) > 256)
            break;
    }
    throw regenError("Smooth tooth curve exceeds the fitting tolerance.");
}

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

annotation { "Feature Type Name" : "Gear", "Feature Name Template" : "Gear", "Editing Logic Function" : "gearEditLogic" }
export const gear = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        annotation { "Name" : "Gear type", "UIHint" : UIHint.SHOW_LABEL }
        definition.gearType is GearType;

        gearPlacementParameters(definition);

        annotation { "Name" : "Opposite direction", "UIHint" : UIHint.OPPOSITE_DIRECTION }
        definition.flip is boolean;

        annotation { "Name" : "Variable prefix", "Default" : "gear" }
        definition.varPrefix is string;

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.BEVEL || definition.gearType == GearType.BEVEL_SET || definition.gearType == GearType.CROWN || definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL || definition.gearType == GearType.LANTERN || definition.gearType == GearType.PLANETARY || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Module" }
            isLength(definition.module, MODULE_BOUNDS);
        }

        if (definition.gearType == GearType.TIMING)
        {
            annotation { "Name" : "Profile" }
            definition.timingProfile is TimingProfile;
        }

        if (definition.gearType != GearType.HYPOCYCLOID && definition.gearType != GearType.WORM && definition.gearType != GearType.PLANETARY && definition.gearType != GearType.RACK_PINION && definition.gearType != GearType.BEVEL_SET)
        {
            annotation { "Name" : "Number of teeth" }
            isInteger(definition.numTeeth, TEETH_BOUNDS);
        }

        if (definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL)
        {
            annotation { "Name" : "Worm starts", "Description" : "Number of threads on the worm. For a worm set, wheel teeth divided by starts gives the reduction ratio." }
            isInteger(definition.wormStarts, { (unitless) : [1, 1, 6] } as IntegerBoundSpec);
        }

        if (definition.gearType != GearType.HYPOCYCLOID)
        {
            annotation { "Name" : "Face width" }
            isLength(definition.height, WIDTH_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.BEVEL || definition.gearType == GearType.BEVEL_SET || definition.gearType == GearType.CROWN || definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL || definition.gearType == GearType.PLANETARY || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Pressure angle" }
            isAngle(definition.pressureAngle, GEAR_PRESSURE_ANGLE_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.RACK_PINION || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK)
        {
            annotation { "Name" : "Helix angle" }
            isAngle(definition.helixAngle, HELIX_BOUNDS);
            annotation { "Name" : "Double helix" }
            definition.doubleHelix is boolean;
            annotation { "Name" : "Module is the normal module", "Default" : false }
            definition.fromTool is boolean;
        }

        if (definition.gearType == GearType.EXTERNAL)
        {
            annotation { "Name" : "Tooth runout", "Default" : false,
                "Description" : "For straight teeth (0 degree helix), fade the tooth spaces into a round shaft beyond the full-depth face width." }
            definition.toothRunout is boolean;
            if (definition.toothRunout)
            {
                annotation { "Name" : "Runout length", "Description" : "Axial distance from the end of the full-depth teeth to the end of the grooves." }
                isLength(definition.runoutLength, WIDTH_BOUNDS);
                annotation { "Name" : "Plain shaft length", "Description" : "Additional cylindrical length beyond the grooves, at the tooth tip diameter." }
                isLength(definition.plainShaftLength, { (millimeter) : [0, 0, 500] } as LengthBoundSpec);
            }
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL)
        {
            annotation { "Name" : "Profile shift" }
            isReal(definition.shift, SHIFT_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.BEVEL || definition.gearType == GearType.BEVEL_SET || definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Clearance coefficient" }
            isReal(definition.clearance, CLEARANCE_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL || definition.gearType == GearType.LANTERN || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Addendum coefficient", "Description" : "Internal gears in the FreeCAD workbench use about -0.4." }
            isReal(definition.head, HEAD_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.CYCLOID)
        {
            annotation { "Name" : "Backlash" }
            isLength(definition.backlash, { (millimeter) : [0, 0, 2] } as LengthBoundSpec);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL || definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.BEVEL || definition.gearType == GearType.BEVEL_SET)
        {
            annotation { "Name" : "Points per flank", "Description" : "Spur and helical involute gears refine their curves automatically. For bevels this is the initial number of spline samples. It also controls sampled cycloid profiles." }
            isInteger(definition.flankPoints, POINT_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Group Name" : "Tooth root", "Collapsed By Default" : false }
            {
                annotation { "Name" : "Generate root from rack cutter", "Description" : "Trace the root made by a rolling rack cutter. Clear for the simplified root." }
                definition.undercut is boolean;
                if (definition.undercut)
                {
                    annotation { "Name" : "Cutter tip radius coefficient", "Description" : "For straight teeth, cutter tip radius divided by module. Zero selects a sharp cutter tip." }
                    isReal(definition.cutterTipCoefficient, { (unitless) : [0, 0, 1] } as RealBoundSpec);
                }
            }
        }

        if (definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Pinion teeth" }
            isInteger(definition.pinionTeeth, TEETH_BOUNDS);
            annotation { "Name" : "Rack teeth" }
            isInteger(definition.rackTeeth, { (unitless) : [2, 10, 200] } as IntegerBoundSpec);
            annotation { "Name" : "Pinion profile shift" }
            isReal(definition.pinionShift, SHIFT_BOUNDS);
        }

        if (definition.gearType == GearType.INTERNAL || definition.gearType == GearType.RACK || definition.gearType == GearType.CYCLOID_RACK || definition.gearType == GearType.CROWN || definition.gearType == GearType.PLANETARY || definition.gearType == GearType.RACK_PINION)
        {
            annotation { "Name" : "Thickness" }
            isLength(definition.thickness, WIDTH_BOUNDS);
        }

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL)
        {
            annotation { "Name" : "Mating teeth", "Description" : "0 hides the mate. A mate connector is placed at the operating center." }
            isInteger(definition.mateTeeth, MATE_BOUNDS);
            annotation { "Name" : "Mating profile shift" }
            isReal(definition.mateShift, SHIFT_BOUNDS);
        }

        if (definition.gearType == GearType.CYCLOID || definition.gearType == GearType.CYCLOID_RACK)
        {
            annotation { "Name" : "Inner roller diameter / module", "Default" : 7.5 }
            isReal(definition.innerFactor, { (unitless) : [1, 7.5, 200] } as RealBoundSpec);
            annotation { "Name" : "Outer roller diameter / module", "Default" : 7.5 }
            isReal(definition.outerFactor, { (unitless) : [1, 7.5, 200] } as RealBoundSpec);
        }

        if (definition.gearType == GearType.BEVEL)
        {
            annotation { "Name" : "Pitch angle" }
            isAngle(definition.pitchAngle, { (degree) : [5, 45, 85] } as AngleBoundSpec);
        }

        if (definition.gearType == GearType.BEVEL_SET)
        {
            annotation { "Name" : "Pinion teeth", "Description" : "The pinion axis is the location Z axis." }
            isInteger(definition.bevelPinionTeeth, TEETH_BOUNDS);
            annotation { "Name" : "Gear teeth", "Description" : "The gear axis is swung from Z toward X by the shaft angle." }
            isInteger(definition.bevelGearTeeth, TEETH_BOUNDS);
            annotation { "Name" : "Shaft angle", "Description" : "Angle between the two axes." }
            isAngle(definition.shaftAngle, { (degree) : [20, 90, 160] } as AngleBoundSpec);
        }

        if (definition.gearType == GearType.CROWN)
        {
            annotation { "Name" : "Mating teeth" }
            isInteger(definition.otherTeeth, { (unitless) : [4, 20, 300] } as IntegerBoundSpec);
            annotation { "Name" : "Cutter stations" }
            isInteger(definition.cutterStations, { (unitless) : [2, 4, 8] } as IntegerBoundSpec);
        }

        if (definition.gearType == GearType.WORM)
        {
            annotation { "Name" : "Worm pitch diameter" }
            isLength(definition.wormDiameter, { (millimeter) : [1, 12, 200] } as LengthBoundSpec);
        }

        if (definition.gearType == GearType.WORM_WHEEL)
        {
            annotation { "Name" : "Standard worm tooth proportions", "Default" : true,
                "Description" : "Normal-module axial flanks and full-depth teeth. Includes wheel root clearance. Turn off for the earlier OpenSCAD worm profile." }
            definition.standardWorm is boolean;
            annotation { "Name" : "Curved wheel outside", "Default" : true }
            definition.curvedWheel is boolean;
            if (definition.curvedWheel)
            {
                annotation { "Name" : "Specify wheel rim diameter", "Default" : false,
                    "Description" : "Leave off for automatic sizing. Enable to specify an outside diameter for a space constraint or a replacement wheel." }
                definition.customWheelRim is boolean;
                if (definition.customWheelRim)
                {
                    annotation { "Name" : "Wheel rim diameter", "Description" : "Maximum outside diameter at the rim. The center throat stays smaller. A narrow wheel may not reach this diameter." }
                    isLength(definition.wheelRimDiameter, { (millimeter) : [1, 12, 1000] } as LengthBoundSpec);
                }
            }
            annotation { "Name" : "Wheel backlash", "Description" : "Total circumferential free travel at the wheel pitch circle with the worm held fixed. Split equally between the two wheel flanks." }
            isLength(definition.wheelBacklash, { (millimeter) : [0, 0, 100] } as LengthBoundSpec);
            annotation { "Name" : "Wheel profile shift coefficient", "Description" : "Normal profile shift of the wheel, in multiples of Module. Positive values increase the generating center distance and blank radius for a fixed worm diameter. With Axis distance fixed, the worm diameter is recalculated. Zero preserves the unshifted geometry." }
            isReal(definition.wheelShift, SHIFT_BOUNDS);
            annotation { "Name" : "Size by", "UIHint" : UIHint.HORIZONTAL_ENUM }
            definition.wormSetSize is WormSetSize;
            if (definition.wormSetSize == WormSetSize.PITCH_DIAMETER)
            {
                annotation { "Name" : "Worm pitch diameter" }
                isLength(definition.setWormDiameter, { (millimeter) : [1, 12, 200] } as LengthBoundSpec);
            }
            else
            {
                annotation { "Name" : "Axis distance" }
                isLength(definition.axisDistance, { (millimeter) : [2, 16, 500] } as LengthBoundSpec);
            }
        }

        if (definition.gearType == GearType.WORM || definition.gearType == GearType.WORM_WHEEL)
        {
            annotation { "Name" : "Left handed" }
            definition.reversePitch is boolean;
        }

        if (definition.gearType == GearType.LANTERN)
        {
            annotation { "Name" : "Pin radius" }
            isLength(definition.boltRadius, { (millimeter) : [0.1, 1, 20] } as LengthBoundSpec);
        }

        if (definition.gearType == GearType.HYPOCYCLOID)
        {
            annotation { "Name" : "Pin circle radius" }
            isLength(definition.pinRadius, { (millimeter) : [5, 66, 500] } as LengthBoundSpec);
            annotation { "Name" : "Roller diameter" }
            isLength(definition.rollerDiameter, { (millimeter) : [0.2, 3, 50] } as LengthBoundSpec);
            annotation { "Name" : "Eccentricity" }
            isLength(definition.eccentricity, { (millimeter) : [0.05, 1.5, 30] } as LengthBoundSpec);
            annotation { "Name" : "Cam teeth" }
            isInteger(definition.camTeeth, { (unitless) : [3, 42, 120] } as IntegerBoundSpec);
            annotation { "Name" : "Segments per lobe" }
            isInteger(definition.segments, { (unitless) : [8, 42, 90] } as IntegerBoundSpec);
            annotation { "Name" : "Pressure angle limit" }
            isAngle(definition.pressureLimit, { (degree) : [10, 50, 80] } as AngleBoundSpec);
            annotation { "Name" : "Limit offset" }
            isLength(definition.limitOffset, { (millimeter) : [0, 0.01, 2] } as LengthBoundSpec);
            annotation { "Name" : "Center hole diameter" }
            isLength(definition.holeDiameter, { (millimeter) : [0, 60, 400] } as LengthBoundSpec);
            annotation { "Name" : "Disk thickness" }
            isLength(definition.diskHeight, WIDTH_BOUNDS);
            annotation { "Name" : "Second disk" }
            definition.secondDisk is boolean;
            annotation { "Name" : "Show pins" }
            definition.showPins is boolean;
            if (definition.showPins)
            {
                annotation { "Name" : "Pin height" }
                isLength(definition.pinHeight, WIDTH_BOUNDS);
            }
        }

        if (definition.gearType == GearType.PLANETARY)
        {
            annotation { "Name" : "Sun teeth" }
            isInteger(definition.sunTeeth, { (unitless) : [6, 18, 200] } as IntegerBoundSpec);
            annotation { "Name" : "Planet teeth" }
            isInteger(definition.planetTeeth, { (unitless) : [6, 24, 200] } as IntegerBoundSpec);
            annotation { "Name" : "Ring teeth (0 = sun + 2 x planet)" }
            isInteger(definition.ringTeeth, { (unitless) : [0, 0, 300] } as IntegerBoundSpec);
            annotation { "Name" : "Planets" }
            isInteger(definition.planetCount, { (unitless) : [1, 3, 8] } as IntegerBoundSpec);
            annotation { "Name" : "Carrier angle" }
            isAngle(definition.carrierAngle, { (degree) : [-360, 0, 360] } as AngleBoundSpec);
            planetaryRootParameters(definition);
            annotation { "Name" : "Match center distance" }
            definition.matchCenters is boolean;
            if (!definition.matchCenters)
            {
                annotation { "Name" : "Sun profile shift" }
                isReal(definition.sunShift, PLANET_SHIFT_BOUNDS);
                annotation { "Name" : "Planet profile shift" }
                isReal(definition.planetShift, PLANET_SHIFT_BOUNDS);
                annotation { "Name" : "Ring profile shift" }
                isReal(definition.ringShift, PLANET_SHIFT_BOUNDS);
            }
        }

        if (definition.gearType != GearType.RACK && definition.gearType != GearType.CYCLOID_RACK && definition.gearType != GearType.HYPOCYCLOID && definition.gearType != GearType.PLANETARY)
        {
            annotation { "Name" : "Axle hole" }
            definition.axleHole is boolean;
            if (definition.axleHole)
            {
                annotation { "Name" : "Axle diameter" }
                isLength(definition.axleDiameter, { (millimeter) : [0.2, 6, 400] } as LengthBoundSpec);
            }
        }

        if (definition.gearType == GearType.INTERNAL || definition.gearType == GearType.PLANETARY)
            ringChamferParameters(definition);

        if (definition.gearType == GearType.EXTERNAL)
        {
            annotation { "Name" : "End chamfers", "Default" : false, "Description" : "45-degree chamfers at the two physical ends. Set a size to zero to leave that rim sharp." }
            definition.endChamfers is boolean;
            if (definition.endChamfers)
            {
                annotation { "Name" : "Location end outside chamfer" }
                isLength(definition.nearTipChamfer, END_CHAMFER_BOUNDS);
                annotation { "Name" : "Far end outside chamfer", "Description" : "At the shaft end when tooth runout is enabled." }
                isLength(definition.farTipChamfer, END_CHAMFER_BOUNDS);
                if (definition.axleHole)
                {
                    annotation { "Name" : "Location end bore chamfer" }
                    isLength(definition.nearBoreChamfer, END_CHAMFER_BOUNDS);
                    annotation { "Name" : "Far end bore chamfer" }
                    isLength(definition.farBoreChamfer, END_CHAMFER_BOUNDS);
                }
            }
        }
    }
    {
        const place = placeOf(context, definition);
        const zSign = definition.flip ? -1 : 1;
        const prefix = definition.varPrefix;

        if (definition.gearType == GearType.EXTERNAL || definition.gearType == GearType.INTERNAL)
        {
            buildInvoluteGear(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.RACK)
        {
            buildInvoluteRack(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.CYCLOID)
        {
            buildCycloidGear(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.CYCLOID_RACK)
        {
            buildCycloidRack(context, id, definition, place, zSign);
        }
        else if (definition.gearType == GearType.BEVEL)
        {
            buildBevelGear(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.BEVEL_SET)
        {
            buildBevelSet(context, id + "bv", definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.CROWN)
        {
            buildCrown(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.WORM)
        {
            buildWorm(context, id + "worm", definition, place, zSign, prefix, mm(definition.height), mm(definition.wormDiameter));
        }
        else if (definition.gearType == GearType.WORM_WHEEL)
        {
            buildWormWheel(context, id + "ww", definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.TIMING)
        {
            buildTimingPulley(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.LANTERN)
        {
            buildLanternGear(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.HYPOCYCLOID)
        {
            buildHypocycloid(context, id, definition, place, zSign, prefix);
        }
        else if (definition.gearType == GearType.PLANETARY)
        {
            buildPlanetary(context, id + "planetary", definition, place, zSign);
        }
        else if (definition.gearType == GearType.RACK_PINION)
        {
            buildRackPinion(context, id + "rp", definition, place, zSign, prefix);
        }
    });

export function gearEditLogic(context is Context, id is Id, oldDefinition is map, definition is map,
                             isCreating is boolean, specifiedParameters is map) returns map
{
    if (definition.gearType == GearType.PLANETARY)
        return planetaryEditLogic(context, id, oldDefinition, definition, isCreating, specifiedParameters);

    if (!isCreating || (definition.gearType != GearType.EXTERNAL && definition.gearType != GearType.RACK_PINION))
        return definition;

    const straightTeeth = definition.helixAngle == 0 * degree;
    if (specifiedParameters.undercut != true)
        definition.undercut = straightTeeth;
    if (specifiedParameters.cutterTipCoefficient != true)
        definition.cutterTipCoefficient = straightTeeth ? DEFAULT_SPUR_CUTTER_TIP_COEFFICIENT : 0;
    return definition;
}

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

// Develop the large-end back cone into a virtual spur gear. Heights are
// measured normal to the pitch cone. The toe is homothetic about the apex.
function bevelCone(module is number, teeth is number, alpha is number, clearance is number, points is number, delta is number, face is number) returns map
{
    const s = fsSin(delta);
    const c = fsCos(delta);
    const pitchR = module * teeth / 2;
    const distance = pitchR / s;
    if (face >= distance * 0.95)
        throw regenError("Face width reaches the pitch apex. Shorten the face width.");
    const virtualPitch = pitchR / c;
    const base = virtualPitch * fsCos(alpha);
    const root = virtualPitch - (1 + clearance) * module;
    const tip = virtualPitch + module;
    const roof = tip + 0.1 * module; // cutter overtravel beyond the finished tip cone
    const spaceBase = PI / (2 * teeth) - (fsTan(alpha) - alpha) / c;
    const rootRoll = sqrt(max(0, (root / base) ^ 2 - 1));
    const tipRoll = sqrt((tip / base) ^ 2 - 1);
    const roofRoll = sqrt((roof / base) ^ 2 - 1);
    const rootAngle = spaceBase + (rootRoll - fsAtan(rootRoll)) / c;
    const tipAngle = spaceBase + (tipRoll - fsAtan(tipRoll)) / c;
    if (root <= 0 || rootAngle <= 0 || tipAngle >= PI / teeth)
        throw regenError("The bevel tooth has no root space or tip land. Adjust tooth count, pressure angle or clearance.");
    const roofAngle = spaceBase + (roofRoll - fsAtan(roofRoll)) / c;
    const scale = 1 - face / distance;
    // Sketch planes are normal to the SPACE center generator. At other
    // azimuths the back cone projects short of that plane by r*sin(delta)*(1-cos(phi)).
    const low = scale * (1 - roof * c * s * (1 - fsCos(roofAngle)) / distance);
    if (low <= 0)
        throw regenError("Bevel tooth space extends past the cutter projection plane.");
    const web = root - min(root / 2, module / 4);
    return { "module" : module, "teeth" : teeth, "points" : points, "s" : s, "c" : c,
        "distance" : distance, "scale" : scale, "low" : low, "d" : 2 * pitchR, "pitchR" : pitchR,
        "virtualPitch" : virtualPitch, "base" : base, "root" : root, "roof" : roof,
        "rootQ" : rootRoll ^ 2, "roofQ" : roofRoll ^ 2, "spaceBase" : spaceBase,
        "rootAngle" : rootAngle, "roofAngle" : roofAngle, "rootR" : root * c,
        "tipR" : tip * c, "tipZ" : distance * c - module * s, "webR" : web * c,
        "webZ" : distance * c + (virtualPitch - web) * s };
}

// Project a point on the heel back cone along its apex ray onto the cutter
// sketch plane. The derivative is with respect to the incoming curve parameter.
function bevelProjection(p is map, radius is number, phi is number, dr is number, dphi is number) returns map
{
    const r = radius * p.c;
    const z = p.distance * p.c - (radius - p.virtualPitch) * p.s;
    const x = r * fsCos(phi);
    const y = r * fsSin(phi);
    const dx = dr * p.c * fsCos(phi) - y * dphi;
    const dy = dr * p.c * fsSin(phi) + x * dphi;
    const dz = -dr * p.s;
    const den = x * p.s + z * p.c;
    const factor = p.distance / den;
    const pt = factor * v2(x * p.c - z * p.s, y);
    return { "point" : pt, "derivative" : factor * v2(dx * p.c - dz * p.s, dy) -
            pt * ((dx * p.s + dz * p.c) / den) };
}

function bevelFlank(p is map, t is number) returns map
{
    const dq = p.roofQ - p.rootQ;
    const q = p.rootQ + t * dq;
    const roll = sqrt(q);
    const radius = p.base * sqrt(1 + q);
    const phi = p.spaceBase + (roll - fsAtan(roll)) / p.c;
    return bevelProjection(p, radius, phi, p.base * dq / (2 * sqrt(1 + q)),
            roll * dq / (2 * (1 + q) * p.c));
}

function bevelLand(p is map, radius is number, angle is number, t is number) returns map
{
    return bevelProjection(p, radius, (2 * t - 1) * angle, 0, 2 * angle);
}

function sketchBevelCurve(sk is Sketch, name is string, curve is map, scale is number, side is number)
{
    const toSketch = xy => v2(xy[0], side * xy[1]) * (scale * millimeter);
    var samples = [];
    for (var pt in curve.samples)
        samples = append(samples, toSketch(pt));
    skFitSpline(sk, name, { "points" : samples, "parameters" : curve.parameters,
        "startDerivative" : toSketch(curve.startDerivative), "endDerivative" : toSketch(curve.endDerivative) });
}

function bevelSpaceCutter(context is Context, id is Id, p is map) returns Query
{
    const tol = min(0.0005, p.module * 0.0005);
    const flank = fitSmoothEquation(t => bevelFlank(p, t), linspace(0, 1, p.points), tol);
    const floorCurve = fitSmoothEquation(t => bevelLand(p, p.root, p.rootAngle, t), [0, 0.5, 1], tol);
    const roofCurve = fitSmoothEquation(t => bevelLand(p, p.roof, p.roofAngle, t), [0, 0.5, 1], tol);
    const normal = vector(p.s, 0, p.c);
    const xDir = vector(p.c, 0, -p.s);
    var faces = [];
    var anchors = [];
    var sketches = [];
    for (var i = 0; i < 2; i += 1)
    {
        const scale = i == 0 ? 0.99 * p.low : 1.01;
        const origin = normal * (scale * p.distance * millimeter);
        const sid = id + ("section" ~ i);
        const sk = newSketchOnPlane(context, sid, { "sketchPlane" : plane(origin, normal, xDir) });
        sketchBevelCurve(sk, "floor", floorCurve, scale, 1);
        sketchBevelCurve(sk, "roof", roofCurve, scale, 1);
        for (var side in [-1, 1])
        {
            const suffix = side > 0 ? "Right" : "Left";
            sketchBevelCurve(sk, "flank" ~ suffix, flank, scale, side);
            if (p.root < p.base)
            {
                const a = floorCurve.samples[size(floorCurve.samples) - 1];
                const b = flank.samples[0];
                skLineSegment(sk, "radial" ~ suffix, { "start" : v2(a[0], side * a[1]) * (scale * millimeter),
                    "end" : v2(b[0], side * b[1]) * (scale * millimeter) });
            }
        }
        skSolve(sk);
        faces = append(faces, qSketchRegion(sid, true));
        const xy = roofCurve.samples[0];
        const corner = origin + (xDir * xy[0] + vector(0, 1, 0) * xy[1]) * (scale * millimeter);
        anchors = append(anchors, qUniqueVertices(qContainsPoint(qCreatedBy(sid, EntityType.VERTEX), corner)));
        sketches = append(sketches, qCreatedBy(sid, EntityType.BODY));
    }
    opLoft(context, id + "loft", { "profileSubqueries" : faces,
        "connections" : [{ "connectionEntities" : qUnion(anchors), "connectionEdges" : [], "connectionEdgeParameters" : [] }] });
    opDeleteBodies(context, id + "delSections", { "entities" : qUnion(sketches) });
    return qCreatedBy(id + "loft", EntityType.BODY);
}

function buildStraightBevel(context is Context, id is Id, cone is map, spin is number, zSign is number, place is CoordSystem, partName is string) returns Query
{
    const axis = line(vector(0, 0, 0) * meter, vector(0, 0, 1));
    const tip = v2(cone.tipR, cone.tipZ);
    const web = v2(cone.webR, cone.webZ);
    const center = v2(0, cone.webZ);
    const sk = newSketchOnPlane(context, id + "blank", {
        "sketchPlane" : plane(axis.origin, vector(0, -1, 0), vector(1, 0, 0)) });
    // Each meridian edge closes the region, including a very short toe web.
    const boundary = [center, web, tip, tip * cone.scale, web * cone.scale, center * cone.scale, center];
    for (var edge = 0; edge < size(boundary) - 1; edge += 1)
        skLineSegment(sk, "blank" ~ edge, { "start" : boundary[edge] * millimeter,
            "end" : boundary[edge + 1] * millimeter });
    skSolve(sk);
    opRevolve(context, id + "solid", { "entities" : qSketchRegion(id + "blank", true),
        "axis" : axis, "angleForward" : 360 * degree });
    opDeleteBodies(context, id + "delBlank", { "entities" : qCreatedBy(id + "blank", EntityType.BODY) });

    const space = bevelSpaceCutter(context, id + "space", cone);
    var rotations = [];
    var names = [];
    for (var k = 1; k < cone.teeth; k += 1)
    {
        rotations = append(rotations, rotationAround(axis, 2 * PI * k / cone.teeth * radian));
        names = append(names, "t" ~ k);
    }
    opPattern(context, id + "spaces", { "entities" : space, "transforms" : rotations, "instanceNames" : names });
    const body = qBodyType(qCreatedBy(id + "solid", EntityType.BODY), BodyType.SOLID);
    opBoolean(context, id + "cutSpaces", { "tools" : qUnion([space, qCreatedBy(id + "spaces", EntityType.BODY)]),
        "targets" : body, "operationType" : BooleanOperationType.SUBTRACTION });
    if (size(evaluateQuery(context, body)) != 1)
        throw regenError("Bevel tooth spaces did not leave one solid.");
    var xf = toWorld(place);
    if (zSign < 0)
        xf = xf * scaleNonuniformly(1, 1, -1, coordSystem(axis.origin, vector(1, 0, 0), axis.direction));
    opTransform(context, id + "move", { "bodies" : body,
        "transform" : xf * rotationAround(axis, (spin + PI / cone.teeth) * radian) });
    setProperty(context, { "entities" : body, "propertyType" : PropertyType.NAME, "value" : partName });
    opMateConnector(context, id + "mc", { "coordSystem" : place, "owner" : body });
    return body;
}

// Apex at the origin. Pinion tooth on +X. Gear axis is Z turned toward +X by the shaft angle,
// and the gear is spun half a pitch so a space meets that tooth.
function buildBevelSet(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const module = mm(definition.module);
    const z1 = definition.bevelPinionTeeth;
    const z2 = definition.bevelGearTeeth;
    const sigma = definition.shaftAngle / radian;
    const face = mm(definition.height);
    const alpha = definition.pressureAngle / radian;
    const ratio = z2 / z1;
    const denom = ratio + fsCos(sigma);
    var delta1 = PI / 2;
    if (abs(denom) >= 1e-6)
        delta1 = fsAtan(fsSin(sigma) / denom);
    const delta2 = sigma - delta1;
    const minA = 5 * PI / 180;
    const maxA = 85 * PI / 180;
    if (delta1 < minA || delta1 > maxA || delta2 < minA || delta2 > maxA)
        throw regenError("One pitch angle is outside 5 to 85 degrees. Change the tooth counts or the shaft angle.");
    const pinion = bevelCone(module, z1, alpha, definition.clearance, definition.flankPoints, delta1, face);
    const gear = bevelCone(module, z2, alpha, definition.clearance, definition.flankPoints, delta2, face);
    var axle = 0;
    if (definition.axleHole)
    {
        axle = mm(definition.axleDiameter) / 2;
        if (axle >= pinion.rootR * pinion.scale || axle >= gear.rootR * gear.scale)
            throw regenError("Axle hole does not fit inside the small end of a bevel.");
    }
    const world = coordSystem(vector(0, 0, 0) * meter, vector(1, 0, 0), vector(0, 0, 1));
    const pinionBody = buildStraightBevel(context, id + "pin", pinion, 0, 1, world, "Bevel pinion");
    // Space center sits half a pitch off the tooth. Spin brings it onto +X.
    const gearBody = buildStraightBevel(context, id + "gear", gear, -PI / z2, 1, world, "Bevel gear");
    if (axle > 0)
    {
        cutAxle(context, id + "pinBore", pinionBody, world, axle, max(pinion.webZ, abs(pinion.tipZ)) + face);
        cutAxle(context, id + "gearBore", gearBody, world, axle, max(gear.webZ, abs(gear.tipZ)) + face);
    }
    const gearFrame = coordSystem(vector(0, 0, 0) * meter, vector(-fsCos(sigma), 0, fsSin(sigma)), vector(fsSin(sigma), 0, fsCos(sigma)));
    opTransform(context, id + "mesh", {
            "bodies" : qUnion([gearBody, qCreatedBy(id + "gear" + "mc", EntityType.BODY)]),
            "transform" : toWorld(gearFrame)
        });
    var xf = toWorld(place);
    if (zSign < 0)
        xf = xf * scaleNonuniformly(1, 1, -1, world);
    opTransform(context, id + "place", {
            "bodies" : qUnion([
                        pinionBody,
                        qCreatedBy(id + "pin" + "mc", EntityType.BODY),
                        gearBody,
                        qCreatedBy(id + "gear" + "mc", EntityType.BODY)
                    ]),
            "transform" : xf
        });
    const coneR = pinion.pitchR / fsSin(delta1);
    setVariable(context, prefix ~ "PinionPitchDiameter", pinion.d * millimeter);
    setVariable(context, prefix ~ "GearPitchDiameter", gear.d * millimeter);
    setVariable(context, prefix ~ "PinionPitchAngle", delta1 * radian);
    setVariable(context, prefix ~ "GearPitchAngle", delta2 * radian);
    setVariable(context, prefix ~ "ConeDistance", coneR * millimeter);
    setVariable(context, prefix ~ "ShaftAngle", definition.shaftAngle);
}

function buildBevelGear(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number, prefix is string)
{
    const module = mm(definition.module);
    const face = mm(definition.height);
    const cone = bevelCone(module, definition.numTeeth, definition.pressureAngle / radian, definition.clearance, definition.flankPoints, definition.pitchAngle / radian, face);
    const bodyQ = buildStraightBevel(context, id + "gear", cone, 0, zSign, place, "Bevel gear");
    if (definition.axleHole)
    {
        cutAxle(context, id + "bore", bodyQ, place, mm(definition.axleDiameter) / 2, max(cone.webZ, abs(cone.tipZ)) + face);
        if (size(evaluateQuery(context, bodyQ)) != 1)
            throw regenError("Axle hole must leave one bevel gear solid.");
    }
    setVariable(context, prefix ~ "PitchDiameter", cone.d * millimeter);
    setVariable(context, prefix ~ "PitchAngle", definition.pitchAngle);
}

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

// The physical ring root is the outer land of a tooth SPACE. In the frame
// of the involute tangent, its point is (base, -base * roll); the fillet
// center is one radius to its left and lies on the circle of radius R - f.
function planetaryRingFillet(flank is map, rootRadius is number, radius is number) returns map
{
    const base = flank.radius;
    const centerRadius = rootRadius - radius;
    if (centerRadius < base)
        throw regenError("Ring root fillet leaves no tangent working flank.", ["ringRootFillet"]);
    const offset = sqrt((centerRadius - base) * (centerRadius + base));
    const roll = (radius + offset) / base;
    if (roll * roll <= flank.start || roll * roll >= flank.end)
        throw regenError("Ring root fillet consumes the working flank or is too small to resolve.", ["ringRootFillet"]);
    const tangent = flank.rotation + roll;
    const center = rot2(v2(base, -offset), tangent);
    const landAngle = fsAtan2(center[1], center[0]);
    if (landAngle >= -1e-10)
        throw regenError("Opposing ring root fillets consume the root land.", ["ringRootFillet"]);
    const start = tangent - PI / 2;
    return { "kind" : "arc", "role" : "ringFillet", "radius" : radius, "center" : center,
        "start" : start, "span" : landAngle - start, "landAngle" : landAngle, "rollSquared" : roll * roll };
}

// eta is the angle of a planet tip point relative to the line of centers.
// Eliminating carrier rotation gives its ring angle delta - k*eta, modulo
// one ring pitch. The whole tip land sweeps +/- k*planetHalfAngle about it.
// The constant gear placement phases cancel for a tooth-space-centered ring.
function ringTipSection(eta is number, mesh is map) returns map
{
    const tip = rot2(v2(mesh.planetRadius, 0), eta) + v2(mesh.orbit, 0);
    const r = norm(tip);
    const phase = fsAtan2(tip[1], tip[0]) - mesh.ratio * eta;
    const reach = abs(phase - mesh.pitch * round(phase / mesh.pitch)) + mesh.halfLand;
    // Circle intersection in half-angle form avoids acos near 1. The
    // available angular half-width increases inwards along the fillet.
    const dr = r - mesh.centerRadius;
    const chordSquared = max(0, (mesh.fillet - dr) * (mesh.fillet + dr));
    const width = mesh.landHalf + 2 * fsAsin(sqrt(chordSquared / (4 * r * mesh.centerRadius)));
    return { "phase" : phase, "reach" : reach, "width" : width };
}

// On each interval phase is monotone. Bound its maximum wrapped distance
// from a tooth-space center and compare to the narrowest opening there.
function checkRingTipInterval(mesh is map, start is number, end is number)
{
    var pending = [{ "a" : start, "b" : end, "left" : ringTipSection(start, mesh),
            "right" : ringTipSection(end, mesh), "depth" : 0 }];
    while (size(pending) > 0)
    {
        const part = pending[size(pending) - 1];
        pending = resize(pending, size(pending) - 1);
        const left = part.left;
        const right = part.right;
        if (left.reach > left.width + mesh.epsilon || right.reach > right.width + mesh.epsilon)
            throw regenError("The planet tip interferes with the filleted ring tooth space during rotation.", ["ringRootFillet"]);
        const crossesTooth = round(left.phase / mesh.pitch) != round(right.phase / mesh.pitch);
        const upper = crossesTooth ? mesh.pitch / 2 + mesh.halfLand : max(left.reach, right.reach);
        if (upper <= left.width + mesh.epsilon)
            continue;
        if (part.depth >= 24)
            throw regenError("Planet-tip clearance at this ring root fillet is too close to resolve.", ["ringRootFillet"]);
        const mid = (part.a + part.b) / 2;
        const middle = ringTipSection(mid, mesh);
        pending = append(pending, { "a" : part.a, "b" : mid, "left" : left, "right" : middle, "depth" : part.depth + 1 });
        pending = append(pending, { "a" : mid, "b" : part.b, "left" : middle, "right" : right, "depth" : part.depth + 1 });
    }
}

function checkPlanetaryRingFillet(ring is map, planet is map, orbit is number)
{
    if (!(orbit > 0))
        throw regenError("Planet-tip clearance requires a positive carrier radius. Check the planetary tooth counts and shifts.");
    const ringRadius = ring.size.da / 2;
    const planetRadius = planet.size.da / 2;
    const epsilon = 1e-9 * ring.size.mn;
    if (orbit + planetRadius > ringRadius + epsilon)
        throw regenError("The planet tips extend beyond the ring root circle.", ["ringRootFillet"]);
    const joinRadius = sqrt(ring.flank.base ^ 2 + ring.flank.high ^ 2);
    if (orbit + planetRadius < joinRadius)
        return;
    const ratio = planet.spur.teeth / ring.spur.teeth;
    var filletArc;
    for (var piece in ring.spur.cell)
        if (piece.role == "ringFillet")
            filletArc = piece;
    var planetHalf;
    for (var piece in planet.spur.cell)
        if (piece.role == "tipLand")
            planetHalf = piece.span / 2;
    const mesh = { "planetRadius" : planetRadius, "orbit" : orbit, "pitch" : 2 * PI / ring.spur.teeth,
        "ratio" : ratio, "halfLand" : ratio * planetHalf, "centerRadius" : ringRadius - filletArc.radius,
        "fillet" : filletArc.radius, "landHalf" : -filletArc.landAngle, "epsilon" : epsilon / ringRadius };
    const end = fsAcos((joinRadius ^ 2 - orbit ^ 2 - planetRadius ^ 2) / (2 * orbit * planetRadius));
    // d(phase)/d(eta) = 1/2 + (planetRadius^2 - orbit^2)/(2*r^2) - ratio.
    // At most one stationary point lies on this positive half of the cycle.
    if (2 * ratio != 1)
    {
        const criticalR2 = (planetRadius ^ 2 - orbit ^ 2) / (2 * ratio - 1);
        if (criticalR2 > joinRadius ^ 2 && criticalR2 < (orbit + planetRadius) ^ 2)
        {
            const critical = fsAcos((criticalR2 - orbit ^ 2 - planetRadius ^ 2) / (2 * orbit * planetRadius));
            checkRingTipInterval(mesh, 0, critical);
            checkRingTipInterval(mesh, critical, end);
            return;
        }
    }
    checkRingTipInterval(mesh, 0, end);
}

const PLANET_SHIFT_BOUNDS = { (unitless) : [-1.5, 0, 2] } as RealBoundSpec;

function invOf(a is number) returns number
{
    return fsTan(a) - a;
}

// Arc thickness of a tooth at radius ra. Lengths are in modules.
function tipLandModules(teeth is number, shift is number, alpha is number, ra is number) returns number
{
    const rb = teeth / 2 * fsCos(alpha);
    if (ra <= rb * 1.0001)
        return 10;
    const ar = fsAcos(rb / ra);
    const phi = PI / (2 * teeth) + 2 * shift * fsTan(alpha) / teeth + invOf(alpha) - invOf(ar);
    return phi * ra * 2;
}

// Shorten the addendum when a large profile shift would bring the tip to a point.
// Returns the addendum coefficient `head` (<= 0). Lengths are in modules.
function addendumHeadForTipLand(teeth is number, shift is number, alpha is number, minLand is number) returns number
{
    const rb = teeth / 2 * fsCos(alpha);
    const raStd = teeth / 2 + 1 + shift;
    if (tipLandModules(teeth, shift, alpha, raStd) >= minLand)
        return 0;
    var lo = rb * 1.002;
    var hi = raStd;
    for (var i = 0; i < 40; i += 1)
    {
        const mid = (lo + hi) / 2;
        if (tipLandModules(teeth, shift, alpha, mid) > minLand)
            lo = mid;
        else
            hi = mid;
    }
    const ra = (lo + hi) / 2;
    return ra - teeth / 2 - 1 - shift;
}

// Pick sun, planet, and ring profile shifts so both meshes share one center distance.
// The free split is chosen to keep the largest shift as small as possible.
function balancePlanetaryShifts(zs is number, zp is number, zr is number, alpha is number) returns map
{
    const cosA = fsCos(alpha);
    const tanA = fsTan(alpha);
    const extPitch = (zs + zp) / 2;
    const intPitch = (zr - zp) / 2;
    if (intPitch <= 0)
        return { "ok" : false };
    const aMin = intPitch * cosA + 0.02;
    const aMax = max(extPitch, intPitch) * 1.25;
    var best = { "ok" : false, "spread" : 1e9 };
    for (var i = 0; i <= 40; i += 1)
    {
        const a = aMin + (aMax - aMin) * i / 40;
        const extArg = extPitch * cosA / a;
        const intArg = intPitch * cosA / a;
        if (extArg <= 0.55 || extArg >= 0.999 || intArg <= 0.55 || intArg >= 0.999)
            continue;
        const aWe = fsAcos(extArg);
        const aWi = fsAcos(intArg);
        const sExt = (invOf(aWe) - invOf(alpha)) * (zs + zp) / (2 * tanA);
        const sInt = (invOf(aWi) - invOf(alpha)) * (zr - zp) / (2 * tanA);
        var bestXp = 0;
        var bestM = 1e9;
        for (var k = 0; k <= 80; k += 1)
        {
            const xp = -1.5 + 3.5 * k / 80;
            const xs = sExt - xp;
            const xr = sInt + xp;
            const spread = max(abs(xs), max(abs(xp), abs(xr)));
            if (spread < bestM)
            {
                bestM = spread;
                bestXp = xp;
            }
        }
        if (bestM < best.spread)
            best = { "ok" : true, "xs" : sExt - bestXp, "xp" : bestXp, "xr" : sInt + bestXp, "spread" : bestM, "aOverM" : a };
    }
    return best;
}

predicate planetaryRootParameters(definition is map)
{
    annotation { "Name" : "Generate sun and planet roots", "Default" : false }
    definition.generatedRoots is boolean;
    if (definition.generatedRoots)
    {
        annotation { "Name" : "Sun cutter tip radius / module" }
        isReal(definition.sunCutterTip, { (unitless) : [0, 0, 1] } as RealBoundSpec);
        annotation { "Name" : "Planet cutter tip radius / module" }
        isReal(definition.planetCutterTip, { (unitless) : [0, 0, 1] } as RealBoundSpec);
    }
    annotation { "Name" : "Ring root fillet radius", "Description" : "Finished radius at the bottom of each internal tooth space. Zero keeps sharp corners." }
    isLength(definition.ringRootFillet, { (millimeter) : [0, 0, 500] } as LengthBoundSpec);
}

// Read the limits from the same tooth cell that will be extruded. The
// involute equation uses squared roll angle. Linear roll is measured in mm.
function planetaryProfile(built is map, generated is boolean, cutterTip is number) returns map
{
    built.spur.undercut = generated;
    built.spur.cutterTip = cutterTip;
    built.spur.cell = smoothSpurCell(built.spur);
    for (var span in built.spur.cell)
    {
        const eq = span.equation;
        if (eq is map && eq.kind == "involute")
        {
            built.flank = { "base" : eq.radius, "low" : eq.radius * sqrt(eq.start),
                "high" : eq.radius * sqrt(eq.end) };
            return built;
        }
    }
    throw regenError("Planetary tooth has no working involute.");
}

// Along the line of action, use the planet's roll as the coordinate.
// The mate rolls in the opposite direction on the sun and in the same
// direction on the internal ring. Intersect both finite flank intervals.
function planetaryMesh(planet is map, mate is map, center is number, basePitch is number, internal is boolean) returns map
{
    const baseSpan = internal ? mate.base - planet.base : mate.base + planet.base;
    if (center < baseSpan)
        return { "ratio" : 0, "tangent" : false };
    const span = sqrt((center - baseSpan) * (center + baseSpan));
    const mateStart = internal ? mate.low - span : span - mate.high;
    const mateEnd = internal ? mate.high - span : span - mate.low;
    const length = max(0, min(planet.high, mateEnd) - max(planet.low, mateStart));
    const tol = 1e-9 * basePitch;
    return { "ratio" : length / basePitch, "tangent" : true,
        "mateTipAtPlanetRoot" : mateStart < planet.low - tol,
        "planetTipAtMateRoot" : planet.high > mateEnd + tol };
}

function planetaryMeshWarning(mesh is map, mate is string) returns string
{
    if (!mesh.tangent)
        return " The planet and " ~ mate ~ " base circles have no common line of action at the carrier radius.";
    var message = "";
    if (mesh.mateTipAtPlanetRoot)
        message = message ~ " The " ~ mate ~ " tip extends past the planet's working involute into its root region.";
    if (mesh.planetTipAtMateRoot)
        message = message ~ " The planet tip extends past the " ~ mate ~ "'s working involute into its root region.";
    if (mesh.ratio < 1 - 1e-9)
        message = message ~ " The planet and " ~ mate ~ " have a usable contact ratio below one.";
    return message;
}

function buildPlanetary(context is Context, id is Id, definition is map, place is CoordSystem, zSign is number)
{
    const module = mm(definition.module);
    const alpha = definition.pressureAngle / radian;
    const zs = definition.sunTeeth;
    const zp = definition.planetTeeth;
    var zr = zs + 2 * zp;
    if (definition.ringTeeth != 0)
        zr = definition.ringTeeth;
    if (zr <= zp)
        throw regenError("The ring needs more teeth than a planet.");
    var warning = "";
    var xs = 0;
    var xp = 0;
    var xr = 0;
    if (definition.matchCenters)
    {
        const solved = balancePlanetaryShifts(zs, zp, zr, alpha);
        if (!solved.ok)
            throw regenError("No profile shift makes the sun and the ring share a center distance.");
        xs = solved.xs;
        xp = solved.xp;
        xr = solved.xr;
        if (solved.spread > 1)
            warning = warning ~ " The profile shifts are large. Tooth tips are shortened so they keep a land.";
    }
    else
    {
        xs = definition.sunShift;
        xp = definition.planetShift;
        xr = definition.ringShift;
    }
    const count = definition.planetCount;
    if ((zs + zr) % count != 0)
        warning = warning ~ " Sun teeth plus ring teeth is not divisible by the planet count. Planets are snapped onto the nearest mesh slots.";
    const sunDist = externalCenter(module, alpha, zs, zp, xs, xp);
    const ringDist = internalCenter(module, alpha, zr, zp, xr, xp);
    if (abs(sunDist - ringDist) > module * 1e-3)
        warning = warning ~ " Sun-planet and planet-ring center distances differ. Adjust the profile shifts.";

    const positions = zs + zr;
    var orbits = [];
    var used = {};
    for (var index = 0; index < count; index += 1)
    {
        var slot = round(index * positions / count) % positions;
        while (used[toString(slot)] == true)
            slot = (slot + 1) % positions;
        used[toString(slot)] = true;
        orbits = append(orbits, slot * 360 / positions);
    }

    const carrier = definition.carrierAngle / degree;
    const spin = 1 - zr / zp;
    const depth = zSign * definition.height;
    const n = 10;
    const sunHead = addendumHeadForTipLand(zs, xs, alpha, 0.25);
    const planetHead = addendumHeadForTipLand(zp, xp, alpha, 0.25);
    const generated = definition.generatedRoots == true;
    const sunBuilt = planetaryProfile(involuteProfile(module, zs, alpha, xs, 0.25, sunHead, 0, 0, false, false, n),
        generated, generated ? module * definition.sunCutterTip : 0);
    const planetBuilt = planetaryProfile(involuteProfile(module, zp, alpha, xp, 0.25, planetHead, 0, 0, false, false, n),
        generated, generated ? module * definition.planetCutterTip : 0);
    // Internal tooth: FCGear swaps addendum and clearance. Defaults there are head -0.4 and clearance 0.25.
    var ringProfile = involuteProfile(module, zr, alpha, xr, -0.4, 0.25, 0, 0, false, false, n);
    const ringFillet = definition.ringRootFillet == undefined ? 0 : mm(definition.ringRootFillet);
    ringProfile.spur.ringRootFillet = ringFillet;
    const ringTooth = planetaryProfile(ringProfile, false, 0);
    if (ringFillet > 0)
        checkPlanetaryRingFillet(ringTooth, planetBuilt, sunDist);
    const basePitch = PI * module * fsCos(alpha);
    const sunMesh = planetaryMesh(planetBuilt.flank, sunBuilt.flank, sunDist, basePitch, false);
    const ringMesh = planetaryMesh(planetBuilt.flank, ringTooth.flank, sunDist, basePitch, true);
    warning = warning ~ planetaryMeshWarning(sunMesh, "sun") ~ planetaryMeshWarning(ringMesh, "ring");
    if (ringTooth.size.df < ringTooth.size.dg)
        warning = warning ~ " The internal ring tip extends below its base circle. Check the radial tip transition for clearance.";
    if (warning != "")
        reportFeatureWarning(context, id, warning);
    const ringOuter = zr * module / 2 + mm(definition.thickness);
    var ringMax = 0;
    for (var p in ringTooth.pts)
        ringMax = max(ringMax, norm(p));
    if (ringMax >= ringOuter - 0.05)
        throw regenError("Ring thickness does not clear the teeth.");

    const sunAngle = carrier * (zs + zr) / zs;
    const sunPlace = shiftedPlace(place, 0, 0, sunAngle);
    makeSolid(context, id + "sun", [{ "pts" : sunBuilt.pts, "spur" : sunBuilt.spur, "z" : 0 * millimeter, "angle" : 0, "depth" : depth }], [], sunPlace, "Sun");

    const ringAngle = 180 * (zp + 1) / zr;
    const ringPlace = shiftedPlace(place, 0, 0, ringAngle);
    const ringBody = makeSolid(context, id + "ring", [{ "pts" : ringTooth.pts, "spur" : ringTooth.spur, "z" : 0 * millimeter, "angle" : 0, "depth" : depth }], [{ "center" : v2(0, 0), "radius" : ringOuter }], ringPlace, "Ring");
    cutRingEndChamfers(context, id + "ringChamfers", ringBody, ringPlace, zSign, ringOuter, ringTooth.size.df / 2, definition);

    for (var i = 0; i < count; i += 1)
    {
        const orbit = orbits[i] + carrier;
        const spinDeg = orbit * spin + 180 * (zp + 1) / zp;
        const planetPlace = shiftedPlace(place, sunDist, orbit, spinDeg);
        makeSolid(context, id + ("planet" ~ i), [{ "pts" : planetBuilt.pts, "spur" : planetBuilt.spur, "z" : 0 * millimeter, "angle" : 0, "depth" : depth }], [], planetPlace, "Planet " ~ (i + 1));
    }

    setVariable(context, definition.varPrefix ~ "SunPlanetContactRatio", sunMesh.ratio);
    setVariable(context, definition.varPrefix ~ "PlanetRingContactRatio", ringMesh.ratio);
    setVariable(context, definition.varPrefix ~ "RingTeeth", zr);
    setVariable(context, definition.varPrefix ~ "SunShift", xs);
    setVariable(context, definition.varPrefix ~ "PlanetShift", xp);
    setVariable(context, definition.varPrefix ~ "RingShift", xr);
    setVariable(context, definition.varPrefix ~ "CenterDistance", sunDist * millimeter);
    setVariable(context, definition.varPrefix ~ "RingCenterDistance", ringDist * millimeter);
    setVariable(context, definition.varPrefix ~ "RatioRingFixed", (zs + zr) / zs);
    setVariable(context, definition.varPrefix ~ "RatioCarrierFixed", -zr / zs);
}

export function planetaryEditLogic(context is Context, id is Id, oldDefinition is map, definition is map,
                                  isCreating is boolean, specifiedParameters is map) returns map
{
    if (!isCreating)
        return definition;

    if (specifiedParameters.generatedRoots != true)
        definition.generatedRoots = true;
    if (specifiedParameters.sunCutterTip != true)
        definition.sunCutterTip = DEFAULT_SPUR_CUTTER_TIP_COEFFICIENT;
    if (specifiedParameters.planetCutterTip != true)
        definition.planetCutterTip = DEFAULT_SPUR_CUTTER_TIP_COEFFICIENT;
    return definition;
}

annotation { "Feature Type Name" : "Planetary gear", "Feature Name Template" : "Planetary #sunTeeth : #planetTeeth",
    "Editing Logic Function" : "planetaryEditLogic" }
export const planetaryGear = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
        gearPlacementParameters(definition);
        annotation { "Name" : "Module" }
        isLength(definition.module, MODULE_BOUNDS);
        annotation { "Name" : "Pressure angle" }
        isAngle(definition.pressureAngle, GEAR_PRESSURE_ANGLE_BOUNDS);
        annotation { "Name" : "Sun teeth" }
        isInteger(definition.sunTeeth, { (unitless) : [6, 18, 200] } as IntegerBoundSpec);
        annotation { "Name" : "Planet teeth" }
        isInteger(definition.planetTeeth, { (unitless) : [6, 24, 200] } as IntegerBoundSpec);
        annotation { "Name" : "Ring teeth (0 = sun + 2 x planet)" }
        isInteger(definition.ringTeeth, { (unitless) : [0, 0, 300] } as IntegerBoundSpec);
        annotation { "Name" : "Planets" }
        isInteger(definition.planetCount, { (unitless) : [1, 3, 8] } as IntegerBoundSpec);
        annotation { "Name" : "Face width" }
        isLength(definition.height, WIDTH_BOUNDS);
        annotation { "Name" : "Ring thickness" }
        isLength(definition.thickness, WIDTH_BOUNDS);
        annotation { "Name" : "Carrier angle" }
        isAngle(definition.carrierAngle, { (degree) : [-360, 0, 360] } as AngleBoundSpec);
        planetaryRootParameters(definition);
        ringChamferParameters(definition);
        annotation { "Name" : "Match center distance" }
        definition.matchCenters is boolean;
        if (!definition.matchCenters)
        {
            annotation { "Name" : "Sun profile shift" }
            isReal(definition.sunShift, PLANET_SHIFT_BOUNDS);
            annotation { "Name" : "Planet profile shift" }
            isReal(definition.planetShift, PLANET_SHIFT_BOUNDS);
            annotation { "Name" : "Ring profile shift" }
            isReal(definition.ringShift, PLANET_SHIFT_BOUNDS);
        }
        annotation { "Name" : "Variable prefix", "Default" : "planet" }
        definition.varPrefix is string;
    }
    {
        buildPlanetary(context, id, definition, placeOf(context, definition), 1);
    });

function shiftedPlace(base is CoordSystem, radius is number, orbitDeg is number, spinDeg is number) returns CoordSystem
{
    const orbit = orbitDeg * PI / 180;
    const local = v2(radius * fsCos(orbit), radius * fsSin(orbit));
    // A CoordSystem stores origin, xAxis, and zAxis. Y is their cross product.
    const yDir = cross(base.zAxis, base.xAxis);
    const origin = base.origin + base.xAxis * local[0] * millimeter + yDir * local[1] * millimeter;
    const spunX = rot2(v2(1, 0), spinDeg * PI / 180);
    const xAxis = normalize(base.xAxis * spunX[0] + yDir * spunX[1]);
    return coordSystem(origin, xAxis, base.zAxis);
}
