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
        annotation { "Name" : "Location", "Filter" : BodyType.MATE_CONNECTOR, "MaxNumberOfPicks" : 1 }
        definition.location is Query;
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
        buildPlanetary(context, id, definition, placeOf(context, definition.location), 1);
    });
