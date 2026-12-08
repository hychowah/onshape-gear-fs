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
