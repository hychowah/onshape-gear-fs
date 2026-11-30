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
