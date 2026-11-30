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
