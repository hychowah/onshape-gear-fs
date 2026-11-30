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
