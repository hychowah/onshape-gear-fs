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
