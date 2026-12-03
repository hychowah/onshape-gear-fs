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
