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
