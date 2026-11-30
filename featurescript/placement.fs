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
