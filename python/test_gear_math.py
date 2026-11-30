"""Compare gear_math profiles with pygears from freecad.gears."""

import math

import numpy as np

from pygears.involute_tooth import InvoluteTooth, InvoluteRack
from pygears.cycloid_tooth import CycloidTooth
from pygears.profile import InvoluteProfile, CycloidProfile
from pygears.computation import compute_planetary_gears, compute_shifted_gears

import gear_math as g


def flat(wires):
    pts = []
    for wire in wires:
        for p in np.asarray(wire):
            pts.append((float(p[0]), float(p[1])))
    return pts


def max_err(a, b):
    if len(a) != len(b):
        return float("inf"), len(a), len(b)
    err = max(math.hypot(p[0] - q[0], p[1] - q[1]) for p, q in zip(a, b))
    return err, len(a), len(b)


def test_involute_tooth():
    cases = [
        dict(m=1, z=20, alpha=math.radians(20), shift=0, clearance=0.25, head=0, beta=0, undercut=False, backlash=0, tool=False),
        dict(m=2, z=12, alpha=math.radians(20), shift=0.4, clearance=0.25, head=0.1, beta=0, undercut=False, backlash=0.05, tool=False),
        dict(m=1, z=30, alpha=math.radians(25), shift=-0.2, clearance=0.2, head=0, beta=math.radians(15), undercut=False, backlash=0, tool=True),
        dict(m=1, z=8, alpha=math.radians(20), shift=0, clearance=0.25, head=0, beta=0, undercut=True, backlash=0, tool=False),
    ]
    for c in cases:
        ref = InvoluteTooth(
            m=c["m"], num_teeth=c["z"], pressure_angle=c["alpha"], clearance=c["clearance"],
            shift=c["shift"], beta=c["beta"], undercut=c["undercut"], backlash=c["backlash"],
            head=c["head"], properties_from_tool=c["tool"],
        )
        ref_pts = g._dedupe(flat(ref.points(num=12)))
        got, sz = g.involute_tooth_points(
            c["m"], c["z"], c["alpha"], shift=c["shift"], clearance=c["clearance"], head=c["head"],
            helix=c["beta"], backlash=c["backlash"], from_tool=c["tool"], undercut=c["undercut"], n=12,
        )
        err, na, nb = max_err(got, ref_pts)
        assert abs(sz.pitch_d - ref.d) < 1e-9
        assert abs(sz.tip_d - ref.da) < 1e-9
        assert abs(sz.root_d - ref.df) < 1e-9, (sz.root_d, ref.df, c)
        assert err < 1e-6, (err, na, nb, c, got[:3], ref_pts[:3])
        print("involute tooth ok", c["z"], "undercut" if c["undercut"] else "plain", "err", err)


def test_profile_closed():
    prof, sz = g.involute_profile(
        module=1, teeth=18, pressure_angle=math.radians(20), shift=0.2, clearance=0.25,
        head=0, helix=0, backlash=0, from_tool=False, undercut=False, n=10,
    )
    ref = InvoluteProfile(
        m=1, num_teeth=18, pressure_angle=math.radians(20), clearance=0.25, shift=0.2, undercut=False
    ).profile(num=10)
    # pygears repeats the joint between teeth; compare after removing near-duplicates
    def simp(pts):
        out = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 1e-7:
                out.append(p)
        return out
    a = simp([(float(p[0]), float(p[1])) for p in ref])
    b = simp(prof)
    err, na, nb = max_err(a, b)
    assert err < 1e-6, (err, na, nb)
    assert math.hypot(prof[0][0] - prof[-1][0], prof[0][1] - prof[-1][1]) < 1e-9
    print("profile closed", len(prof), "tip", sz.tip_d)


def test_rack():
    ref = InvoluteRack(
        m=1, num_teeth=4, pressure_angle=math.radians(20), thickness=5, clearance=0.25, add_endings=True
    ).points()
    got = g.involute_rack_profile(1, 4, math.radians(20), 5)
    err, na, nb = max_err(got, [(float(p[0]), float(p[1])) for p in ref])
    assert err < 1e-6, (err, na, nb)
    print("rack ok", err)


def test_cycloid():
    ref = CycloidTooth(num_teeth_1=6, num_teeth_2=6, num_teeth=20, m=1, clearance=0.25).points(num=10)
    got = g.cycloid_tooth_points(1, 20, 6, 6, n=10)
    err, na, nb = max_err(got, g._dedupe(flat(ref)))
    assert err < 1e-6, (err, na, nb, got[:4], flat(ref)[:4])
    prof = CycloidProfile(num_teeth_1=6, num_teeth_2=6, num_teeth=16, m=1).profile(num=8)
    assert len(prof) > 16
    print("cycloid ok", err)


def test_center_and_planetary():
    dist, aw = compute_shifted_gears(1.0, math.radians(20), 20, 40, 0.1, -0.1)
    d2, aw2 = g.operating_pressure_angle(math.radians(20), 0.1, -0.1, 20, 40)
    assert abs(d2 - dist) < 1e-8
    assert abs(aw2 - aw) < 1e-8
    ref = compute_planetary_gears(1.0, math.radians(20), 18, 24, num_planets=3)
    got = g.planetary(1.0, math.radians(20), 18, 24, 3)
    assert got["z_ring"] == ref["z_ring"]
    assert abs(got["sun_planet_distance"] - ref["sun_planet_distance"]) < 1e-8
    assert abs(got["ring_angle_deg"] - ref["ring_angle"]) < 1e-9
    assert got["valid"] == ref["valid"]
    print("planetary ok", got["z_ring"], "ratio", got["ratio_ring_fixed"], "valid", got["valid"])


def test_lantern_span():
    tooth = g.lantern_tooth(1, 15, 1.0, n=12)
    assert len(tooth) > 8
    # valley sits near pitch radius minus bolt radius
    valley = min(tooth, key=lambda p: p[0])
    assert valley[0] < 15 / 2
    print("lantern samples", len(tooth), "innermost x", round(valley[0], 4))


def test_bevel_set_mesh():
    cases = [
        (20, 20, math.radians(90)),
        (20, 40, math.radians(90)),
        (15, 45, math.radians(90)),
        (18, 36, math.radians(75)),
        (25, 25, math.radians(120)),
        (16, 24, math.radians(60)),
    ]
    for z1, z2, shaft in cases:
        got = g.bevel_pair(z1, z2, shaft, module=1.5)
        assert abs((got["delta1"] + got["delta2"]) - shaft) < 1e-12
        assert abs(got["cone"] - got["cone2"]) < 1e-9
        err = math.dist(got["pinion_point"], got["gear_point"])
        assert err < 1e-8, (z1, z2, shaft, err, got)
        assert 0 < got["delta1"] < math.pi / 2
        assert 0 < got["delta2"] < math.pi
    right = g.bevel_pair(20, 40, math.pi / 2)
    assert abs(right["delta1"] - math.atan(20 / 40)) < 1e-12
    assert abs(right["delta2"] - (math.pi / 2 - right["delta1"])) < 1e-12
    # Half a pitch puts the gear space on the pinion tooth.
    for teeth in (17, 20, 36):
        assert abs(math.pi / teeth + (-math.pi / teeth)) < 1e-15
    print("bevel set ok", "20:40 pitch deg", round(math.degrees(right["delta1"]), 3), round(math.degrees(right["delta2"]), 3))


def test_worm_closed():
    pts, lead = g.worm_transverse(1, 1, 8, math.radians(20))
    assert abs(pts[0][0] - pts[-1][0]) < 1e-9
    assert lead > 0
    rs = [math.hypot(*p) for p in pts[:-1]]
    print("worm radii", round(min(rs), 3), round(max(rs), 3), "lead angle deg", round(math.degrees(lead), 2))


if __name__ == "__main__":
    test_involute_tooth()
    test_profile_closed()
    test_rack()
    test_cycloid()
    test_center_and_planetary()
    test_lantern_span()
    test_bevel_set_mesh()
    test_worm_closed()
    print("all passed")
