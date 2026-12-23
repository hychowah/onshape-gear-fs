"""Evaluate the math in cycloidal_drive.fs and compare it with independent geometry."""
import math
from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "cycloidal_drive.fs").read_text()
# ring radius, pin radius, eccentricity, ring pins: published and trial designs.
DESIGNS = ((31, 2.5, 1, 21), (45, 6.5, 1.5, 16), (33, 4, 1, 20), (50, 2.5, 0.8, 40), (80, 10, 5, 9), (38.5, 3.5, 3, 11))


class Reject(Exception):
    pass


def reject(message, parameters):
    raise Reject(message)


def load(*names):
    """Translate plain-number helpers line by line. Their indentation is already valid Python."""
    env = {"PI": math.pi, "radian": 1, "cos": math.cos, "sin": math.sin, "sqrt": math.sqrt, "max": max,
           "append": lambda items, item: items + [item], "regenError": reject,
           "CYCLOID_FIT_ESTIMATE": float(re.search(r"CYCLOID_FIT_ESTIMATE = ([\d.]+);", SOURCE)[1])}
    for name in names:
        head, body = re.search(rf"^function {name}\((.*?)\) returns \w+\n\{{\n(.*?)^\}}", SOURCE, re.M | re.S).groups()
        lines = []
        for line in body.splitlines():
            if line.strip() in ("{", "}") or line.strip().startswith("//"):
                continue
            line = line.rstrip(";")
            line = re.sub(r"for \(var (\w+) = (.+?); \1 <= (.+?); \1 \+= 1\)", r"for \1 in range(\2, \3 + 1):", line)
            line = re.sub(r"\b(const|var) (\w+ =)", r"\2", line)
            line = re.sub(r"\b(if|while) \((.*)\)$", r"\1 \2:", line)
            line = re.sub(r"\]\.(\w+)", r"]['\1']", line).replace("^", "**").replace("throw ", "")
            lines.append(line)
        exec(f"def {name}({re.sub(r' is [A-Za-z]+', '', head)}):\n" + "\n".join(lines), env)
    return [env[name] for name in names]


point, min_radius, lobe, index_steps, free_play = load(
    "cycloidPoint", "cycloidMinRadius", "cycloidLobe", "cycloidIndexSteps", "cycloidFreePlay")


def shin_kwon(r, p, e, n, f):
    # Mech. Mach. Theory 41 (2006), Eqs. 12-13.
    psi = math.atan2(math.sin((1 - n) * f), r / (e * n) - math.cos((1 - n) * f))
    return (r * math.cos(f) - p * math.cos(f + psi) - e * math.cos(n * f),
            -r * math.sin(f) + p * math.sin(f + psi) + e * math.sin(n * f))


class CycloidalDriveTests(unittest.TestCase):
    def test_outline_matches_shin_and_kwon(self):
        for r, p, e, n in DESIGNS:
            for i in range(720):
                t = i * math.tau / 720
                q = point(r, p, e, n, t)
                self.assertLess(math.dist((q["x"], q["y"]), shin_kwon(r, p, e, n, -t)), 1e-10)

    def test_slope_matches_finite_difference(self):
        for r, p, e, n in DESIGNS:
            for i in range(50):
                t, h = i * 0.37, 1e-6
                a, b, q = point(r, p, e, n, t - h), point(r, p, e, n, t + h), point(r, p, e, n, t)
                self.assertAlmostEqual((b["x"] - a["x"]) / (2 * h), q["dx"], delta=1e-5 * r * n)
                self.assertAlmostEqual((b["y"] - a["y"]) / (2 * h), q["dy"], delta=1e-5 * r * n)

    def test_undercut_limit_matches_sampled_curvature(self):
        for n in (4, 6, 11, 21, 61, 121):
            for k in (0.05, 0.2, 0.35, 0.45, 0.55, 0.7, 0.9):
                smallest = math.inf
                for i in range(20001):
                    c = i / 10000 - 1
                    bend = 1 + n * k * k - k * (1 + n) * c
                    if bend > 1e-9:
                        smallest = min(smallest, (1 + k * k - 2 * k * c) ** 1.5 / bend)
                self.assertAlmostEqual(min_radius(1, k / n, n) / smallest, 1, delta=1e-5)

    def test_discs_run_with_the_predicted_clearance(self):
        # Follow both discs through a turn. Every ring pin must see the outline exactly
        # one pin radius plus clearance away, measured along the contact normal.
        for r, p, e, n in DESIGNS:
            z = n - 1
            for reduction, offset in ((0, 0), (0.03, 0), (0, 0.05), (0.02, 0.03)):
                k = n * e / (r - reduction)
                floor = offset + reduction * math.sqrt(1 - k * k)
                for crank in (0, 0.7, math.pi, 2.9 + math.pi):
                    cx, cy = e * math.cos(crank), e * math.sin(crank)
                    for i in range(n):
                        a = math.tau * i / n
                        q = point(r - reduction, p + offset, e, n, a + crank / z)
                        c, s = math.cos(crank / z), math.sin(crank / z)
                        x, y = cx + c * q["x"] + s * q["y"], cy - s * q["x"] + c * q["y"]
                        gap = math.dist((x, y), (r * math.cos(a), r * math.sin(a))) - p
                        self.assertGreater(gap, floor - 1e-4)
                        self.assertLess(gap, offset + reduction + 1e-4)

    def test_second_disc_is_always_the_same_part(self):
        for z in range(3, 121):
            half = math.pi / z
            for holes in range(3, 25):
                steps = index_steps(z, holes)
                if steps:
                    # Turning by whole hole pitches must shift the lobes by half a pitch.
                    lobes = (math.tau * steps / holes + half) / (2 * half)
                else:
                    # Lobe phases measured from the holes must be mirror images.
                    phase = -math.pi / (2 * z)
                    lobes = (-phase + (-phase - half)) / (2 * half)
                self.assertAlmostEqual(lobes, round(lobes), delta=1e-6)
        self.assertEqual(index_steps(20, 8), 1)
        self.assertEqual(index_steps(20, 6), 0)

    def test_free_play(self):
        self.assertAlmostEqual(free_play(30.97, 1, 21, 0.03, 0, 20, 0.05), 0.413, delta=1e-3)
        # Offset term equals Sensinger 2010 Eq. 9, +/- clearance / (e z).
        self.assertAlmostEqual(math.radians(free_play(31, 1, 21, 0, 0.03, 20, 0)), 2 * 0.03 / 20)

    def test_lobe_is_dense_enough_and_closes(self):
        for r, p, e, n in DESIGNS:
            pts = lobe(r, p, e, n)
            count = len(pts) - 1
            self.assertIn(count, (32, 64, 128, 256))
            turn = math.tau / (n - 1)
            a, b = pts[0], pts[-1]
            self.assertAlmostEqual(a["x"] * math.cos(turn) - a["y"] * math.sin(turn), b["x"], delta=1e-9)
            self.assertAlmostEqual(a["x"] * math.sin(turn) + a["y"] * math.cos(turn), b["y"], delta=1e-9)
            # Cubic Hermite midpoints on the same grid bound the interpolation error.
            h = turn / count
            for i in range(count):
                u, v, m = pts[i], pts[i + 1], point(r, p, e, n, (i + 0.5) * h)
                error = math.dist(((u["x"] + v["x"]) / 2 + h * (u["dx"] - v["dx"]) / 8,
                                   (u["y"] + v["y"]) / 2 + h * (u["dy"] - v["dy"]) / 8), (m["x"], m["y"]))
                self.assertLess(error, 0.001)
        with self.assertRaises(Reject):
            lobe(31, 2.5, 1.4749, 21)

    def test_dialog_visibility_uses_only_boolean_or_enum_parameters(self):
        # Onshape can execute the function even when it cannot build its dialog.
        dialog = SOURCE.split("precondition", 1)[1].split("const m = cycloidModel(definition);", 1)[0]
        enums = set(re.findall(r"\benum\s+(\w+)", SOURCE))
        for branch in re.finditer(r"\bif\s*\(([^{};]*)\)", dialog):
            prior = dict(re.findall(r"definition\.(\w+)\s+is\s+(\w+);", dialog[:branch.start()]))
            for field in re.findall(r"definition\.(\w+)", branch[1]):
                self.assertIn(prior.get(field), enums | {"boolean"}, branch[0])

    def test_independent_feature_studio(self):
        self.assertTrue(SOURCE.startswith("FeatureScript "))
        self.assertIn("export const cycloidalDrive", SOURCE)
        self.assertNotIn("cycloidalDrive", (ROOT / "gear.fs").read_text())
        dialog, tail = SOURCE.split("precondition", 1)[1].split("const m = cycloidModel(definition);")
        defaults = set(re.findall(r'"(\w+)" : ', tail[tail.index('"location" : qNothing()'):]))
        self.assertEqual(set(re.findall(r"definition\.(\w+)", dialog)), defaults)
        self.assertLessEqual(set(re.findall(r"definition\.(\w+)", SOURCE)), defaults)


if __name__ == "__main__":
    unittest.main()
