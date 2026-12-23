"""Check both feature dialogs and the local-axis translation in the export."""
from pathlib import Path
import re
from types import SimpleNamespace
import unittest


STUDIO = (Path(__file__).resolve().parents[1] / "gear.fs").read_text()


class GearPlacementTests(unittest.TestCase):
    def test_both_features_use_the_same_signed_offset(self):
        self.assertIn("isLength(definition.offsetDistance, ZERO_DEFAULT_LENGTH_BOUNDS)", STUDIO)
        for feature in ("gear", "planetaryGear"):
            body = STUDIO.split(f"export const {feature} = defineFeature(", 1)[1].split("\n    });", 1)[0]
            self.assertIn("gearPlacementParameters(definition);", body)
            self.assertIn("placeOf(context, definition)", body)

    def test_translation_in_the_connector_frame(self):
        helper = STUDIO.split("function placeOf(", 1)[1].split("\n}", 1)[0]
        expression = re.search(r"return coordSystem\((.*?)\);", helper).group(1)
        # The vector arithmetic here is componentwise. Evaluate the actual
        # placement expression for each coordinate, with lengths in mm.
        origin, x_axis, z_axis = (10, 20, 30), (0, 0, 1), (0.6, 0.8, 0)
        for distance, expected in [(5, (13, 24, 30)), (-5, (7, 16, 30)), (0, origin)]:
            definition = SimpleNamespace(offsetDistance=distance)
            for o, x, z, target in zip(origin, x_axis, z_axis, expected):
                base = SimpleNamespace(origin=o, xAxis=x, zAxis=z)
                result = eval(expression, {"__builtins__": {}}, {"base": base, "definition": definition})
                self.assertEqual(result, (target, x, z))
