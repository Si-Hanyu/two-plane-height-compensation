import json
import math
from pathlib import Path
import tempfile
import unittest

from cli import calculate, main as cli_main
from main import Ray, TwoPlaneRayCalibrator, solve_affine_transform, transform_point


EXAMPLE = Path(__file__).parent / "examples" / "calibration.json"


class HeightCompensationTests(unittest.TestCase):
    def setUp(self):
        self.data = json.loads(EXAMPLE.read_text(encoding="utf-8"))

    def test_interpolation_extrapolation_and_plane_intersection(self):
        result = calculate(self.data)
        self.assertEqual(result["schema_version"], 1)
        for actual, expected in zip(result["mappings"][0]["robot_xyz_mm"][0], (124, 248, 50)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(result["mappings"][1]["robot_xyz_mm"][0], (132, 264, 150)):
            self.assertAlmostEqual(actual, expected)
        for x, y, z in result["mappings"][2]["robot_xyz_mm"]:
            self.assertAlmostEqual(.1*x+z-50, 0)

    def test_different_reference_point_sets(self):
        pixels = [(0, 0), (100, 0), (0, 100)]
        pixels2 = [(30, 40), (200, 30), (40, 240), (120, 150)]
        first = ((.2, .01, 100), (-.03, .3, 200))
        second = ((.18, .02, 110), (-.02, .28, 220))
        model = TwoPlaneRayCalibrator.calibrate(
            0, pixels, [transform_point(first, p) for p in pixels],
            100, pixels2, [transform_point(second, p) for p in pixels2])
        for a, b in zip(model.map_pixel_at_height((100, 200), 50)[:2],
                        transform_point(model.get_rm(50), (100, 200))):
            self.assertAlmostEqual(a, b)

    def test_invalid_inputs(self):
        points = [(0, 0), (1, 1), (2, 2)]
        with self.assertRaises(ValueError):
            solve_affine_transform(points, points)
        with self.assertRaises(ValueError):
            Ray((0, 0, 0), (1, 0, 0)).intersect_plane((0, 0, 1, -5))
        with self.assertRaises(ValueError):
            solve_affine_transform([(0, 0), (1, 0), (0, math.nan)], points)
        with self.assertRaises(ValueError):
            calculate({"references": []})
        self.data["requests"][0]["plane"] = [0, 0, 1, 0]
        with self.assertRaises(ValueError):
            calculate(self.data)

    def test_cli_writes_output(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp) / "nested" / "mapping.json"
            self.assertEqual(cli_main(["--input", str(EXAMPLE), "--output", str(output)]), 0)
            result = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(len(result["mappings"]), 3)


if __name__ == "__main__":
    unittest.main()
