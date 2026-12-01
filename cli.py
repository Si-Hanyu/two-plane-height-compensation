"""Fit two-height affine hand-eye data and export requested plane mappings."""

import argparse
import json
from pathlib import Path

from main import TwoPlaneRayCalibrator


def calculate(data):
    if not isinstance(data, dict):
        raise ValueError("Input must be a JSON object.")
    references = data.get("references")
    if not isinstance(references, list) or len(references) != 2:
        raise ValueError("Provide two reference planes in 'references'.")
    try:
        first, second = references
        calibrator = TwoPlaneRayCalibrator.calibrate(
            first["height_mm"], first["pixels"], first["robot_xy_mm"],
            second["height_mm"], second["pixels"], second["robot_xy_mm"],
        )
        mappings = []
        for request in data.get("requests", []):
            pixels = request["pixels"]
            if ("height_mm" in request) == ("plane" in request):
                raise ValueError("Each request needs one of 'height_mm' or 'plane'.")
            if "height_mm" in request:
                z = request["height_mm"]
                mappings.append({
                    "height_mm": z, "matrix_xy": calibrator.get_rm(z),
                    "pixels": pixels,
                    "robot_xyz_mm": [calibrator.map_pixel_at_height(p, z) for p in pixels],
                })
            else:
                plane = request["plane"]
                if len(plane) != 4:
                    raise ValueError("A plane has four coefficients: a, b, c, d.")
                mappings.append({
                    "plane": plane, "pixels": pixels,
                    "robot_xyz_mm": [calibrator.map_pixel_to_plane(p, plane) for p in pixels],
                })
    except KeyError as exc:
        raise ValueError(f"Missing input field: {exc.args[0]}") from exc
    return {
        "schema_version": 1, "units": "mm", "pixel_order": ["u", "v"],
        "reference_heights_mm": [calibrator.z1, calibrator.z2],
        "reference_matrices_xy": [calibrator.rm1, calibrator.rm2],
        "mappings": mappings,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="Calibration and query JSON")
    parser.add_argument("--output", type=Path, default=Path("output") / "mapping.json")
    args = parser.parse_args(argv)
    try:
        result = calculate(json.loads(args.input.read_text(encoding="utf-8-sig")))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
    except (OSError, ValueError, TypeError) as exc:
        parser.exit(2, f"Error: {exc}\n")
    print(f"Saved {len(result['mappings'])} mappings: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
