"""Validate two-plane ray interpolation using noisy industrial-vision synthetic data."""

import math
import argparse
import json
import random
import statistics
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Sequence, Tuple

from main import Matrix, Plane, Point, Point3D, TwoPlaneRayCalibrator, transform_point


@dataclass(frozen=True)
class VerificationResult:
    target: str
    mean_percent_error: float
    max_percent_error: float


def truth_rm(height: float) -> Matrix:
    """Ideal pixel-to-robot map for parallel image/board planes."""
    scale = 0.180 + 0.00025 * height
    a11, a12, a21, a22 = scale, -0.080 * scale, 0.096 * scale, 0.980 * scale
    return ((a11, a12, 300.0 - a11 * 1000.0 - a12 * 720.0),
            (a21, a22, 180.0 - a21 * 1000.0 - a22 * 720.0))


def true_ray(pixel: Point, z1: float, z2: float) -> Tuple[Point3D, Point3D]:
    x1, y1 = transform_point(truth_rm(z1), pixel)
    x2, y2 = transform_point(truth_rm(z2), pixel)
    return (x1, y1, z1), (x2 - x1, y2 - y1, z2 - z1)


def true_intersection(pixel: Point, plane: Plane, z1: float, z2: float) -> Point3D:
    origin, direction = true_ray(pixel, z1, z2)
    a, b, c, d = plane
    parameter = -(a * origin[0] + b * origin[1] + c * origin[2] + d) / (
        a * direction[0] + b * direction[1] + c * direction[2]
    )
    return tuple(origin[index] + parameter * direction[index] for index in range(3))  # type: ignore[return-value]


def observe_pixel(pixel: Point, height: float, rng: random.Random) -> Point:
    """Add residual lens, illumination, vibration, and defocus corner-localization error."""
    u, v = pixel
    dx, dy = u - 1000.0, v - 720.0
    radius_squared = (dx * dx + dy * dy) / 1_000_000.0
    u += dx * 0.0018 * radius_squared + (0.10 if u > 1000 else -0.10)
    v += dy * 0.0018 * radius_squared
    sigma = 0.10 + 0.0011 * abs(height - 150.0)
    return u + rng.gauss(0, 0.10 + sigma), v + rng.gauss(0, 0.10 + sigma)


def _robot_observations(pixels: Sequence[Point], height: float, rng: random.Random) -> Sequence[Point]:
    return [(x + rng.gauss(0, 0.015), y + rng.gauss(0, 0.015))
            for x, y in (transform_point(truth_rm(height), pixel) for pixel in pixels)]


def run(output: Path = Path("two_plane_ray_verification.png")) -> Sequence[VerificationResult]:
    output.parent.mkdir(parents=True, exist_ok=True)
    rng, z1, z2 = random.Random(20260921), 50.0, 250.0
    corners = ((350.0, 260.0), (1650.0, 280.0), (1620.0, 1180.0), (370.0, 1160.0))
    calibration = TwoPlaneRayCalibrator.calibrate(
        z1, [observe_pixel(pixel, z1, rng) for pixel in corners], _robot_observations(corners, z1, rng),
        z2, [observe_pixel(pixel, z2, rng) for pixel in corners], _robot_observations(corners, z2, rng),
    )
    cases = (
        ("Parallel plane Z=150 mm", (0.0, 0.0, 1.0, -150.0)),
        ("Tilted plane 0.03X - 0.02Y + Z - 160 = 0", (0.03, -0.02, 1.0, -160.0)),
    )
    results = []
    for name, plane in cases:
        errors = []
        for _ in range(100):
            ideal = rng.uniform(400, 1600), rng.uniform(300, 1150)
            measured = observe_pixel(ideal, 150.0, rng)
            predicted = calibration.map_pixel_to_plane(measured, plane)
            actual = true_intersection(ideal, plane, z1, z2)
            errors.append(100 * math.dist(predicted, actual) / 400.0)
        results.append(VerificationResult(name, statistics.fmean(errors), max(errors)))
    _plot(calibration, cases, output)
    return results


def _plot(calibration, cases, output: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    pixels = [(u, v) for v in range(300, 1201, 150) for u in range(400, 1601, 150)]
    figure, axes = plt.subplots(1, 2, figsize=(14, 6), constrained_layout=True)
    for axis, (name, plane) in zip(axes, cases):
        points = [calibration.map_pixel_to_plane(pixel, plane) for pixel in pixels]
        scatter = axis.scatter([point[0] for point in points], [point[1] for point in points],
                               c=[point[2] for point in points], cmap="viridis", s=30)
        figure.colorbar(scatter, ax=axis, label="Robot Z (mm)")
        axis.set(title=f"Generated per-pixel data\n{name}", xlabel="Robot X (mm)", ylabel="Robot Y (mm)")
        axis.set_aspect("equal", adjustable="box")
        axis.grid(alpha=.3)
    figure.savefig(output, dpi=180, bbox_inches="tight")
    plt.close(figure)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("two_plane_ray_verification.png"))
    parser.add_argument("--json", type=Path, default=Path("output") / "verification.json")
    args = parser.parse_args()
    results = run(args.output)
    for result in results:
        status = "PASS" if result.max_percent_error < 0.08 else "FAIL"
        print(f"{result.target}: mean={result.mean_percent_error:.5f}%, "
              f"max={result.max_percent_error:.5f}% [{status}]")
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps({
        "schema_version": 1, "reference_span_mm": 400, "max_allowed_percent": .08,
        "results": [asdict(r) for r in results],
    }, indent=2, allow_nan=False), encoding="utf-8")
    raise SystemExit(0 if all(r.max_percent_error < .08 for r in results) else 1)
