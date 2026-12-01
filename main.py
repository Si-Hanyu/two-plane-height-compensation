"""Two-plane, ray-intersection 2D Eye-to-Hand height compensation."""

from __future__ import annotations

import statistics
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

Point = Tuple[float, float]
Point3D = Tuple[float, float, float]
Matrix = Tuple[Tuple[float, float, float], Tuple[float, float, float]]
Plane = Tuple[float, float, float, float]  # ax + by + cz + d = 0


def _finite(values: Iterable[float]) -> None:
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Coordinates and parameters must be finite numbers.")


def _solve_linear_system(coefficients: List[List[float]], values: List[float]) -> List[float]:
    """Solve a square system using partial-pivot Gaussian elimination."""
    n = len(values)
    augmented = [row[:] + [value] for row, value in zip(coefficients, values)]
    for column in range(n):
        pivot = max(range(column, n), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) < 1e-12:
            raise ValueError("Calibration points are degenerate; use non-collinear points.")
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]
        scale = augmented[column][column]
        augmented[column] = [value / scale for value in augmented[column]]
        for row in range(n):
            if row != column:
                factor = augmented[row][column]
                augmented[row] = [value - factor * pivot_value
                                  for value, pivot_value in zip(augmented[row], augmented[column])]
    return [row[-1] for row in augmented]


def solve_affine_transform(pixel_points: Sequence[Point], robot_points: Sequence[Point]) -> Matrix:
    """Fit a pixel-to-robot XY affine transform for one calibrated plane."""
    if len(pixel_points) != len(robot_points) or len(pixel_points) < 3:
        raise ValueError("At least three paired pixel/robot points are required.")
    for point in (*pixel_points, *robot_points):
        if len(point) != 2:
            raise ValueError("Pixel and robot points must each contain two coordinates.")
        _finite(point)
    normal, rhs = [[0.0] * 6 for _ in range(6)], [0.0] * 6
    for (u, v), (x, y) in zip(pixel_points, robot_points):
        for row, observed in (([u, v, 1.0, 0.0, 0.0, 0.0], x),
                              ([0.0, 0.0, 0.0, u, v, 1.0], y)):
            for i in range(6):
                rhs[i] += row[i] * observed
                for j in range(6):
                    normal[i][j] += row[i] * row[j]
    a11, a12, tx, a21, a22, ty = _solve_linear_system(normal, rhs)
    return ((a11, a12, tx), (a21, a22, ty))


def transform_point(matrix: Matrix, pixel: Point) -> Point:
    """Map one image pixel to the robot XY coordinates of its calibrated plane."""
    (a11, a12, tx), (a21, a22, ty) = matrix
    u, v = pixel
    return a11 * u + a12 * v + tx, a21 * u + a22 * v + ty


@dataclass(frozen=True)
class Ray:
    """3D ray parameterized as point_at(t) = origin + t * direction."""

    origin: Point3D
    direction: Point3D

    def point_at(self, parameter: float) -> Point3D:
        return tuple(self.origin[i] + parameter * self.direction[i] for i in range(3))  # type: ignore[return-value]

    def intersect_plane(self, plane: Plane) -> Point3D:
        _finite((*self.origin, *self.direction, *plane))
        a, b, c, d = plane
        numerator = -(a * self.origin[0] + b * self.origin[1] + c * self.origin[2] + d)
        denominator = a * self.direction[0] + b * self.direction[1] + c * self.direction[2]
        if abs(denominator) < 1e-12:
            raise ValueError("Ray is parallel to the requested target plane.")
        return self.point_at(numerator / denominator)


class TwoPlaneRayCalibrator:
    """Generate arbitrary-height mappings from complete calibrations at two planes.

    The two reference planes must be parallel Z=Z1 and Z=Z2 planes. For any
    pixel, their mapped points define that pixel's 3D camera ray in robot space.
    """

    def __init__(self, z1: float, z2: float, rm1: Matrix, rm2: Matrix) -> None:
        if any(len(matrix) != 2 or any(len(row) != 3 for row in matrix)
               for matrix in (rm1, rm2)):
            raise ValueError("Each affine matrix must contain two rows of three numbers.")
        _finite((z1, z2, *rm1[0], *rm1[1], *rm2[0], *rm2[1]))
        if abs(z2 - z1) < 1e-12:
            raise ValueError("The two reference heights must be different.")
        self.z1, self.z2, self.rm1, self.rm2 = z1, z2, rm1, rm2

    @classmethod
    def calibrate(
        cls, z1: float, pixels1: Sequence[Point], robots1: Sequence[Point],
        z2: float, pixels2: Sequence[Point], robots2: Sequence[Point],
    ) -> "TwoPlaneRayCalibrator":
        """Perform a complete 2D hand-eye calibration at each reference height."""
        return cls(z1, z2, solve_affine_transform(pixels1, robots1),
                   solve_affine_transform(pixels2, robots2))

    def ray_for_pixel(self, pixel: Point) -> Ray:
        """Construct the robot-space 3D ray through the two calibrated intersections."""
        _finite(pixel)
        x1, y1 = transform_point(self.rm1, pixel)
        x2, y2 = transform_point(self.rm2, pixel)
        return Ray((x1, y1, self.z1), (x2 - x1, y2 - y1, self.z2 - self.z1))

    def map_pixel_at_height(self, pixel: Point, height: float) -> Point3D:
        """Intersect a pixel ray with the parallel plane Z=height."""
        _finite((*pixel, height))
        ratio = (height - self.z1) / (self.z2 - self.z1)
        x1, y1 = transform_point(self.rm1, pixel)
        x2, y2 = transform_point(self.rm2, pixel)
        return x1 + (x2 - x1) * ratio, y1 + (y2 - y1) * ratio, height

    def get_rm(self, height: float) -> Matrix:
        """Generate the full affine pixel-to-XY calibration for a parallel target plane."""
        _finite((height,))
        ratio = (height - self.z1) / (self.z2 - self.z1)
        values1, values2 = (*self.rm1[0], *self.rm1[1]), (*self.rm2[0], *self.rm2[1])
        values = [first + (second - first) * ratio for first, second in zip(values1, values2)]
        return ((values[0], values[1], values[2]), (values[3], values[4], values[5]))

    def map_pixel_to_plane(self, pixel: Point, plane: Plane) -> Point3D:
        """Intersect a pixel ray with any target plane ax+by+cz+d=0."""
        return self.ray_for_pixel(pixel).intersect_plane(plane)

    def generate_plane_lookup(self, pixels: Iterable[Point], plane: Plane) -> List[Tuple[Point, Point3D]]:
        """Generate per-pixel calibration data for a non-parallel target plane."""
        return [(pixel, self.map_pixel_to_plane(pixel, plane)) for pixel in pixels]


def camera_calibration(
    image_paths: Iterable[Path], board_size: Tuple[int, int], square_size_mm: float
) -> Tuple[object, object, float]:
    """Run Zhang calibration; returns (camera_matrix, distortion, mean_error)."""
    try:
        import cv2  # type: ignore
        import numpy as np  # type: ignore
    except ImportError as error:
        raise RuntimeError("Camera calibration requires: pip install opencv-python numpy") from error
    columns, rows = board_size
    if columns < 2 or rows < 2 or not math.isfinite(square_size_mm) or square_size_mm <= 0:
        raise ValueError("Use a board with at least 2 by 2 corners and a positive square size.")
    template = np.zeros((columns * rows, 3), np.float32)
    template[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2) * square_size_mm
    objects, images, image_size = [], [], None
    for path in image_paths:
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError(f"Cannot read calibration image: {path}")
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if image_size is not None and image_size != gray.shape[::-1]:
            raise ValueError("Calibration images must use the same resolution.")
        found, corners = cv2.findChessboardCorners(gray, board_size)
        if found:
            objects.append(template)
            images.append(cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)))
            image_size = gray.shape[::-1]
    if len(objects) < 3 or image_size is None:
        raise ValueError("At least three chessboard detections are required.")
    _, matrix, distortion, rotations, translations = cv2.calibrateCamera(objects, images, image_size, None, None)
    errors = [cv2.norm(corners, cv2.projectPoints(obj, rvec, tvec, matrix, distortion)[0], cv2.NORM_L2) / len(obj)
              for obj, corners, rvec, tvec in zip(objects, images, rotations, translations)]
    return matrix, distortion, float(statistics.fmean(errors))


def undistort_image(image_path: Path, camera_matrix: object, distortion: object) -> object:
    """Read and undistort one image using the calibrated camera parameters."""
    try:
        import cv2  # type: ignore
    except ImportError as error:
        raise RuntimeError("Image undistortion requires: pip install opencv-python") from error
    image = cv2.imread(str(image_path))
    if image is None:
        raise ValueError(f"Cannot read image: {image_path}")
    return cv2.undistort(image, camera_matrix, distortion)
