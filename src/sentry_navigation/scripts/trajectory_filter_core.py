#!/usr/bin/env python3
"""Robust, resource-bounded 2D route filtering without ROS dependencies."""

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class FilterConfig:
    spacing: float = 0.05
    smoothness: float = 12.0
    robust_scale: float = 0.08
    iterations: int = 8
    max_deviation: float = 0.18
    endpoint_weight: float = 1.0e6
    collision_sample_spacing: float = 0.025
    robot_radius: float = 0.0
    backoff_steps: int = 20
    max_route_points: int = 20000
    max_collision_samples: int = 200000

    def validate(self) -> None:
        positive = (
            self.spacing,
            self.smoothness,
            self.robust_scale,
            self.max_deviation,
            self.endpoint_weight,
            self.collision_sample_spacing,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive):
            raise ValueError("filter distances and weights must be finite and positive")
        if not math.isfinite(self.robot_radius) or self.robot_radius < 0.0:
            raise ValueError("robot_radius must be finite and non-negative")
        if self.iterations < 1:
            raise ValueError("iterations must be positive")
        if self.backoff_steps < 1:
            raise ValueError("backoff_steps must be positive")
        if self.max_route_points < 2:
            raise ValueError("max_route_points must be at least two")
        if self.max_collision_samples < 2:
            raise ValueError("max_collision_samples must be at least two")


@dataclass(frozen=True)
class OccupancyMap:
    image: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    negate: bool
    occupied_threshold: float
    free_threshold: float

    def validate(self) -> None:
        if self.image.ndim != 2 or not self.image.size:
            raise ValueError("occupancy image must be a non-empty 2D array")
        if not math.isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError("map resolution must be finite and positive")
        if not 0.0 <= self.free_threshold < self.occupied_threshold <= 1.0:
            raise ValueError("map occupancy thresholds are invalid")
        origin = (self.origin_x, self.origin_y, self.origin_yaw)
        if not all(math.isfinite(value) for value in origin):
            raise ValueError("map origin must contain finite values")

    def _world_to_local(self, point: Sequence[float]) -> Tuple[float, float]:
        dx = float(point[0]) - self.origin_x
        dy = float(point[1]) - self.origin_y
        cosine = math.cos(self.origin_yaw)
        sine = math.sin(self.origin_yaw)
        return cosine * dx + sine * dy, -sine * dx + cosine * dy

    def _cell_is_free(self, column: int, grid_row: int) -> bool:
        row = self.image.shape[0] - 1 - grid_row
        if not (0 <= row < self.image.shape[0] and 0 <= column < self.image.shape[1]):
            return False
        normalized = float(self.image[row, column]) / 255.0
        occupancy = normalized if self.negate else 1.0 - normalized
        return occupancy < self.free_threshold

    def is_free(self, point: Sequence[float]) -> bool:
        local_x, local_y = self._world_to_local(point)
        column = int(math.floor(local_x / self.resolution))
        grid_row = int(math.floor(local_y / self.resolution))
        return self._cell_is_free(column, grid_row)

    def is_disk_free(self, point: Sequence[float], radius: float) -> bool:
        """Check every grid cell whose area intersects a circular footprint."""
        if not math.isfinite(radius) or radius < 0.0:
            raise ValueError("footprint radius must be finite and non-negative")
        if radius == 0.0:
            return self.is_free(point)

        center_x, center_y = self._world_to_local(point)
        resolution = self.resolution
        minimum_column = int(math.floor((center_x - radius) / resolution))
        maximum_column = int(math.floor((center_x + radius) / resolution))
        minimum_row = int(math.floor((center_y - radius) / resolution))
        maximum_row = int(math.floor((center_y + radius) / resolution))
        radius_squared = radius * radius

        for grid_row in range(minimum_row, maximum_row + 1):
            cell_min_y = grid_row * resolution
            cell_max_y = cell_min_y + resolution
            closest_y = min(max(center_y, cell_min_y), cell_max_y)
            for column in range(minimum_column, maximum_column + 1):
                cell_min_x = column * resolution
                cell_max_x = cell_min_x + resolution
                closest_x = min(max(center_x, cell_min_x), cell_max_x)
                distance_squared = (
                    (center_x - closest_x) ** 2 + (center_y - closest_y) ** 2
                )
                if distance_squared <= radius_squared + 1.0e-12:
                    if not self._cell_is_free(column, grid_row):
                        return False
        return True


@dataclass(frozen=True)
class FilterResult:
    raw_resampled: np.ndarray
    filtered: np.ndarray
    robust_weights: np.ndarray
    safety_blend: float
    collision_safe: bool
    metrics: Dict[str, float]


def _as_route(points: Sequence[Sequence[float]]) -> np.ndarray:
    route = np.asarray(points, dtype=np.float64)
    if route.ndim != 2 or route.shape[0] < 2 or route.shape[1] != 2:
        raise ValueError("route must contain at least two x/y points")
    if not np.all(np.isfinite(route)):
        raise ValueError("route contains non-finite coordinates")
    deltas = np.linalg.norm(np.diff(route, axis=0), axis=1)
    keep = np.concatenate(([True], deltas > 1.0e-9))
    route = route[keep]
    if route.shape[0] < 2:
        raise ValueError("route has no measurable length")
    return route


def route_length(points: Sequence[Sequence[float]]) -> float:
    route = _as_route(points)
    return float(np.linalg.norm(np.diff(route, axis=0), axis=1).sum())


def resample_route(
    points: Sequence[Sequence[float]], spacing: float, max_points: int = 20000
) -> np.ndarray:
    route = _as_route(points)
    if not math.isfinite(spacing) or spacing <= 0.0:
        raise ValueError("spacing must be finite and positive")
    if max_points < 2:
        raise ValueError("max_points must be at least two")
    segment_lengths = np.linalg.norm(np.diff(route, axis=0), axis=1)
    cumulative = np.concatenate(([0.0], np.cumsum(segment_lengths)))
    sample_count = max(2, int(math.ceil(cumulative[-1] / spacing)) + 1)
    if sample_count > max_points:
        raise ValueError(
            "resampled route would contain {} points; limit is {}".format(
                sample_count, max_points
            )
        )
    distances = np.linspace(0.0, cumulative[-1], sample_count)
    result = np.column_stack(
        (
            np.interp(distances, cumulative, route[:, 0]),
            np.interp(distances, cumulative, route[:, 1]),
        )
    )
    result[0] = route[0]
    result[-1] = route[-1]
    return result


def _convolution_reference(route: np.ndarray) -> np.ndarray:
    kernel = np.asarray([1.0, 4.0, 6.0, 4.0, 1.0], dtype=np.float64) / 16.0
    padded = np.pad(route, ((2, 2), (0, 0)), mode="edge")
    reference = np.column_stack(
        (
            np.convolve(padded[:, 0], kernel, mode="valid"),
            np.convolve(padded[:, 1], kernel, mode="valid"),
        )
    )
    reference[0] = route[0]
    reference[-1] = route[-1]
    return reference


def _second_difference_bands(
    point_count: int,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return the three lower bands of D2.T @ D2 in linear memory."""
    main = np.zeros(point_count, dtype=np.float64)
    lower_one = np.zeros(max(0, point_count - 1), dtype=np.float64)
    lower_two = np.zeros(max(0, point_count - 2), dtype=np.float64)
    for index in range(point_count - 2):
        main[index] += 1.0
        main[index + 1] += 4.0
        main[index + 2] += 1.0
        lower_one[index] -= 2.0
        lower_one[index + 1] -= 2.0
        lower_two[index] += 1.0
    return main, lower_one, lower_two


def _solve_spd_pentadiagonal(
    main: np.ndarray,
    lower_one: np.ndarray,
    lower_two: np.ndarray,
    right_hand_side: np.ndarray,
) -> np.ndarray:
    """Solve a symmetric positive-definite pentadiagonal system in O(n)."""
    main = np.asarray(main, dtype=np.float64)
    lower_one = np.asarray(lower_one, dtype=np.float64)
    lower_two = np.asarray(lower_two, dtype=np.float64)
    right_hand_side = np.asarray(right_hand_side, dtype=np.float64)
    point_count = main.size
    if lower_one.shape != (max(0, point_count - 1),):
        raise ValueError("invalid first lower diagonal")
    if lower_two.shape != (max(0, point_count - 2),):
        raise ValueError("invalid second lower diagonal")
    vector_input = right_hand_side.ndim == 1
    if vector_input:
        right_hand_side = right_hand_side[:, None]
    if right_hand_side.ndim != 2 or right_hand_side.shape[0] != point_count:
        raise ValueError("right-hand side has an invalid shape")

    diagonal = np.empty(point_count, dtype=np.float64)
    first = np.zeros(point_count, dtype=np.float64)
    second = np.zeros(point_count, dtype=np.float64)
    for index in range(point_count):
        if index >= 2:
            second[index] = lower_two[index - 2] / diagonal[index - 2]
        if index >= 1:
            numerator = lower_one[index - 1]
            if index >= 2:
                numerator -= second[index] * first[index - 1]
            first[index] = numerator / diagonal[index - 1]
        pivot = main[index] - first[index] ** 2 - second[index] ** 2
        if not math.isfinite(float(pivot)) or pivot <= 0.0:
            raise np.linalg.LinAlgError("trajectory system is not positive definite")
        diagonal[index] = math.sqrt(float(pivot))

    forward = np.empty_like(right_hand_side)
    for index in range(point_count):
        value = right_hand_side[index].copy()
        if index >= 1:
            value -= first[index] * forward[index - 1]
        if index >= 2:
            value -= second[index] * forward[index - 2]
        forward[index] = value / diagonal[index]

    solution = np.empty_like(forward)
    for index in range(point_count - 1, -1, -1):
        value = forward[index].copy()
        if index + 1 < point_count:
            value -= first[index + 1] * solution[index + 1]
        if index + 2 < point_count:
            value -= second[index + 2] * solution[index + 2]
        solution[index] = value / diagonal[index]
    return solution[:, 0] if vector_input else solution


def robust_smooth_route(
    points: Sequence[Sequence[float]], config: FilterConfig
) -> Tuple[np.ndarray, np.ndarray]:
    """Apply convolution-seeded IRLS smoothing while anchoring both endpoints."""
    config.validate()
    raw = _as_route(points)
    if raw.shape[0] <= 2:
        return raw.copy(), np.ones(raw.shape[0], dtype=np.float64)

    regularizer = _second_difference_bands(raw.shape[0])
    regularizer_main, regularizer_lower_one, regularizer_lower_two = regularizer
    lower_one = config.smoothness * regularizer_lower_one
    lower_two = config.smoothness * regularizer_lower_two
    convolution_reference = _convolution_reference(raw)
    contamination = np.linalg.norm(raw - convolution_reference, axis=1)
    filtered = raw.copy()
    weights = np.ones(raw.shape[0], dtype=np.float64)

    for _iteration in range(config.iterations):
        residual = np.linalg.norm(raw - filtered, axis=1)
        robust_residual = np.maximum(contamination, residual)
        weights = 1.0 / (1.0 + (robust_residual / config.robust_scale) ** 2)
        weights[0] = config.endpoint_weight
        weights[-1] = config.endpoint_weight
        main = weights + config.smoothness * regularizer_main
        right_hand_side = weights[:, None] * raw
        candidate = _solve_spd_pentadiagonal(
            main, lower_one, lower_two, right_hand_side
        )

        displacement = candidate - raw
        distance = np.linalg.norm(displacement, axis=1)
        over_limit = distance > config.max_deviation
        if np.any(over_limit):
            displacement[over_limit] *= (
                config.max_deviation / distance[over_limit]
            )[:, None]
            candidate = raw + displacement
        candidate[0] = raw[0]
        candidate[-1] = raw[-1]
        filtered = candidate

    return filtered, weights


def path_is_free(
    points: Sequence[Sequence[float]],
    occupancy_map: OccupancyMap,
    sample_spacing: float,
    robot_radius: float = 0.0,
    max_samples: int = 200000,
) -> bool:
    route = _as_route(points)
    occupancy_map.validate()
    if not math.isfinite(sample_spacing) or sample_spacing <= 0.0:
        raise ValueError("collision sample spacing must be finite and positive")
    if not math.isfinite(robot_radius) or robot_radius < 0.0:
        raise ValueError("robot_radius must be finite and non-negative")
    if max_samples < 2:
        raise ValueError("max_samples must be at least two")
    samples_used = 0
    for start, goal in zip(route[:-1], route[1:]):
        distance = float(np.linalg.norm(goal - start))
        sample_count = max(2, int(math.ceil(distance / sample_spacing)) + 1)
        samples_used += sample_count
        if samples_used > max_samples:
            raise ValueError(
                "collision check would exceed the {}-sample limit".format(
                    max_samples
                )
            )
        for alpha in np.linspace(0.0, 1.0, sample_count):
            point = start + alpha * (goal - start)
            if not occupancy_map.is_disk_free(point, robot_radius):
                return False
    return True


def _curvature(route: np.ndarray) -> np.ndarray:
    if route.shape[0] < 3:
        return np.zeros(0, dtype=np.float64)
    first = route[1:-1] - route[:-2]
    second = route[2:] - route[1:-1]
    first_length = np.linalg.norm(first, axis=1)
    second_length = np.linalg.norm(second, axis=1)
    chord_length = np.linalg.norm(route[2:] - route[:-2], axis=1)
    cross = np.abs(first[:, 0] * second[:, 1] - first[:, 1] * second[:, 0])
    denominator = first_length * second_length * chord_length
    return np.divide(
        2.0 * cross,
        denominator,
        out=np.zeros_like(cross),
        where=denominator > 1.0e-12,
    )


def route_metrics(
    raw: Sequence[Sequence[float]], filtered: Sequence[Sequence[float]]
) -> Dict[str, float]:
    raw_route = _as_route(raw)
    filtered_route = _as_route(filtered)
    if raw_route.shape != filtered_route.shape:
        raise ValueError("metric routes must have matching shapes")
    raw_curvature = _curvature(raw_route)
    filtered_curvature = _curvature(filtered_route)
    raw_second = np.diff(raw_route, n=2, axis=0)
    filtered_second = np.diff(filtered_route, n=2, axis=0)
    raw_third = np.diff(raw_route, n=3, axis=0)
    filtered_third = np.diff(filtered_route, n=3, axis=0)
    deviation = np.linalg.norm(filtered_route - raw_route, axis=1)
    return {
        "point_count": int(raw_route.shape[0]),
        "raw_length_m": route_length(raw_route),
        "filtered_length_m": route_length(filtered_route),
        "raw_max_curvature_1pm": float(np.max(raw_curvature, initial=0.0)),
        "filtered_max_curvature_1pm": float(
            np.max(filtered_curvature, initial=0.0)
        ),
        "raw_mean_curvature_1pm": float(np.mean(raw_curvature)) if raw_curvature.size else 0.0,
        "filtered_mean_curvature_1pm": (
            float(np.mean(filtered_curvature)) if filtered_curvature.size else 0.0
        ),
        "raw_roughness": float(np.sum(raw_second * raw_second)),
        "filtered_roughness": float(np.sum(filtered_second * filtered_second)),
        "raw_jerk_energy": float(np.sum(raw_third * raw_third)),
        "filtered_jerk_energy": float(np.sum(filtered_third * filtered_third)),
        "maximum_deviation_m": float(np.max(deviation, initial=0.0)),
        "mean_deviation_m": float(np.mean(deviation)),
    }


def filter_route(
    points: Sequence[Sequence[float]],
    config: FilterConfig,
    occupancy_map: Optional[OccupancyMap] = None,
) -> FilterResult:
    config.validate()
    raw = resample_route(points, config.spacing, config.max_route_points)
    candidate, weights = robust_smooth_route(raw, config)
    safety_blend = 1.0
    collision_safe = True
    filtered = candidate

    if occupancy_map is not None:
        collision_safe = path_is_free(
            filtered,
            occupancy_map,
            config.collision_sample_spacing,
            config.robot_radius,
            config.max_collision_samples,
        )
        if not collision_safe:
            for step in range(config.backoff_steps - 1, -1, -1):
                blend = step / float(config.backoff_steps)
                blended = raw + blend * (candidate - raw)
                blended[0] = raw[0]
                blended[-1] = raw[-1]
                if path_is_free(
                    blended,
                    occupancy_map,
                    config.collision_sample_spacing,
                    config.robot_radius,
                    config.max_collision_samples,
                ):
                    filtered = blended
                    safety_blend = blend
                    collision_safe = True
                    break
        if not collision_safe:
            filtered = raw.copy()
            safety_blend = 0.0

    return FilterResult(
        raw_resampled=raw,
        filtered=filtered,
        robust_weights=weights,
        safety_blend=safety_blend,
        collision_safe=collision_safe,
        metrics=route_metrics(raw, filtered),
    )


def _yaml_values(path: Path) -> Dict[str, str]:
    values = {}
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if line and ":" in line:
            key, value = line.split(":", 1)
            values[key.strip()] = value.strip()
    return values


def _pgm_token(handle) -> bytes:
    token = bytearray()
    while True:
        byte = handle.read(1)
        if not byte:
            return bytes(token)
        if byte == b"#":
            handle.readline()
            if token:
                return bytes(token)
            continue
        if byte.isspace():
            if token:
                return bytes(token)
            continue
        token.extend(byte)


def read_pgm(path: Path) -> np.ndarray:
    with path.open("rb") as handle:
        magic = _pgm_token(handle)
        width = int(_pgm_token(handle))
        height = int(_pgm_token(handle))
        maximum = int(_pgm_token(handle))
        if not 0 < maximum <= 255:
            raise ValueError("only 8-bit PGM maps are supported")
        if magic == b"P5":
            image = np.frombuffer(handle.read(width * height), dtype=np.uint8)
        elif magic == b"P2":
            image = np.asarray(
                [int(_pgm_token(handle)) for _ in range(width * height)],
                dtype=np.uint8,
            )
        else:
            raise ValueError("unsupported PGM magic: {!r}".format(magic))
    if image.size != width * height:
        raise ValueError("PGM payload is truncated")
    if maximum != 255:
        image = np.rint(image.astype(np.float64) * 255.0 / maximum).astype(np.uint8)
    return image.reshape((height, width))


def load_occupancy_map(yaml_path: Path) -> OccupancyMap:
    yaml_path = Path(yaml_path).expanduser().resolve(strict=True)
    values = _yaml_values(yaml_path)
    required = {
        "image",
        "resolution",
        "origin",
        "negate",
        "occupied_thresh",
        "free_thresh",
    }
    missing = required - values.keys()
    if missing:
        raise ValueError("map YAML is missing keys: {}".format(sorted(missing)))
    origin = json.loads(values["origin"])
    if len(origin) != 3:
        raise ValueError("map origin must contain x, y, yaw")
    image_path = Path(values["image"].strip("\"'"))
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    occupancy_map = OccupancyMap(
        image=read_pgm(image_path.resolve(strict=True)),
        resolution=float(values["resolution"]),
        origin_x=float(origin[0]),
        origin_y=float(origin[1]),
        origin_yaw=float(origin[2]),
        negate=bool(int(values["negate"])),
        occupied_threshold=float(values["occupied_thresh"]),
        free_threshold=float(values["free_thresh"]),
    )
    occupancy_map.validate()
    return occupancy_map


def result_metadata(result: FilterResult, config: FilterConfig) -> Dict[str, object]:
    return {
        "filter": "convolution-seeded robust IRLS trajectory smoother",
        "solver": "linear-memory pentadiagonal Cholesky",
        "configuration": asdict(config),
        "collision_model": (
            "point on pre-inflated map"
            if config.robot_radius == 0.0
            else "circular footprint"
        ),
        "safety_blend": result.safety_blend,
        "collision_safe": result.collision_safe,
        "minimum_robust_weight": float(np.min(result.robust_weights)),
        "mean_robust_weight": float(np.mean(result.robust_weights)),
        "metrics": result.metrics,
        "research_references": [
            "https://arxiv.org/abs/2404.00481",
            "https://arxiv.org/abs/2406.01380",
            "https://arxiv.org/abs/2210.02166",
        ],
    }
