#!/usr/bin/env python3
"""Tests for the trajectory filter and its ROS-independent safety behavior."""

from pathlib import Path
import sys
import unittest

import numpy as np

SCRIPT_DIRECTORY = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIRECTORY))

from trajectory_filter_core import (  # noqa: E402
    FilterConfig,
    OccupancyMap,
    _second_difference_bands,
    _solve_spd_pentadiagonal,
    filter_route,
    path_is_free,
    resample_route,
    robust_smooth_route,
)


class TrajectoryFilterTest(unittest.TestCase):
    def test_banded_solver_matches_dense_reference(self):
        generator = np.random.default_rng(17)
        for point_count in (3, 4, 5, 20, 109):
            regularizer = _second_difference_bands(point_count)
            main, lower_one, lower_two = regularizer
            weights = generator.uniform(0.1, 2.0, point_count)
            dense = np.diag(weights + 12.0 * main)
            dense += np.diag(12.0 * lower_one, 1)
            dense += np.diag(12.0 * lower_one, -1)
            dense += np.diag(12.0 * lower_two, 2)
            dense += np.diag(12.0 * lower_two, -2)
            right_hand_side = generator.normal(size=(point_count, 2))

            actual = _solve_spd_pentadiagonal(
                weights + 12.0 * main,
                12.0 * lower_one,
                12.0 * lower_two,
                right_hand_side,
            )
            expected = np.linalg.solve(dense, right_hand_side)

            np.testing.assert_allclose(actual, expected, rtol=1.0e-11, atol=1.0e-11)

    def test_resampling_is_nearly_uniform_and_preserves_endpoints(self):
        route = np.asarray([[0.0, 0.0], [0.7, 0.0], [0.7, 0.8]])

        sampled = resample_route(route, 0.1)

        np.testing.assert_allclose(sampled[0], route[0])
        np.testing.assert_allclose(sampled[-1], route[-1])
        segment_lengths = np.linalg.norm(np.diff(sampled, axis=0), axis=1)
        self.assertLess(float(np.max(segment_lengths)), 0.11)
        self.assertGreater(float(np.min(segment_lengths)), 0.07)

    def test_resampling_rejects_excessive_route_size(self):
        with self.assertRaisesRegex(ValueError, "limit is 50"):
            resample_route([[0.0, 0.0], [10.0, 0.0]], 0.1, max_points=50)

    def test_robust_filter_suppresses_outlier_and_preserves_endpoints(self):
        route = np.asarray(
            [[0.0, 0.0], [1.0, 0.0], [2.0, 1.2], [3.0, 0.0], [4.0, 0.0]]
        )
        config = FilterConfig(spacing=0.1, max_deviation=0.5)
        raw = resample_route(route, config.spacing)

        filtered, weights = robust_smooth_route(raw, config)

        np.testing.assert_allclose(filtered[0], raw[0])
        np.testing.assert_allclose(filtered[-1], raw[-1])
        self.assertLess(float(np.max(filtered[:, 1])), float(np.max(raw[:, 1])))
        self.assertLess(float(np.min(weights[1:-1])), 0.5)

    def test_maximum_deviation_is_enforced(self):
        route = [[0.0, 0.0], [1.0, 0.0], [2.0, 1.2], [3.0, 0.0], [4.0, 0.0]]
        config = FilterConfig(
            spacing=0.1,
            smoothness=200.0,
            robust_scale=0.02,
            max_deviation=0.03,
        )
        raw = resample_route(route, config.spacing)

        filtered, _weights = robust_smooth_route(raw, config)

        deviation = np.linalg.norm(filtered - raw, axis=1)
        self.assertLessEqual(float(np.max(deviation)), config.max_deviation + 1.0e-10)

    def test_filter_reduces_curvature_roughness_and_jerk(self):
        route = [
            [0.0, 0.0],
            [0.5, 0.15],
            [1.0, -0.15],
            [1.5, 0.15],
            [2.0, -0.15],
            [2.5, 0.0],
        ]

        result = filter_route(route, FilterConfig(spacing=0.1, max_deviation=0.5))

        metrics = result.metrics
        self.assertLess(
            metrics["filtered_max_curvature_1pm"],
            metrics["raw_max_curvature_1pm"],
        )
        self.assertLess(metrics["filtered_roughness"], metrics["raw_roughness"])
        self.assertLess(metrics["filtered_jerk_energy"], metrics["raw_jerk_energy"])

    def test_circular_footprint_detects_nearby_obstacle(self):
        image = np.full((50, 50), 255, dtype=np.uint8)
        image[image.shape[0] - 1 - 20, 20] = 0
        occupancy_map = OccupancyMap(
            image=image,
            resolution=0.1,
            origin_x=0.0,
            origin_y=0.0,
            origin_yaw=0.0,
            negate=False,
            occupied_threshold=0.65,
            free_threshold=0.25,
        )
        route = [[2.30, 1.50], [2.30, 2.50]]

        self.assertTrue(path_is_free(route, occupancy_map, 0.02, robot_radius=0.0))
        self.assertFalse(path_is_free(route, occupancy_map, 0.02, robot_radius=0.21))

    def test_collision_sampling_budget_rejects_pathological_configuration(self):
        occupancy_map = OccupancyMap(
            image=np.full((20, 20), 255, dtype=np.uint8),
            resolution=1.0,
            origin_x=0.0,
            origin_y=0.0,
            origin_yaw=0.0,
            negate=False,
            occupied_threshold=0.65,
            free_threshold=0.25,
        )

        with self.assertRaisesRegex(ValueError, "sample limit"):
            path_is_free(
                [[1.0, 1.0], [11.0, 1.0]],
                occupancy_map,
                sample_spacing=0.001,
                max_samples=1000,
            )

    def test_collision_check_backs_off_to_a_safe_blend(self):
        route = [[1.0, 1.0], [4.0, 1.0], [4.0, 4.0]]
        image = np.full((300, 300), 255, dtype=np.uint8)
        obstacle_column = int(3.90 / 0.02)
        obstacle_grid_row = int(1.12 / 0.02)
        image[image.shape[0] - 1 - obstacle_grid_row, obstacle_column] = 0
        occupancy_map = OccupancyMap(
            image=image,
            resolution=0.02,
            origin_x=0.0,
            origin_y=0.0,
            origin_yaw=0.0,
            negate=False,
            occupied_threshold=0.65,
            free_threshold=0.25,
        )
        config = FilterConfig(
            spacing=0.1,
            smoothness=80.0,
            robust_scale=0.2,
            max_deviation=0.7,
            collision_sample_spacing=0.005,
            backoff_steps=20,
        )
        raw = resample_route(route, config.spacing)
        candidate, _weights = robust_smooth_route(raw, config)
        self.assertTrue(path_is_free(raw, occupancy_map, 0.005))
        self.assertFalse(path_is_free(candidate, occupancy_map, 0.005))

        result = filter_route(route, config, occupancy_map)

        self.assertTrue(result.collision_safe)
        self.assertGreater(result.safety_blend, 0.0)
        self.assertLess(result.safety_blend, 1.0)
        self.assertTrue(path_is_free(result.filtered, occupancy_map, 0.005))

    def test_long_route_uses_linear_memory_solver(self):
        x_values = np.linspace(0.0, 100.0, 5001)
        route = np.column_stack((x_values, 0.1 * np.sin(x_values)))
        config = FilterConfig(
            spacing=0.02,
            iterations=2,
            max_route_points=6000,
        )

        result = filter_route(route, config)

        self.assertGreater(result.filtered.shape[0], 5000)
        self.assertLessEqual(result.filtered.shape[0], config.max_route_points)
        self.assertEqual(
            result.filtered.shape[0], int(result.metrics["point_count"])
        )
        self.assertEqual(result.filtered.shape[1], 2)
        self.assertTrue(np.all(np.isfinite(result.filtered)))


if __name__ == "__main__":
    unittest.main()
