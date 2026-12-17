import time
import unittest

import numpy as np

from n01_live_navigation.core import (
    cluster_xy_points,
    packed_voxel_keys,
    unmatched_static_voxel_mask,
)


class DynamicTrackerVectorizationTests(unittest.TestCase):
    def test_packed_static_filter_handles_negative_coordinates(self):
        static = np.asarray([
            [-1.01, -0.01, 0.21],
            [0.09, 0.11, 0.31],
            [2.01, -3.01, -0.01],
        ], dtype=np.float32)
        live = np.asarray([
            [-1.09, -0.09, 0.29],  # same negative voxel as static[0]
            [-0.99, -0.01, 0.21],  # adjacent voxel across zero/floor boundary
            [0.01, 0.19, 0.39],
            [2.09, -3.09, -0.09],
            [-4.0, 5.0, 0.5],
        ], dtype=np.float32)
        keys = np.unique(packed_voxel_keys(static, 0.1))
        self.assertEqual(keys.dtype, np.dtype(np.int64))
        np.testing.assert_array_equal(
            unmatched_static_voxel_mask(live, 0.1, keys),
            [False, True, False, False, True],
        )

    def test_vectorized_clustering_exact_components_and_order(self):
        points = np.asarray([
            [-2.01, -2.01, 0.1],
            [3.00, 3.00, 0.2],
            [-1.91, -2.01, 0.3],
            [3.09, 3.09, 0.4],
            [-1.81, -1.91, 0.5],
            [8.00, -8.00, 0.6],  # singleton is removed
            [3.18, 3.00, 0.7],
        ], dtype=np.float32)
        clusters = cluster_xy_points(points, cell_size=0.1, min_points=3)
        self.assertEqual(len(clusters), 2)
        np.testing.assert_array_equal(clusters[0], points[[0, 2, 4]])
        np.testing.assert_array_equal(clusters[1], points[[1, 3, 6]])

    def test_20k_static_filter_and_cluster_under_25_ms(self):
        rng = np.random.default_rng(20261210)
        centers = np.asarray([
            [-3.0, -3.0, 0.4], [-3.0, 3.0, 0.5],
            [3.0, -3.0, 0.6], [3.0, 3.0, 0.7],
        ], dtype=np.float32)
        points = np.repeat(centers, 5000, axis=0)
        points += rng.normal(0.0, [0.28, 0.28, 0.08], points.shape).astype(np.float32)
        # Half the exact live samples form the static reference; filtering plus
        # connected components still processes one 20,000-point live cloud.
        static_keys = np.unique(packed_voxel_keys(points[::2], 0.08))

        def run_once():
            mask = unmatched_static_voxel_mask(points, 0.08, static_keys)
            clusters = cluster_xy_points(points[mask], 0.15, 6)
            self.assertEqual(len(clusters), 4)

        run_once()  # scipy import/allocation warm-up is not per-cloud work
        samples_ms = []
        for _ in range(5):
            started = time.perf_counter()
            run_once()
            samples_ms.append((time.perf_counter() - started) * 1000.0)
        median_ms = float(np.median(samples_ms))
        self.assertLess(
            median_ms, 25.0,
            "20k filter+cluster median %.3f ms (samples=%r)" % (median_ms, samples_ms),
        )


if __name__ == "__main__":
    unittest.main()
