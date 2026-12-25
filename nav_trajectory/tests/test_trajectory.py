"""Run with python3 -m unittest discover -s tests from nav_trajectory."""
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from build_trajectory import build_body_frame, build_derived, compute_raw_poses, kabsch
from evaluate import angular_difference, evaluate, load_sample
from xingying_io import read_named_track


class PoseTests(unittest.TestCase):
    def test_known_transform_with_missing_markers(self):
        template = np.array([[1, 1, 0], [-1, 1, 0], [-1, -1, 0], [1, -1, 0],
                             [2, 0, 1], [0, 0, 2]], dtype=float) * 100
        body = build_body_frame(template, [1, 2, 3, 4], 5, [6])
        rot = Rotation.from_euler("ZYX", [0.5, -0.4, 0.1]).as_matrix()
        obs = template @ rot.T + [500, -150, 20]
        obs[[0, 2, 4]] = np.nan
        xyz, axes, residuals = compute_raw_poses(template, obs[None], body)
        np.testing.assert_allclose(xyz[0], [.5, -.15, .02], atol=1e-12)
        np.testing.assert_allclose(axes[0], rot, atol=1e-12)
        self.assertLess(residuals[0], 1e-9)

    def test_degenerate_geometry_rejected(self):
        points = np.array([[0., 0, 0], [1, 0, 0], [2, 0, 0]])
        for count in (2, 3):
            with self.assertRaises(ValueError):
                kabsch(points[:count], points[:count])

    def test_heading_wrap_and_stationary_course(self):
        yaw = np.deg2rad([178, 179, 180, 181, 182])
        axes = Rotation.from_euler("z", yaw).as_matrix()
        d = build_derived(np.zeros((5, 3)), axes, np.arange(5), np.zeros(5), 5, 3)
        np.testing.assert_allclose(d["yaw_rate"], np.deg2rad(1), atol=1e-7)
        self.assertTrue(np.isnan(d["course"]).all())
        self.assertAlmostEqual(np.rad2deg(angular_difference(yaw[1], -yaw[1])), 2)

    def test_invalid_time_rejected(self):
        with self.assertRaisesRegex(ValueError, "timestamps"):
            build_derived(np.zeros((5, 3)), np.tile(np.eye(3), (5, 1, 1)),
                          np.array([0., 1., 1., 2., 3.]), np.zeros(5), 5, 3)

    def test_variable_records_reordered_and_truncated(self):
        def frame(number, ids):
            header = struct.pack("<IIIIQ", 2, 0x06000000, number, 0, 1700000000000 + 11*number)
            records = (struct.pack("<Ifff20x", m, float(m), 0., 1.) for m in ids)
            return header + b"".join(records)

        with TemporaryDirectory() as folder:
            path = Path(folder) / "capture.trb"
            raw = frame(1, [2, 4, 1, 3]) + frame(2, [3, 4, 1])
            path.write_bytes(raw)
            track = read_named_track(path, 4)
            self.assertIsNone(track.frame_record_bytes)
            self.assertEqual(track.marker_counts.tolist(), [4, 3])
            self.assertFalse(track.marker_present[1, 1])
            self.assertTrue(np.isnan(track.markers_mm[1, 1]).all())
            self.assertEqual(track.markers_mm[0, :, 0].tolist(), [1, 2, 3, 4])
            path.write_bytes(raw[:-1])
            with self.assertRaises(ValueError):
                read_named_track(path, 4)

    def test_capture_replay(self):
        for name, frames, full, length, rmse in [
            ("car1", 1023, 1023, 1.80593, 0.88820),
            ("nav_teb11", 12207, 7420, 11.22896, 1.50051),
        ]:
            with self.subTest(name=name):
                t, _, pose, r = evaluate(*load_sample(ROOT / f"samples/{name}.npz"))
                self.assertEqual(len(t), frames)
                self.assertEqual(r["complete_frames"], full)
                self.assertAlmostEqual(r["path_xy_m"], length, places=4)
                self.assertAlmostEqual(r["fit_rmse_mm"]["mean"], rmse, places=4)
                np.testing.assert_allclose(np.linalg.det(pose["axes"]), 1., atol=1e-10)
                self.assertTrue(np.isfinite(pose["positions"]).all())
                if name == "nav_teb11":
                    replay = r["occlusion_replay"]
                    self.assertEqual(replay["observed_frames_with_exact_mask"], 1362)
                    self.assertEqual(replay["paired_frames"], full)
                    self.assertAlmostEqual(replay["xy_difference_p95_mm"], 1.09946, places=4)
                    self.assertAlmostEqual(replay["yaw_difference_p95_deg"], .21751, places=4)


if __name__ == "__main__":
    unittest.main()
