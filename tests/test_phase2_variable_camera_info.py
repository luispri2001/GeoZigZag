"""Variable CameraInfo support in the RGB-D rosbag adapter (Phase 2)."""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

from geozigzag.phase2_pipeline import main as pipeline_main

PROJECT_ROOT = Path(__file__).resolve().parents[1]
for extra in (PROJECT_ROOT / "scripts" / "phase2", PROJECT_ROOT / "tests"):
    if str(extra) not in sys.path:
        sys.path.insert(0, str(extra))

try:
    import rosbag2_py  # noqa: F401
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False

if HAS_ROS2:
    from test_phase2_wildboar2_pipeline import _write_synthetic_wildboar2_bag


def record(header_ns=1, fx=261.2164306640625, cx=348.16, cy=193.86, **over):
    rec = {
        "header_ns": header_ns,
        "frame_id": "cam_optical",
        "width": 672,
        "height": 376,
        "distortion_model": "plumb_bob",
        "D": [0.0] * 5,
        "K": [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0],
        "R": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "P": [fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }
    rec.update(over)
    return rec


def series(*records):
    return {r["header_ns"]: r for r in records}


@unittest.skipUnless(HAS_ROS2, "ROS 2 environment required to import reconstruct_rgbd_bag")
class CameraInfoSeriesTests(unittest.TestCase):
    def setUp(self):
        import reconstruct_rgbd_bag as adapter
        self.a = adapter

    def test_constant_calibration_has_single_calibration_and_no_transition(self):
        rep = self.a.validate_camera_info_series(series(record(1), record(2), record(3)), "t")
        self.assertEqual(rep["calibration_count"], 1)
        self.assertEqual(rep["transitions"], [])
        self.assertEqual(rep["calibrations"][0]["message_count"], 3)

    def test_small_coherent_change_is_accepted_and_located(self):
        # Values observed in the real Wildboar 2 bag.
        recs = [record(1), record(2), record(3, fx=261.34423828125, cx=348.166259765625, cy=193.8577880859375)]
        rep = self.a.validate_camera_info_series(series(*recs), "t")
        self.assertEqual(rep["calibration_count"], 2)
        self.assertEqual(len(rep["transitions"]), 1)
        self.assertEqual(rep["transitions"][0]["header_ns"], 3)
        self.assertAlmostEqual(rep["max_delta_vs_first"]["K_focal_relative"], 0.1278 / 261.2164, places=5)
        self.assertEqual(rep["calibrations"][0]["message_count"], 2)
        self.assertEqual(rep["calibrations"][1]["message_count"], 1)

    def test_anomalous_focal_change_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "anomalously"):
            self.a.validate_camera_info_series(series(record(1), record(2, fx=261.2164 * 1.05)), "t")

    def test_anomalous_principal_point_shift_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "anomalously"):
            self.a.validate_camera_info_series(series(record(1), record(2, cx=348.16 + 10.0)), "t")

    def test_distortion_change_beyond_limit_and_other_entries_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "D_abs"):
            self.a.validate_camera_info_series(series(record(1), record(2, D=[0.2, 0, 0, 0, 0])), "t")
        bad = record(2)
        bad["K"][1] = 0.5  # skew
        with self.assertRaisesRegex(RuntimeError, "other_entries_abs"):
            self.a.validate_camera_info_series(series(record(1), bad), "t")

    def test_structural_changes_are_rejected(self):
        for key, value in (("frame_id", "other"), ("width", 640), ("height", 360), ("distortion_model", "rational_polynomial")):
            with self.assertRaisesRegex(RuntimeError, "structure changed", msg=key):
                self.a.validate_camera_info_series(series(record(1), record(2, **{key: value})), "t")
        with self.assertRaisesRegex(RuntimeError, "structure changed"):
            self.a.validate_camera_info_series(series(record(1), record(2, D=[0.0] * 8)), "t")

    def test_missing_nonfinite_or_invalid_camera_info_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, "No CameraInfo"):
            self.a.validate_camera_info_series({}, "t")
        with self.assertRaisesRegex(RuntimeError, "calibration validation"):
            self.a.validate_camera_info_series(series(record(1, fx=float("nan"))), "t")
        with self.assertRaisesRegex(RuntimeError, "non-positive"):
            self.a.validate_camera_info_series(series(record(1, fx=0.0)), "t")

    def test_pair_difference_identical_small_and_large(self):
        self.assertIsNone(self.a.camera_info_pair_difference(record(1), record(1)))
        delta = self.a.camera_info_pair_difference(record(1), record(1, fx=261.34423828125))
        self.assertGreater(delta["K_focal_relative"], 0.0)
        with self.assertRaisesRegex(RuntimeError, "beyond limits"):
            self.a.camera_info_pair_difference(record(1), record(1, fx=300.0))
        with self.assertRaisesRegex(RuntimeError, "structure"):
            self.a.camera_info_pair_difference(record(1), record(1, frame_id="x"))

    def test_lookup_never_returns_future_calibration(self):
        by_stamp = series(record(100), record(200))
        stamps = sorted(by_stamp)
        look = self.a._lookup_camera_info
        self.assertEqual(look(by_stamp, stamps, 200, 0)["header_ns"], 200)
        self.assertIsNone(look(by_stamp, stamps, 150, 0))
        self.assertEqual(look(by_stamp, stamps, 150, 60)["header_ns"], 100)  # latest earlier, not nearer-future
        self.assertEqual(look(by_stamp, stamps, 199, 99)["header_ns"], 100)
        self.assertIsNone(look(by_stamp, stamps, 50, 1000))  # only future available
        self.assertIsNone(look(by_stamp, stamps, 180, 50))   # too old


def _fast_config(tmp: Path) -> Path:
    cfg = json.loads((PROJECT_ROOT / "configs/phase2_wildboar2_survey.json").read_text(encoding="utf-8"))
    cfg["reconstruction"]["minimum_observations_per_wall"] = 6
    cfg["reconstruction"]["segmentation"]["max_points_per_frame"] = 0
    path = tmp / "cfg.json"
    path.write_text(json.dumps(cfg), encoding="utf-8")
    return path


def _run(tmp: Path, hook):
    bag = tmp / "bag"
    _write_synthetic_wildboar2_bag(bag, wall_direction_deg=35.0, camera_info_hook=hook)
    run_dir = tmp / "run"
    code = pipeline_main(["--config", str(_fast_config(tmp)), "--bag", str(bag), "--out", str(run_dir)])
    manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
    fp = next(iter(run_dir.rglob("frame_processing.json")), None)
    frame = json.loads(fp.read_text(encoding="utf-8")) if fp else None
    return code, manifest, frame


def _scale_from(idx_start, rgb_scale, depth_scale_from=None):
    """Hook: change focal from idx_start (rgb) and from depth_scale_from (depth, defaults to same)."""
    depth_from = idx_start if depth_scale_from is None else depth_scale_from

    def hook(idx, rgb, depth):
        for msg, start, scale in ((rgb, idx_start, rgb_scale), (depth, depth_from, rgb_scale)):
            if idx >= start:
                msg.k[0] *= scale
                msg.k[4] *= scale
                msg.p[0] *= scale
                msg.p[5] *= scale
    return hook


@unittest.skipUnless(HAS_ROS2, "ROS 2 environment required for synthetic bag replay")
class CameraInfoBagReplayTests(unittest.TestCase):
    def test_constant_calibration_regression(self):
        with tempfile.TemporaryDirectory() as raw:
            code, manifest, frame = _run(Path(raw), None)
            self.assertEqual(code, 0)
            cal = frame["camera_info_calibration"]
            self.assertEqual(cal["rgb_depth_transition_drop_count"], 0)
            for topic in cal["topics"].values():
                self.assertEqual(topic["calibration_count"], 1)
                self.assertEqual(topic["transitions"], [])
            self.assertEqual(frame["counts"]["paired_frames"], 24)
            self.assertNotIn("dropped_camera_info_rgb_depth_transition", frame["counts"])

    def test_small_synchronized_change_processes_all_frames(self):
        with tempfile.TemporaryDirectory() as raw:
            code, manifest, frame = _run(Path(raw), _scale_from(12, 1.0005))
            self.assertEqual(code, 0)
            cal = frame["camera_info_calibration"]
            self.assertEqual(cal["rgb_depth_transition_drop_count"], 0)
            self.assertEqual(frame["counts"]["tf_resolved_frames"], 24)
            for name, topic in cal["topics"].items():
                self.assertEqual(topic["calibration_count"], 2)
                # The synthetic bag appends one trailing RGB CameraInfo with the original
                # calibration, so RGB shows a second (return) transition.
                self.assertEqual(len(topic["transitions"]), 2 if "rgb" in name else 1)
            self.assertEqual(cal["frames_by_rgb_calibration_index"], {"0": 12, "1": 12})
            self.assertEqual(sum(cal["observations_by_rgb_calibration_index"].values()), frame["counts"]["observations"])

    def test_desynchronized_transition_drops_only_incompatible_frames(self):
        with tempfile.TemporaryDirectory() as raw:
            code, manifest, frame = _run(Path(raw), _scale_from(12, 1.0005, depth_scale_from=13))
            self.assertEqual(code, 0)
            cal = frame["camera_info_calibration"]
            self.assertEqual(cal["rgb_depth_transition_drop_count"], 1)
            drop = cal["rgb_depth_transition_drops"][0]
            self.assertEqual(drop["frame_index"], 12)
            self.assertEqual(frame["counts"]["dropped_camera_info_rgb_depth_transition"], 1)
            self.assertEqual(frame["counts"]["paired_frames"], 24)
            self.assertEqual(frame["counts"]["tf_resolved_frames"], 23)

    def test_anomalous_change_fails_closed_with_clear_error(self):
        with tempfile.TemporaryDirectory() as raw:
            code, manifest, frame = _run(Path(raw), _scale_from(12, 1.10))
            self.assertEqual(code, 2)
            self.assertEqual(manifest["status"], "FAILED")
            self.assertIn("anomalously", json.dumps(manifest))

    def test_missing_depth_camera_info_fails_closed(self):
        with tempfile.TemporaryDirectory() as raw:
            tmp = Path(raw)
            bag = tmp / "bag"
            _write_synthetic_wildboar2_bag(bag, wall_direction_deg=35.0)
            # Re-run with a config pointing the depth CameraInfo to a topic absent from the bag.
            cfg = json.loads(_fast_config(tmp).read_text(encoding="utf-8"))
            text = json.dumps(cfg)
            self.assertIn("/wildboar2/zed/depth/camera_info", text)
            cfg = json.loads(text.replace("/wildboar2/zed/depth/camera_info", "/wildboar2/zed/depth/missing_info"))
            (tmp / "cfg2.json").write_text(json.dumps(cfg), encoding="utf-8")
            code = pipeline_main(["--config", str(tmp / "cfg2.json"), "--bag", str(bag), "--out", str(tmp / "run2")])
            self.assertEqual(code, 2)


if __name__ == "__main__":
    unittest.main()
