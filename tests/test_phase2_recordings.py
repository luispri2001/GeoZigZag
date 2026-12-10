from __future__ import annotations

import sqlite3
import tempfile
import unittest
from pathlib import Path

from geozigzag.phase2_recordings import (
    discover_recordings,
    resolve_recording,
    validate_recording,
)


def _write_rosbag(path: Path, *, valid_storage: bool = True) -> Path:
    path.mkdir(parents=True, exist_ok=True)
    db_path = path / "recording_0.db3"
    if valid_storage:
        with sqlite3.connect(db_path) as connection:
            connection.execute(
                "CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, "
                "serialization_format TEXT, offered_qos_profiles TEXT)"
            )
            connection.execute(
                "CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, "
                "timestamp INTEGER, data BLOB)"
            )
            connection.execute(
                "INSERT INTO topics VALUES(1, '/camera/color/image_raw', "
                "'sensor_msgs/msg/Image', 'cdr', '')"
            )
            connection.execute(
                "INSERT INTO topics VALUES(2, '/imu/data', 'sensor_msgs/msg/Imu', 'cdr', '')"
            )
            connection.execute("INSERT INTO messages VALUES(1, 1, 100, X'00')")
            connection.execute("INSERT INTO messages VALUES(2, 2, 200, X'01')")
    else:
        db_path.write_text("not a sqlite database", encoding="utf-8")
    (path / "metadata.yaml").write_text(
        """rosbag2_bagfile_information:
  version: 5
  storage_identifier: sqlite3
  duration:
    nanoseconds: 1000000000
  starting_time:
    nanoseconds_since_epoch: 100
  message_count: 2
  topics_with_message_count:
    - topic_metadata:
        name: /camera/color/image_raw
        type: sensor_msgs/msg/Image
        serialization_format: cdr
      message_count: 1
    - topic_metadata:
        name: /imu/data
        type: sensor_msgs/msg/Imu
        serialization_format: cdr
      message_count: 1
  relative_file_paths:
    - recording_0.db3
""",
        encoding="utf-8",
    )
    return path


class Phase2RecordingCatalogTests(unittest.TestCase):
    def test_catalog_lists_sensor_metadata_with_an_opaque_id(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            bag = _write_rosbag(root / "field-day")

            recordings = discover_recordings([root])

            self.assertEqual(len(recordings), 1)
            item = recordings[0]
            self.assertEqual(item["name"], bag.name)
            self.assertEqual(item["duration_s"], 1.0)
            self.assertEqual(item["message_count"], 2)
            self.assertEqual(item["topics"], ["/camera/color/image_raw", "/imu/data"])
            self.assertEqual(item["sensors"], ["camera", "imu"])
            self.assertNotIn(str(root), str(item))
            self.assertEqual(resolve_recording([root], item["recording_id"]), bag.resolve())

    def test_validation_reports_missing_metadata_and_corrupt_storage(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            missing = root / "missing-metadata"
            missing.mkdir()
            (missing / "recording_0.db3").write_bytes(b"not sqlite")
            corrupt = _write_rosbag(root / "corrupt", valid_storage=False)

            self.assertFalse(validate_recording(missing)["valid"])
            self.assertIn("metadata.yaml", " ".join(validate_recording(missing)["errors"]))
            corrupt_result = validate_recording(corrupt)
            self.assertFalse(corrupt_result["valid"])
            self.assertIn("SQLite", " ".join(corrupt_result["errors"]))

    def test_catalog_keeps_incomplete_recordings_visible_for_validation(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            bag = root / "incomplete"
            bag.mkdir()
            (bag / "recording_0.db3").write_bytes(b"partial")

            recordings = discover_recordings([root])

            self.assertEqual(len(recordings), 1)
            self.assertEqual(recordings[0]["metadata_state"], "missing")

    def test_catalog_handles_structurally_malformed_metadata(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            bag = root / "bad-metadata"
            bag.mkdir()
            (bag / "recording_0.db3").write_bytes(b"not sqlite")
            (bag / "metadata.yaml").write_text(
                "rosbag2_bagfile_information:\n"
                "  storage_identifier: sqlite3\n"
                "  duration: invalid\n"
                "  topics_with_message_count: invalid\n",
                encoding="utf-8",
            )

            recordings = discover_recordings([root])

            self.assertEqual(len(recordings), 1)
            self.assertEqual(recordings[0]["metadata_state"], "invalid")

    def test_resolver_rejects_traversal_unknown_ids_and_symlinked_bags(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            root = base / "allowed"
            root.mkdir()
            outside = _write_rosbag(base / "outside")
            link = root / "escape"
            link.symlink_to(outside, target_is_directory=True)

            self.assertEqual(discover_recordings([root]), [])
            with self.assertRaises((KeyError, ValueError)):
                resolve_recording([root], "../outside")
            with self.assertRaises((KeyError, ValueError)):
                resolve_recording([root], "missing-id")


if __name__ == "__main__":
    unittest.main()
