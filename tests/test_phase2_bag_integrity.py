"""Regression tests for once-per-job rosbag digest handoff integrity."""

import json
import os
import tempfile
import unittest
from pathlib import Path

from geozigzag.phase2_bag_integrity import (
    assert_file_identity,
    assert_sqlite_reader_file,
    file_identity,
    sha256_file_verified,
    validate_sha256,
)

from geozigzag.phase2_web_api import discover_phase2_runs, load_phase2_run, resolve_run_asset


class BagIntegrityTests(unittest.TestCase):
    def test_verified_hash_returns_identity_usable_by_child(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = Path(directory) / "recording.db3"
            bag.write_bytes(b"immutable sqlite payload")

            digest, identity = sha256_file_verified(bag)

            self.assertEqual(len(digest), 64)
            self.assertEqual(identity, file_identity(bag))
            assert_file_identity(bag, identity, stage="test")

    def test_child_identity_check_rejects_mutation(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = Path(directory) / "recording.db3"
            bag.write_bytes(b"original payload")
            identity = file_identity(bag)
            bag.write_bytes(b"mutated payload")

            with self.assertRaisesRegex(RuntimeError, "Rosbag changed"):
                assert_file_identity(bag, identity, stage="before reconstruction")

    def test_malformed_digest_is_rejected(self):
        for digest in ("", "xyz", "0" * 63, "g" * 64):
            with self.subTest(digest=digest), self.assertRaisesRegex(ValueError, "64 hexadecimal"):
                validate_sha256(digest)
        self.assertEqual(validate_sha256("A" * 64), "a" * 64)

    def test_nonempty_sqlite_wal_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = Path(directory) / "recording.db3"
            bag.write_bytes(b"database")
            Path(f"{bag}-wal").write_bytes(b"uncheckpointed transaction")

            with self.assertRaisesRegex(RuntimeError, "nonempty SQLite wal"):
                sha256_file_verified(bag)

    def test_reader_metadata_must_select_the_verified_database(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            verified = root / "verified.db3"
            other = root / "other.db3"
            verified.touch()
            other.touch()
            metadata = root / "metadata.yaml"
            for name in (verified.name, other.name):
                metadata.write_text(json.dumps({
                    "rosbag2_bagfile_information": {
                        "storage_identifier": "sqlite3", "relative_file_paths": [name],
                    },
                }), encoding="utf-8")
                if name == verified.name:
                    assert_sqlite_reader_file(root, verified)
                else:
                    with self.assertRaisesRegex(RuntimeError, "does not select"):
                        assert_sqlite_reader_file(root, verified)

    def test_source_integrity_failure_blocks_web_planning_outputs(self):
        with tempfile.TemporaryDirectory() as directory:
            runs = Path(directory)
            run = runs / "survey" / "test-run"
            run.mkdir(parents=True)
            (run / "manifest.json").write_text(json.dumps({
                "status": "FAILED", "stages": {"source_integrity": {"status": "FAIL"}},
            }), encoding="utf-8")
            (run / "planning").mkdir()
            (run / "planning" / "mission_candidate.json").write_text("{}", encoding="utf-8")
            (run / "FIELD_EVALUATION_REPORT.md").write_text("Partial report", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "source rosbag changed"):
                load_phase2_run(runs, "survey__test-run")
            with self.assertRaisesRegex(ValueError, "source rosbag changed"):
                resolve_run_asset(runs, "survey__test-run", "report_md")
            summary, = discover_phase2_runs(runs)
            self.assertFalse(summary["has_mission"])
            self.assertFalse(summary["assets"]["report_md"])

    def test_verified_hash_rejects_replaced_path(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = Path(directory) / "recording.db3"
            replacement = Path(directory) / "replacement.db3"
            bag.write_bytes(b"original payload")
            replacement.write_bytes(b"replacement payload")
            before = file_identity(bag)
            os.replace(replacement, bag)

            with self.assertRaisesRegex(RuntimeError, "changed"):
                assert_file_identity(bag, before, stage="before reconstruction")


if __name__ == "__main__":
    unittest.main()
