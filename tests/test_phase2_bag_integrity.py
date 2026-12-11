"""Regression tests for once-per-job rosbag digest handoff integrity."""

import os
import tempfile
import unittest
from pathlib import Path

from geozigzag.phase2_bag_integrity import (
    assert_file_identity,
    file_identity,
    sha256_file_verified,
    validate_sha256,
)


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
