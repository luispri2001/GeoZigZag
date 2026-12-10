from __future__ import annotations

import json
import sqlite3
import sys
import tempfile
import time
import unittest
from pathlib import Path

from geozigzag.phase2_jobs import Phase2JobManager, build_pipeline_command
from geozigzag.phase2_recordings import discover_recordings
from tests.test_phase2_recordings import _write_rosbag


def _wait_for_status(manager: Phase2JobManager, job_id: str, statuses: set[str], timeout: float = 6.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        job = manager.get(job_id)
        if job["status"] in statuses:
            return job
        time.sleep(0.05)
    raise AssertionError(f"Job {job_id} did not reach {statuses}; last state: {manager.get(job_id)}")


class Phase2JobManagerTests(unittest.TestCase):
    def test_pipeline_command_uses_fixed_arguments_and_never_enables_execution(self) -> None:
        command = build_pipeline_command(
            config_path=Path("configs/phase2_wildboar2_survey.json"),
            bag_path=Path("/srv/rosbags/field bag"),
            output_path=Path("/srv/artifacts/new-run"),
            experimental_proposal=True,
        )

        self.assertEqual(command[:3], [sys.executable, "-m", "geozigzag.phase2_pipeline"])
        self.assertIn("--bag", command)
        self.assertIn("/srv/rosbags/field bag", command)
        self.assertIn("--out", command)
        self.assertIn("/srv/artifacts/new-run", command)
        self.assertIn("--complete-experimental-mission", command)
        self.assertNotIn("--execute", command)

    def test_job_lifecycle_is_asynchronous_persisted_and_deduplicates_active_run(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            roots = [base / "bags"]
            bag = _write_rosbag(roots[0] / "field-day")
            config = base / "config.json"
            config.write_text("{}", encoding="utf-8")
            state_root = base / "jobs"
            output_root = base / "artifacts"
            command_factories = []

            def command_factory(config_path, bag_path, output_path, experimental_proposal):
                command_factories.append((config_path, bag_path, output_path, experimental_proposal))
                code = (
                    "import json, pathlib, sys, time; out=pathlib.Path(sys.argv[1]); "
                    "out.mkdir(parents=True, exist_ok=False); print('fixture pipeline started', flush=True); "
                    "time.sleep(0.25); (out/'manifest.json').write_text(json.dumps({"
                    "'task_id':'fixture','pipeline_mode':'field_survey','status':'PLAN_READY_EXECUTION_DISABLED',"
                    "'source':{'rosbag':sys.argv[2]}})); print('fixture pipeline complete', flush=True)"
                )
                return [sys.executable, "-c", code, str(output_path), str(bag_path)]

            manager = Phase2JobManager(
                recording_roots=roots,
                artifacts_root=output_root,
                state_root=state_root,
                configs={"test": config},
                command_factory=command_factory,
            )
            recording_id = discover_recordings(roots)[0]["recording_id"]

            first = manager.start(recording_id, "test")
            second = manager.start(recording_id, "test")

            self.assertEqual(first["job_id"], second["job_id"])
            self.assertTrue(second["reused"])
            self.assertIn(first["status"], {"VALIDATING", "RUNNING", "PENDING"})
            done = _wait_for_status(manager, first["job_id"], {"COMPLETED", "FAILED"})
            self.assertEqual(done["status"], "COMPLETED", done.get("error"))
            self.assertTrue(done["run_id"])
            self.assertIn("fixture pipeline complete", "\n".join(done["log_tail"]))
            self.assertTrue(list(state_root.glob("job_*.json")))
            self.assertEqual(len(command_factories), 1)
            self.assertTrue(command_factories[0][2].is_relative_to(output_root))
            self.assertFalse(command_factories[0][2].exists() and command_factories[0][2].is_symlink())

    def test_cancel_stops_child_and_keeps_partial_output(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            roots = [base / "bags"]
            bag = _write_rosbag(roots[0] / "field-day")
            config = base / "config.json"
            config.write_text("{}", encoding="utf-8")
            output_paths: list[Path] = []

            def command_factory(config_path, bag_path, output_path, experimental_proposal):
                output_paths.append(output_path)
                code = (
                    "import pathlib, sys, time; out=pathlib.Path(sys.argv[1]); "
                    "out.mkdir(parents=True, exist_ok=False); (out/'partial.txt').write_text('kept'); "
                    "print('waiting', flush=True); time.sleep(30)"
                )
                return [sys.executable, "-c", code, str(output_path)]

            manager = Phase2JobManager(
                recording_roots=roots,
                artifacts_root=base / "artifacts",
                state_root=base / "jobs",
                configs={"test": config},
                command_factory=command_factory,
            )
            recording_id = discover_recordings(roots)[0]["recording_id"]
            job = manager.start(recording_id, "test")
            _wait_for_status(manager, job["job_id"], {"RUNNING"})

            result = manager.cancel(job["job_id"])
            cancelled = _wait_for_status(manager, job["job_id"], {"CANCELLED", "FAILED"})

            self.assertTrue(result["cancel_requested"])
            self.assertEqual(cancelled["status"], "CANCELLED", cancelled.get("error"))
            self.assertTrue(output_paths[0].joinpath("partial.txt").is_file())

    def test_job_rejects_unknown_recording_and_config_before_launch(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            config = base / "config.json"
            config.write_text("{}", encoding="utf-8")
            launched = []
            manager = Phase2JobManager(
                recording_roots=[base / "bags"],
                artifacts_root=base / "artifacts",
                state_root=base / "jobs",
                configs={"test": config},
                command_factory=lambda *args: launched.append(args) or [sys.executable, "-c", "pass"],
            )

            with self.assertRaises((KeyError, ValueError)):
                manager.start("r_000000000000000000000000", "test")
            bag = _write_rosbag(base / "bags" / "field-day")
            recording_id = discover_recordings([base / "bags"])[0]["recording_id"]
            with self.assertRaises(ValueError):
                manager.start(recording_id, "../../etc/passwd")
            self.assertEqual(launched, [])

    def test_default_manager_launches_fixed_pipeline_argv_without_a_shell(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            roots = [base / "bags"]
            bag = _write_rosbag(roots[0] / "field-day")
            config = base / "config.json"
            config.write_text("{}", encoding="utf-8")
            calls = []

            class FinishedProcess:
                pid = 12345

                @staticmethod
                def poll():
                    return 0

                @staticmethod
                def wait():
                    return 0

            def popen_factory(command, **kwargs):
                calls.append((command, kwargs))
                run_dir = Path(command[command.index("--out") + 1])
                run_dir.mkdir(parents=True, exist_ok=False)
                (run_dir / "manifest.json").write_text(
                    json.dumps({"status": "PLAN_READY_EXECUTION_DISABLED"}), encoding="utf-8"
                )
                return FinishedProcess()

            manager = Phase2JobManager(
                recording_roots=roots,
                artifacts_root=base / "artifacts",
                state_root=base / "jobs",
                configs={"test": config},
                popen_factory=popen_factory,
            )
            recording_id = discover_recordings(roots)[0]["recording_id"]
            job = manager.start(recording_id, "test")
            done = _wait_for_status(manager, job["job_id"], {"COMPLETED", "FAILED"})

            self.assertEqual(done["status"], "COMPLETED", done.get("error"))
            command, kwargs = calls[0]
            self.assertEqual(command[:3], [sys.executable, "-m", "geozigzag.phase2_pipeline"])
            self.assertEqual(command[command.index("--config") + 1], str(config.resolve()))
            self.assertEqual(command[command.index("--bag") + 1], str(bag.resolve()))
            self.assertFalse(kwargs["shell"])
            self.assertTrue(kwargs["start_new_session"])

    def test_pipeline_failure_redacts_server_paths_from_public_error(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            roots = [base / "bags"]
            bag = _write_rosbag(roots[0] / "field-day")
            config = base / "config.json"
            config.write_text("{}", encoding="utf-8")

            class FailedProcess:
                pid = 12346

                @staticmethod
                def poll():
                    return 2

                @staticmethod
                def wait():
                    return 2

            def popen_factory(command, **kwargs):
                run_dir = Path(command[command.index("--out") + 1])
                run_dir.mkdir(parents=True, exist_ok=False)
                (run_dir / "manifest.json").write_text(
                    json.dumps({
                        "status": "FAILED",
                        "error": {"message": f"Could not read {bag.resolve()}"},
                    }),
                    encoding="utf-8",
                )
                return FailedProcess()

            manager = Phase2JobManager(
                recording_roots=roots,
                artifacts_root=base / "artifacts",
                state_root=base / "jobs",
                configs={"test": config},
                popen_factory=popen_factory,
            )
            recording_id = discover_recordings(roots)[0]["recording_id"]

            job = manager.start(recording_id, "test")
            failed = _wait_for_status(manager, job["job_id"], {"FAILED"})

            self.assertNotIn(str(bag.resolve()), failed["error"])
            self.assertIn("field-day", failed["error"])

    def test_large_pipeline_jobs_are_serialized_per_server(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            roots = [base / "bags"]
            _write_rosbag(roots[0] / "field-a")
            _write_rosbag(roots[0] / "field-b")
            config = base / "config.json"
            config.write_text("{}", encoding="utf-8")
            commands = []

            def command_factory(config_path, bag_path, output_path, experimental_proposal):
                commands.append(output_path)
                code = (
                    "import json,pathlib,sys,time; p=pathlib.Path(sys.argv[1]); "
                    "p.mkdir(parents=True,exist_ok=False); time.sleep(.8); "
                    "(p/'manifest.json').write_text(json.dumps({'status':'PLAN_READY_EXECUTION_DISABLED'}))"
                )
                return [sys.executable, "-c", code, str(output_path)]

            manager = Phase2JobManager(
                recording_roots=roots,
                artifacts_root=base / "artifacts",
                state_root=base / "jobs",
                configs={"test": config},
                command_factory=command_factory,
            )
            recordings = discover_recordings(roots)
            first = manager.start(recordings[0]["recording_id"], "test")
            _wait_for_status(manager, first["job_id"], {"RUNNING"})
            second = manager.start(recordings[1]["recording_id"], "test")
            time.sleep(0.15)

            self.assertEqual(len(commands), 1)
            self.assertEqual(manager.get(second["job_id"])["status"], "PENDING")
            self.assertEqual(_wait_for_status(manager, first["job_id"], {"COMPLETED"})["status"], "COMPLETED")
            self.assertEqual(_wait_for_status(manager, second["job_id"], {"COMPLETED"})["status"], "COMPLETED")
            self.assertEqual(len(commands), 2)


if __name__ == "__main__":
    unittest.main()
