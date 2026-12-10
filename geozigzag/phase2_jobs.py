"""Server-owned asynchronous jobs for the existing Phase 2 pipeline."""

from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence

from .phase2_recordings import DEFAULT_PHASE2_BAG_ROOT, resolve_recording, validate_recording

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PHASE2_JOBS_DIR = Path.home() / ".local/share/geozigzag/phase2/web_jobs"
DEFAULT_PHASE2_CONFIGS = {
    "wildboar2_survey": REPO_ROOT / "configs/phase2_wildboar2_survey.json",
}
_SAFE_JOB_ID = re.compile(r"^job_[0-9a-f]{32}$")
_TERMINAL_STATES = {"COMPLETED", "FAILED", "CANCELLED", "INTERRUPTED"}
_PUBLIC_FIELDS = (
    "job_id",
    "recording_id",
    "recording_name",
    "config_id",
    "status",
    "stage",
    "started_at",
    "updated_at",
    "elapsed_seconds",
    "cancel_requested",
    "validation",
    "run_id",
    "run_status",
    "error",
)


def build_pipeline_command(
    config_path: Path,
    bag_path: Path,
    output_path: Path,
    experimental_proposal: bool = False,
) -> list[str]:
    """Build a fixed argv for the existing offline pipeline; never use a shell."""
    command = [
        sys.executable,
        "-m",
        "geozigzag.phase2_pipeline",
        "--config",
        str(config_path),
        "--bag",
        str(bag_path),
        "--out",
        str(output_path),
    ]
    if experimental_proposal:
        command.append("--complete-experimental-mission")
    return command


class Phase2JobManager:
    """Run validated bags independently of browser requests and persist job state."""

    def __init__(
        self,
        *,
        recording_roots: Sequence[Path] | None = None,
        artifacts_root: Path | None = None,
        state_root: Path | None = None,
        configs: Mapping[str, Path] | None = None,
        command_factory: Callable[[Path, Path, Path, bool], list[str]] | None = None,
        popen_factory: Callable[..., subprocess.Popen] | None = None,
    ) -> None:
        self.recording_roots = list(recording_roots or [DEFAULT_PHASE2_BAG_ROOT])
        self.artifacts_root = Path(artifacts_root or (Path.home() / ".local/share/geozigzag/phase2/artifacts")).expanduser().resolve()
        self.state_root = Path(state_root or DEFAULT_PHASE2_JOBS_DIR).expanduser().resolve()
        self.configs = {
            key: Path(value).expanduser().resolve(strict=True)
            for key, value in (configs if configs is not None else DEFAULT_PHASE2_CONFIGS).items()
        }
        self.command_factory = command_factory or build_pipeline_command
        self.popen_factory = popen_factory or subprocess.Popen
        self._lock = threading.RLock()
        self._pipeline_semaphore = threading.Semaphore(1)
        self._jobs: dict[str, dict[str, Any]] = {}
        self._active: dict[tuple[str, str, bool], str] = {}
        self.state_root.mkdir(parents=True, exist_ok=True, mode=0o700)
        self._load_existing_state()

    def _state_path(self, job_id: str) -> Path:
        return self.state_root / f"{job_id}.json"

    def _load_existing_state(self) -> None:
        for state_path in sorted(self.state_root.glob("job_*.json")):
            try:
                saved = json.loads(state_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            job_id = saved.get("job_id")
            if not isinstance(job_id, str) or not _SAFE_JOB_ID.fullmatch(job_id):
                continue
            saved.setdefault("log_tail", [])
            saved["_start_monotonic"] = None
            saved["_process"] = None
            saved["_cancel_event"] = threading.Event()
            saved["_signal_sent"] = False
            saved["_run_dir"] = None
            saved["_log_path"] = None
            saved["_active_key"] = None
            if saved.get("status") not in _TERMINAL_STATES:
                saved.update({
                    "status": "INTERRUPTED",
                    "stage": "unknown",
                    "error": "The web server restarted; check the experiment artifacts before retrying this job.",
                    "updated_at": _now_iso(),
                })
                self._persist(saved)
            self._jobs[job_id] = saved

    def _persist(self, job: dict[str, Any]) -> None:
        payload = {key: job.get(key) for key in _PUBLIC_FIELDS}
        payload["log_tail"] = job.get("log_tail", [])
        state_path = self._state_path(job["job_id"])
        temporary = self.state_root / f".{job['job_id']}.{uuid.uuid4().hex}.tmp"
        temporary.write_text(json.dumps(payload, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
        try:
            temporary.chmod(0o600)
            os.replace(temporary, state_path)
            state_path.chmod(0o600)
        finally:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass

    @staticmethod
    def _safe_log_tail(path: Path | None, hidden_paths: Sequence[Path]) -> list[str]:
        if path is None:
            return []
        try:
            with path.open("rb") as stream:
                stream.seek(0, os.SEEK_END)
                size = stream.tell()
                stream.seek(max(0, size - 48_000))
                lines = stream.read().decode("utf-8", errors="replace").splitlines()[-80:]
        except OSError:
            return []
        output = []
        for line in lines:
            for hidden in hidden_paths:
                if hidden:
                    line = line.replace(str(hidden), hidden.name or "[server path]")
            output.append(line[:1200])
        return output

    def _redact_server_paths(self, message: str, job: dict[str, Any]) -> str:
        for hidden in (job.get("_recording_path"), job.get("_config_path"), self.artifacts_root):
            if hidden:
                message = message.replace(str(hidden), hidden.name or "[server path]")
        return message[:1000]

    def _public(self, job: dict[str, Any], *, reused: bool = False) -> dict[str, Any]:
        with self._lock:
            public = {key: job.get(key) for key in _PUBLIC_FIELDS}
            started = job.get("_start_monotonic")
            if started is not None and job.get("status") not in _TERMINAL_STATES:
                public["elapsed_seconds"] = round(max(0.0, time.monotonic() - started), 1)
            public["log_tail"] = self._safe_log_tail(
                job.get("_log_path"),
                [job.get("_recording_path"), job.get("_config_path"), self.artifacts_root],
            ) or list(job.get("log_tail", []))
            if reused:
                public["reused"] = True
            return public

    def list(self) -> list[dict[str, Any]]:
        with self._lock:
            jobs = list(self._jobs.values())
        jobs.sort(key=lambda job: job.get("started_at", ""), reverse=True)
        return [self._public(job) for job in jobs]

    def get(self, job_id: str) -> dict[str, Any]:
        if not isinstance(job_id, str) or not _SAFE_JOB_ID.fullmatch(job_id):
            raise ValueError("Invalid job_id.")
        with self._lock:
            job = self._jobs.get(job_id)
        if job is None:
            raise KeyError("Unknown job_id.")
        return self._public(job)

    def start(
        self,
        recording_id: str,
        config_id: str = "wildboar2_survey",
        experimental_proposal: bool = False,
    ) -> dict[str, Any]:
        if not isinstance(config_id, str) or config_id not in self.configs:
            raise ValueError("Unsupported Phase 2 pipeline configuration.")
        if not isinstance(experimental_proposal, bool):
            raise ValueError("experimental_proposal must be a boolean.")
        config_path = self.configs[config_id]
        if not config_path.is_file():
            raise ValueError("Configured Phase 2 pipeline configuration is unavailable.")
        recording_path = resolve_recording(self.recording_roots, recording_id)
        active_key = (recording_id, config_id, experimental_proposal)
        with self._lock:
            previous_id = self._active.get(active_key)
            previous = self._jobs.get(previous_id) if previous_id else None
            if previous is not None and previous.get("status") not in _TERMINAL_STATES:
                return self._public(previous, reused=True)

            job_id = f"job_{uuid.uuid4().hex}"
            output_path = self.artifacts_root / "browser-imports" / job_id
            if output_path.exists():
                raise FileExistsError("A unique Phase 2 output directory already exists; refusing to overwrite it.")
            job = {
                "job_id": job_id,
                "recording_id": recording_id,
                "recording_name": recording_path.name,
                "config_id": config_id,
                "status": "PENDING",
                "stage": "queued",
                "started_at": _now_iso(),
                "updated_at": _now_iso(),
                "elapsed_seconds": 0.0,
                "cancel_requested": False,
                "validation": None,
                "run_id": None,
                "run_status": None,
                "error": None,
                "log_tail": [],
                "_recording_path": recording_path,
                "_config_path": config_path,
                "_run_dir": output_path,
                "_log_path": self.state_root / f"{job_id}.log",
                "_process": None,
                "_cancel_event": threading.Event(),
                "_signal_sent": False,
                "_active_key": active_key,
                "_start_monotonic": time.monotonic(),
            }
            self._jobs[job_id] = job
            self._active[active_key] = job_id
            self._persist(job)
            worker = threading.Thread(
                target=self._run_job,
                args=(job_id, bool(experimental_proposal)),
                name=f"phase2-{job_id}",
                daemon=True,
            )
            job["_thread"] = worker
            worker.start()
        return self._public(job)

    def _update(self, job_id: str, **fields: Any) -> None:
        with self._lock:
            job = self._jobs[job_id]
            job.update(fields)
            job["updated_at"] = _now_iso()
            started = job.get("_start_monotonic")
            if started is not None:
                job["elapsed_seconds"] = round(max(0.0, time.monotonic() - started), 1)
            if job.get("_log_path"):
                hidden_paths = [job.get("_recording_path"), job.get("_config_path"), self.artifacts_root]
                job["log_tail"] = self._safe_log_tail(job.get("_log_path"), hidden_paths)
            self._persist(job)

    def _stage_for(self, run_dir: Path) -> str:
        if (run_dir / "visualizations" / "topdown_reconstruction.png").exists():
            return "reports and visualizations"
        if (run_dir / "planning" / "parameter_summary.json").exists():
            return "mission planning and validation"
        if (run_dir / "reconstruction" / "frame_processing.json").exists():
            return "odometry comparison and geometry estimation"
        if (run_dir / "logs" / "reconstruction.log").exists():
            return "RGB-D reconstruction"
        return "starting pipeline"

    def _signal_process(self, job: dict[str, Any], sig: int) -> None:
        process = job.get("_process")
        if process is None or job.get("_signal_sent"):
            return
        try:
            os.killpg(process.pid, sig)
            job["_signal_sent"] = True
        except ProcessLookupError:
            job["_signal_sent"] = True
        except OSError:
            try:
                process.send_signal(sig)
                job["_signal_sent"] = True
            except OSError:
                pass

    def _run_job(self, job_id: str, experimental_proposal: bool) -> None:
        with self._lock:
            job = self._jobs[job_id]
        process: subprocess.Popen | None = None
        log_handle = None
        acquired = False
        try:
            while not acquired:
                if job["_cancel_event"].is_set():
                    self._update(job_id, status="CANCELLED", stage="cancelled", cancel_requested=True)
                    return
                acquired = self._pipeline_semaphore.acquire(timeout=0.1)
            self._update(job_id, status="VALIDATING", stage="recording integrity")
            validation = validate_recording(job["_recording_path"])
            self._update(job_id, validation=validation)
            if job["_cancel_event"].is_set():
                self._update(job_id, status="CANCELLED", stage="cancelled", cancel_requested=True)
                return
            if not validation.get("valid"):
                details = " ".join(validation.get("errors", [])) or "Recording validation failed."
                self._update(job_id, status="FAILED", stage="validation failed", error=details)
                return

            run_dir: Path = job["_run_dir"]
            parent = run_dir.parent
            parent.mkdir(parents=True, exist_ok=True)
            try:
                parent.resolve(strict=True).relative_to(self.artifacts_root.resolve(strict=True))
            except (OSError, ValueError) as exc:
                raise ValueError("Configured Phase 2 artifact directory is not safely rooted.") from exc
            if run_dir.exists():
                raise FileExistsError("Refusing to overwrite an existing Phase 2 run directory.")
            command = self.command_factory(
                job["_config_path"], job["_recording_path"], run_dir, experimental_proposal
            )
            if not isinstance(command, list) or not command or not all(isinstance(part, str) for part in command):
                raise ValueError("Pipeline command builder must return a non-empty argument list.")
            environment = os.environ.copy()
            existing_pythonpath = environment.get("PYTHONPATH")
            environment["PYTHONPATH"] = str(REPO_ROOT) + (
                os.pathsep + existing_pythonpath if existing_pythonpath else ""
            )
            log_handle = job["_log_path"].open("a", encoding="utf-8", buffering=1)
            process = self.popen_factory(
                command,
                cwd=str(REPO_ROOT),
                env=environment,
                stdout=log_handle,
                stderr=subprocess.STDOUT,
                shell=False,
                start_new_session=True,
                text=True,
            )
            with self._lock:
                job["_process"] = process
                if job["_cancel_event"].is_set():
                    self._signal_process(job, signal.SIGINT)
            self._update(job_id, status="RUNNING", stage=self._stage_for(run_dir))

            last_update = 0.0
            while process.poll() is None:
                with self._lock:
                    if job["_cancel_event"].is_set():
                        self._signal_process(job, signal.SIGINT)
                stage = self._stage_for(run_dir)
                now = time.monotonic()
                if stage != job.get("stage") or now - last_update >= 1.0:
                    self._update(job_id, stage=stage)
                    last_update = now
                time.sleep(0.15)
            return_code = process.wait()
            if log_handle:
                log_handle.flush()
            run_id, run_status = self._read_run_status(job["_run_dir"])
            if job["_cancel_event"].is_set():
                self._update(
                    job_id,
                    status="CANCELLED",
                    stage="cancelled",
                    run_id=run_id,
                    run_status=run_status,
                    cancel_requested=True,
                    error="Processing was cancelled; partial artifacts were retained.",
                )
            elif return_code == 0 and run_status and run_status != "FAILED":
                self._update(
                    job_id,
                    status="COMPLETED",
                    stage="complete",
                    run_id=run_id,
                    run_status=run_status,
                    error=None,
                )
            else:
                error = self._manifest_error(job["_run_dir"]) or f"Pipeline exited with status {return_code}."
                error = self._redact_server_paths(error, job)
                self._update(
                    job_id,
                    status="FAILED",
                    stage="failed",
                    run_id=run_id,
                    run_status=run_status,
                    error=error,
                )
        except Exception as exc:
            safe_message = self._redact_server_paths(str(exc), job)
            self._update(job_id, status="FAILED", stage="failed", error=f"{type(exc).__name__}: {safe_message[:1000]}")
        finally:
            if process is not None:
                with self._lock:
                    job["_process"] = None
                    active_key = job.get("_active_key")
                    if active_key and self._active.get(active_key) == job_id:
                        self._active.pop(active_key, None)
            if log_handle:
                try:
                    log_handle.close()
                except OSError:
                    pass
            if acquired:
                self._pipeline_semaphore.release()

    @staticmethod
    def _read_run_status(run_dir: Path) -> tuple[str | None, str | None]:
        manifest_path = run_dir / "manifest.json"
        try:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return None, None
        try:
            run_id = "__".join(run_dir.relative_to(run_dir.parents[1]).parts)
        except ValueError:
            run_id = None
        return run_id, manifest.get("status")

    @staticmethod
    def _manifest_error(run_dir: Path) -> str | None:
        try:
            manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return None
        error = manifest.get("error")
        if isinstance(error, dict):
            message = error.get("message")
            return str(message)[:1000] if message else None
        return None

    def cancel(self, job_id: str) -> dict[str, Any]:
        if not isinstance(job_id, str) or not _SAFE_JOB_ID.fullmatch(job_id):
            raise ValueError("Invalid job_id.")
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                raise KeyError("Unknown job_id.")
            if job.get("status") in _TERMINAL_STATES:
                return self._public(job)
            job["_cancel_event"].set()
            job["cancel_requested"] = True
            self._signal_process(job, signal.SIGINT)
            job["status"] = "CANCEL_REQUESTED"
            job["updated_at"] = _now_iso()
            self._persist(job)
        return self._public(job)


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")
