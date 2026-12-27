// Automated Playwright UI & end-to-end integration test for GeoZigZag Phase 3C Auto Reconnaissance.
// Launches a real GeoZigZag web_server with a deterministic simulated robot backend (zero Gazebo needed)
// and verifies the complete 9-step operator flow across desktop and mobile viewports.

const assert = require("node:assert/strict");
const { spawn } = require("node:child_process");
const { mkdir, readFile, mkdtemp, rm } = require("node:fs/promises");
const { tmpdir } = require("node:os");
const { join, resolve } = require("node:path");
const { test } = require("node:test");
const { chromium } = require("playwright");

const repoRoot = resolve(__dirname, "../..");
const screenshotDir = process.env.SCREENSHOT_DIR || "";
const chromePath = process.env.CHROME_PATH || "/usr/bin/google-chrome";

async function startTestServer(sessionsDir) {
  const serverScript = `
import json, math, sys, time, threading
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path
import yaml

from geozigzag.auto_recon import survey_xy_to_wgs84
from geozigzag.auto_recon_api import AutoReconManager
from geozigzag.web_server import REPO_ROOT, SemanticRequestHandler

origin = [42.613215, -5.560842]
oyaw = math.radians(15.0)
anchor = {
    "datum": "WGS84",
    "frame": "ENU",
    "origin_wgs84": origin,
    "origin_yaw_enu_rad": oyaw,
    "pose_source": "gnss_imu",
}
decision = {
    "status": "provisional_geometry",
    "longitudinal": {"status": "confirmed_observed", "endpoint_state": "observed", "reason": "synthetic observed", "observed_length_m": 7.0},
    "reason": "stable bilateral observed support and confirmed outer edges",
    "observations": 7,
    "travel_m": 6.4,
    "elapsed_wall_s": 34.2,
    "geographic_anchor": anchor,
    "final_fit": {
        "angle_rad": math.radians(-3.0),
        "offsets_m": [-1.52, -0.52, 0.50, 1.97],
        "pitches_m": [1.00, 1.02, 1.47],
        "spans_m": [[2.0, 9.0], [2.0, 9.0], [2.0, 9.0], [2.0, 9.0]],
        "uncertainty_m": [0.01, 0.01, 0.01, 0.01],
        "support": [6, 7, 7, 6],
        "bilateral": [True, True, True, False],
        "reliable": True,
    },
    "history": [
        {"view": 1, "pose": [0.0, 0.0, 0.0], "pose_wgs84": origin},
        {"view": 2, "pose": [0.1, -1.6, 0.0], "pose_wgs84": survey_xy_to_wgs84(0.1, -1.6, anchor), "yaw_enu_rad": oyaw},
        {"view": 3, "pose": [0.1, 1.9, 0.0], "pose_wgs84": survey_xy_to_wgs84(0.1, 1.9, anchor), "yaw_enu_rad": oyaw},
    ],
}

session_counter = [0]

class FakeProc:
    def __init__(self, target):
        self._stop = threading.Event()
        self._rc = None
        self.pid = 999999
        self._thread = threading.Thread(target=self._run, args=(target,), daemon=True)
        self._thread.start()
    def _run(self, target):
        self._rc = target(self._stop)
    def poll(self):
        return self._rc
    def terminate(self):
        self._stop.set()
    def kill(self):
        self._stop.set()
    def wait(self, timeout=None):
        self._thread.join(timeout=timeout)
        return self._rc

def fake_probe(**cfg):
    return {
        "connected": True,
        "robot_ns": cfg["robot_ns"],
        "ros_domain_id": cfg["ros_domain_id"],
        "use_sim_time": cfg["use_sim_time"],
        "sensors": {"gnss": True, "gnss_fix": True, "imu": True, "rgbd": True, "odom": True, "cmd_vel": True},
        "fromll_ready": True,
        "nav2_ready": True,
        "robot_pose_wgs84": origin,
        "message": "Robot sensors and Nav2 GPS stack online.",
        "checked_at": time.time(),
    }

def fake_start_recon(recon_dir: Path, meta: dict):
    session_counter[0] += 1
    idx = session_counter[0]
    if idx == 1:
        # First session stays running briefly so UI can test Cancel!
        def run_cancellable(stop_ev):
            (recon_dir / "progress.json").write_text(json.dumps({
                "status": "running", "reason": "observation_2", "observations": 2, "max_views": 44,
                "travel_m": 1.2, "detected_rows_count": 2, "bilateral_rows_count": 1,
                "live_pose_wgs84": origin, "views_wgs84": [origin],
            }))
            for _ in range(80):
                if stop_ev.is_set():
                    (recon_dir / "decision.json").write_text(json.dumps({
                        "status": "cancelled", "reason": "cancelled_by_operator", "observations": 2, "travel_m": 1.2
                    }))
                    return 0
                time.sleep(0.05)
            return 0
        return FakeProc(run_cancellable)
    # Second session shows live progress then finishes cleanly with full E04 geometry.
    def run_complete(stop_ev):
        (recon_dir / "progress.json").write_text(json.dumps({
            "status": "running", "reason": "observation_3", "observations": 3, "max_views": 44,
        "longitudinal": {"status": "indeterminate", "endpoint_state": "estimated", "reason": "Synthetic endpoint estimate"},
            "travel_m": 3.1, "detected_rows_count": 3, "bilateral_rows_count": 2,
            "live_pose_wgs84": origin, "views_wgs84": [origin],
        }))
        time.sleep(0.35)
        (recon_dir / "progress.json").write_text(json.dumps({
            "status": "provisional_geometry", "reason": decision["reason"], "observations": 7, "max_views": 44,
            "travel_m": 6.4, "detected_rows_count": 4, "bilateral_rows_count": 3,
            "live_pose_wgs84": decision["history"][-1]["pose_wgs84"],
            "views_wgs84": [h["pose_wgs84"] for h in decision["history"]],
        }))
        (recon_dir / "decision.json").write_text(json.dumps(decision))
        return 0
    return FakeProc(run_complete)

def fake_start_exec(yaml_path: Path, exec_dir: Path, cfg: dict):
    wps = yaml.safe_load(yaml_path.read_text())["waypoints"]
    trace = [[w["latitude"], w["longitude"]] for w in wps[::4]]
    def run_exec(_stop_ev):
        (exec_dir / "execution_progress.json").write_text(json.dumps({
            "status": "running", "reason": "Executing GPS waypoint 4/12", "executor": "nav2_gps",
            "current_waypoint": 4, "total_waypoints": 12, "elapsed_wall_s": 4.2,
            "robot_pose_wgs84": trace[min(2, len(trace)-1)], "trace_wgs84": trace[:3],
        }))
        time.sleep(0.35)
        (exec_dir / "execution_result.json").write_text(json.dumps({
            "status": "MISSION_COMPLETE", "reason": "All GPS waypoints completed via Nav2 followWaypoints",
            "executor": "nav2_gps", "raw_waypoint_count": len(wps), "nav2_goal_count": 12,
            "completed_goals": 12, "elapsed_wall_s": 14.8, "trace_wgs84": trace,
        }))
        return 0
    return FakeProc(run_exec)

mgr = AutoReconManager(
    sessions_root=sys.argv[1],
    robot_probe_fn=fake_probe,
    recon_starter_fn=fake_start_recon,
    exec_starter_fn=fake_start_exec,
)
SemanticRequestHandler.auto_recon_manager = mgr
SemanticRequestHandler.elevation_model = None
SemanticRequestHandler.catastro_source = None
handler = partial(SemanticRequestHandler, directory=str(REPO_ROOT))
server = ThreadingHTTPServer(("127.0.0.1", 0), handler)
print(f"PORT={server.server_address[1]}", flush=True)
server.serve_forever()
`;
  const proc = spawn("python3", ["-c", serverScript, sessionsDir], {
    cwd: repoRoot,
    stdio: ["ignore", "pipe", "pipe"],
  });
  const port = await new Promise((res, rej) => {
    let stderr = "";
    const timer = setTimeout(() => rej(new Error(`Server start timeout: ${stderr}`)), 10000);
    proc.stdout.on("data", chunk => {
      const m = String(chunk).match(/PORT=(\d+)/);
      if (m) {
        clearTimeout(timer);
        res(Number(m[1]));
      }
    });
    proc.stderr.on("data", chunk => {
      stderr += String(chunk);
    });
    proc.on("exit", code => {
      clearTimeout(timer);
      rej(new Error(`Server exited early (${code}): ${stderr}`));
    });
  });
  return { proc, url: `http://127.0.0.1:${port}/web/index.html` };
}

async function saveShot(page, name) {
  if (!screenshotDir) return;
  await mkdir(screenshotDir, { recursive: true });
  await page.screenshot({ path: join(screenshotDir, `${name}.png`), animations: "disabled" });
}

test("Phase 3C Studio auto-recon end-to-end flow: connect, cancel, recon, edit irregular spacings, GPS export, Nav2 execute", async () => {
  const tempRoot = await mkdtemp(join(tmpdir(), "gzz-p3c-ui-"));
  const server = await startTestServer(tempRoot);
  const browser = await chromium.launch({ executablePath: chromePath });
  try {
    const page = await browser.newPage({
      viewport: { width: 1440, height: 900 },
      reducedMotion: "reduce",
      ignoreHTTPSErrors: true,
    });
    const pageErrors = [];
    page.on("pageerror", err => pageErrors.push(err.message));

    await page.goto(`${server.url}?mode=coverage&terrain=off`, { waitUntil: "domcontentloaded" });
    await page.locator(".leaflet-zoom-animated").first().waitFor({ state: "attached" });

    // Default remains Manual configuration
    assert.equal(await page.locator("#manualSourceBtn").getAttribute("aria-pressed"), "true");
    assert.equal(await page.locator("#autoReconTab").getAttribute("aria-pressed"), "false");
    assert.equal(await page.locator("#surveyTab").getAttribute("aria-pressed"), "false");

    // Switch to Auto recon mode
    await page.locator("#autoReconTab").click();
    assert.equal(await page.locator("#autoReconTab").getAttribute("aria-pressed"), "true");
    assert.equal(await page.locator("#autoReconPanel").isVisible(), true);
    assert.equal(await page.locator("#mapWorkspace").isVisible(), true);

    // Verify zero unnamed inputs and zero horizontal overflow at desktop + mobile widths
    for (const vp of [{ width: 1440, height: 900 }, { width: 390, height: 844 }, { width: 320, height: 568 }]) {
      await page.setViewportSize(vp);
      const check = await page.evaluate(() => ({
        overflow: document.documentElement.scrollWidth > innerWidth,
        unnamed: [...document.querySelectorAll("input, select")]
          .filter(el => el.getClientRects().length && !el.labels.length && !el.hasAttribute("aria-label"))
          .map(el => el.id),
      }));
      assert.deepEqual(check, { overflow: false, unnamed: [] }, `Viewport ${vp.width}x${vp.height}`);
    }
    await page.setViewportSize({ width: 1440, height: 900 });

    // Step 1: Connect robot
    await page.locator("#arConnectBtn").click();
    await page.locator("#arRobotStatus.ok").waitFor();
    assert.match(await page.locator("#arSensorBadges").textContent(), /GNSS fix: OK/);
    assert.match(await page.locator("#arSensorBadges").textContent(), /Nav2 \/fromLL: OK/);
    await saveShot(page, "phase3c-ui-01-connected");

    // Step 2a: Start recon & test Cancel
    await page.locator("#arStartReconBtn").click();
    await page.locator("#arCancelReconBtn:not([disabled])").waitFor();
    await page.locator("#arCancelReconBtn").click();
    await page.locator("#arReconStatus.warn").waitFor();
    assert.match(await page.locator("#arReconStatus").textContent(), /cancelled/i);

    // Step 2b: Start recon & let it complete with E04 irregular [1.00, 1.02, 1.47] m rows
    await page.locator("#arStartReconBtn").click();
    await page.locator("#arReconStatus.ok").waitFor({ timeout: 10000 });
    assert.equal(await page.locator("#arAislesTable .ar-aisle-row").count(), 3);
    assert.equal(await page.locator("#arPitch_0").inputValue(), "1.00");
    assert.equal(await page.locator("#arPitch_1").inputValue(), "1.02");
    assert.equal(await page.locator("#arPitch_2").inputValue(), "1.47");
    assert.match(await page.locator("#arAnchorStatus").textContent(), /Observed/);
    assert.match(await page.locator("#legendBody").textContent(), /Crop rows/);
    assert.match(await page.locator("#legendBody").textContent(), /Aisle centre lines/);
    await saveShot(page, "phase3c-ui-02-reconstructed");

    // Step 3: Edit geometry and verify Restore detected works cleanly
    await page.locator("#arPitch_1").fill("1.08");
    await page.locator("#arPitch_1").press("Tab");
    assert.equal(await page.locator("#arPitch_1").inputValue(), "1.08");
    await page.locator("#arRestoreDetectedBtn").click();
    assert.equal(await page.locator("#arPitch_1").inputValue(), "1.02");

    // Apply a clean operator review edit (length 7.2 m)
    const originalRowPath = await page.locator('path[stroke="#15803d"]').first().getAttribute("d");
    await page.locator("#arRowLengthM").fill("7.2");
    await page.locator("#arRowLengthM").press("Tab");
    assert.notEqual(await page.locator('path[stroke="#15803d"]').first().getAttribute("d"), originalRowPath);
    assert.ok(await page.locator("#arGeneratePlanBtn").isDisabled());
    await page.locator("#arConfirmLength").check();

    // Step 4: Generate WGS84 GPS mission via original GeoZigZag planner
    await page.locator("#arGeneratePlanBtn").click();
    await page.locator("#runState.ok").waitFor({ timeout: 10000 });
    assert.ok(Number(await page.locator("#statPoints").textContent()) >= 40);
    assert.equal(await page.locator("#arExportLinks a.download").count(), 4);
    await saveShot(page, "phase3c-ui-03-gps-mission");

    // Verify standard Studio downloads work identically to manual mode
    for (const [id, regex] of [
      ["downloadYaml", /^waypoints:/],
      ["downloadCsv", /^latitude,longitude,yaw/],
      ["downloadArduPilot", /^QGC WPL 110/],
    ]) {
      const ev = page.waitForEvent("download");
      await page.locator(`#${id}`).click();
      const text = await readFile(await (await ev).path(), "utf8");
      assert.match(text, regex);
    }

    await page.locator("#arRowLengthM").fill("7.3");
    assert.ok(await page.locator("#arExecuteBtn").isDisabled());
    await page.locator("#arRowLengthM").fill("7.4");
    assert.ok(await page.locator("#arGeneratePlanBtn").isDisabled());
    await page.locator("#arConfirmLength").check();
    await page.locator("#arGeneratePlanBtn").click();
    await page.locator("#arExportLinks a.download").first().waitFor();

    // Step 5: Execute GPS mission via Nav2
    await page.locator("#arExecuteBtn").click();
    await page.locator("#arExecStatus.ok").waitFor({ timeout: 10000 });
    assert.match(await page.locator("#arExecStatus").textContent(), /completed/);
    assert.match(await page.locator("#arExecStatus").textContent(), /12\/12/);
    await saveShot(page, "phase3c-ui-04-executed");

    // Exercise the new evidence states without starting a robot or modifying stored sessions.
    const sid = await page.evaluate(() => window.GeoZigZagAutoRecon.getState().sessionId);
    const sessionUrl = `**/api/auto-recon/sessions/${sid}`;
    await page.route(sessionUrl, async route => {
      const response = await route.fetch();
      const payload = await response.json();
      payload.mission = null;
      payload.execution = null;
      payload.geometry.longitudinal = { status: "indeterminate", endpoint_state: "out_of_range", reason: "Synthetic endpoint outside sensor range", observed_length_m: null };
      await route.fulfill({ response, json: payload });
    });
    await page.evaluate(id => window.GeoZigZagAutoRecon.refreshSession(id, { resetEdits: true }), sid);
    assert.match(await page.locator("#arAnchorStatus").textContent(), /Out of range/);
    assert.match(await page.locator("#arLongitudinalStatus").textContent(), /indeterminate/);
    assert.ok(await page.locator("#arGeneratePlanBtn").isDisabled());
    await page.locator("#arConfirmLength").check();
    assert.ok(await page.locator("#arGeneratePlanBtn").isEnabled());
    await page.locator("#arRowLengthM").fill("8.0");
    assert.equal(await page.locator("#arConfirmLength").isChecked(), false);
    assert.ok(await page.locator("#arGeneratePlanBtn").isDisabled());
    await page.unroute(sessionUrl);

    await page.route(sessionUrl, async route => {
      const response = await route.fetch();
      const payload = await response.json();
      payload.status = "waiting_gnss";
      payload.running = true;
      payload.geometry = null;
      payload.mission = null;
      payload.execution = null;
      payload.reason = "geographic_anchor_pending";
      payload.progress = { status: "waiting_for_geographic_anchor", anchor_timeout_remaining_s: 23, observations: 0 };
      await route.fulfill({ response, json: payload });
    });
    await page.evaluate(id => window.GeoZigZagAutoRecon.refreshSession(id, { resetEdits: true }), sid);
    assert.match(await page.locator("#arReconStatus").textContent(), /Waiting for a valid GNSS\/IMU/);
    assert.match(await page.locator("#arReconStatus").textContent(), /23 s remaining/);
    await page.unroute(sessionUrl);

    // Switch back to manual mode and verify untouched compatibility
    await page.locator("#manualSourceBtn").click();
    assert.equal(await page.locator("#coveragePanel").isVisible(), true);
    assert.equal(await page.locator("#autoReconPanel").isVisible(), false);

    assert.deepEqual(pageErrors, []);
  } finally {
    await browser.close();
    server.proc.kill("SIGTERM");
    await rm(tempRoot, { recursive: true, force: true });
  }
});
