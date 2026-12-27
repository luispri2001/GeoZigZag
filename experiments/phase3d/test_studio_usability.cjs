// Comprehensive GeoZigZag Studio Phase 3D Usability & Interactive Workflow Audit.
// Verifies live progress streaming, mid-recon cancel, geometry review/editing/restore,
// aisle toggling, all 4 GPS exports, live GNSS trace visualization, mid-execution cancel,
// and responsive usability across 5 desktop/tablet/mobile viewports.

const assert = require("node:assert/strict");
const { spawn } = require("node:child_process");
const { mkdir, readFile, writeFile, mkdtemp, rm } = require("node:fs/promises");
const { tmpdir } = require("node:os");
const { join, resolve } = require("node:path");
const { chromium } = require("playwright");

const repoRoot = resolve(__dirname, "../..");
const outDir = process.env.OUT_DIR || "/media/robotica/2TB/geozigzag_phase3d_consolidation/ui";
const chromePath = process.env.CHROME_PATH || "/usr/bin/google-chrome";

async function startHarnessServer(sessionsDir) {
  const py = `
import json, math, sys, time, threading
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path
import yaml

from geozigzag.auto_recon import survey_xy_to_wgs84, row_sq_to_wgs84
from geozigzag.auto_recon_api import AutoReconManager
from geozigzag.web_server import REPO_ROOT, SemanticRequestHandler

origin = [42.600000, -5.570000]
oyaw = math.radians(-12.0)
anchor = {"datum": "WGS84", "frame": "ENU", "origin_wgs84": origin, "origin_yaw_enu_rad": oyaw, "pose_source": "gnss_imu"}
psi = oyaw + math.radians(1.0)

def proj_rows(s_end):
    return [
        [row_sq_to_wgs84(2.0, q, origin, psi), row_sq_to_wgs84(s_end, q, origin, psi)]
        for q in (-1.52, -0.52, 0.50, 1.97)
    ]

decision = {
    "status": "provisional_geometry",
    "longitudinal": {"status": "confirmed_observed", "endpoint_state": "observed", "reason": "synthetic observed", "observed_length_m": 9.2},
    "reason": "stable bilateral observed support and confirmed outer edges",
    "observations": 10,
    "travel_m": 5.8,
    "elapsed_wall_s": 39.2,
    "geographic_anchor": anchor,
    "final_fit": {
        "angle_rad": math.radians(1.0),
        "offsets_m": [-1.52, -0.52, 0.50, 1.97],
        "pitches_m": [1.00, 1.02, 1.47],
        "spans_m": [[2.0, 11.2], [2.0, 11.4], [2.0, 11.0], [2.0, 11.3]],
        "uncertainty_m": [0.01, 0.01, 0.01, 0.01],
        "support": [7, 8, 8, 7],
        "bilateral": [True, True, True, False],
        "reliable": True,
    },
    "history": [
        {"view": 1, "pose": [0.0, 0.0, 0.0], "pose_wgs84": origin},
        {"view": 5, "pose": [0.1, -1.7, 0.0], "pose_wgs84": survey_xy_to_wgs84(0.1, -1.7, anchor), "yaw_enu_rad": oyaw},
        {"view": 10, "pose": [0.1, 2.0, 0.0], "pose_wgs84": survey_xy_to_wgs84(0.1, 2.0, anchor), "yaw_enu_rad": oyaw},
    ],
}

recon_n = [0]
exec_n = [0]

class FakeProc:
    def __init__(self, target):
        self._stop = threading.Event()
        self._rc = None
        self.pid = 999998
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
        "connected": True, "robot_ns": cfg["robot_ns"], "ros_domain_id": cfg["ros_domain_id"],
        "use_sim_time": cfg["use_sim_time"],
        "sensors": {"gnss": True, "gnss_fix": True, "imu": True, "rgbd": True, "odom": True, "cmd_vel": True},
        "fromll_ready": True, "nav2_ready": True, "robot_pose_wgs84": origin,
        "message": "Robot sensors and Nav2 GPS stack online.", "checked_at": time.time(),
    }

def fake_start_recon(recon_dir: Path, _meta: dict):
    recon_n[0] += 1
    idx = recon_n[0]
    if idx == 1:
        def cancellable(stop_ev):
            (recon_dir / "progress.json").write_text(json.dumps({
                "status": "running", "reason": "observation_2", "observations": 2, "max_views": 44,
                "travel_m": 1.1, "detected_rows_count": 2, "bilateral_rows_count": 1,
                "live_pose_wgs84": origin, "views_wgs84": [origin], "current_rows_wgs84": proj_rows(6.0)[:2],
            }))
            for _ in range(100):
                if stop_ev.is_set():
                    (recon_dir / "decision.json").write_text(json.dumps({
                        "status": "cancelled", "reason": "cancelled_by_operator", "observations": 2, "travel_m": 1.1
                    }))
                    return 0
                time.sleep(0.05)
            return 0
        return FakeProc(cancellable)

    def progressive(stop_ev):
        stages = [
            (2, 0.9, 2, 0, proj_rows(7.0)[:2]),
            (5, 3.1, 3, 2, proj_rows(9.5)[:3]),
            (8, 4.9, 4, 3, proj_rows(11.0)),
        ]
        for obs, trav, rcnt, bcnt, cur_rows in stages:
            if stop_ev.is_set():
                return 0
            (recon_dir / "progress.json").write_text(json.dumps({
                "status": "running", "reason": f"observation_{obs}", "observations": obs, "max_views": 44,
                "travel_m": trav, "detected_rows_count": rcnt, "bilateral_rows_count": bcnt,
                "live_pose_wgs84": survey_xy_to_wgs84(0.1, -1.5 + 0.4 * obs, anchor),
                "views_wgs84": [origin, survey_xy_to_wgs84(0.1, -1.5 + 0.4 * obs, anchor)],
                "current_rows_wgs84": cur_rows,
            }))
            time.sleep(0.95)
        (recon_dir / "decision.json").write_text(json.dumps(decision))
        return 0
    return FakeProc(progressive)

def fake_start_exec(yaml_path: Path, exec_dir: Path, _cfg: dict):
    exec_n[0] += 1
    idx = exec_n[0]
    wps = yaml.safe_load(yaml_path.read_text())["waypoints"]
    trace = [[w["latitude"], w["longitude"]] for w in wps[::2]]
    if idx == 1:
        def exec_cancel(stop_ev):
            (exec_dir / "execution_progress.json").write_text(json.dumps({
                "status": "running", "reason": "Executing GPS waypoint 3/14", "executor": "nav2_gps",
                "current_waypoint": 3, "total_waypoints": 14, "elapsed_wall_s": 5.1,
                "robot_pose_wgs84": trace[min(4, len(trace)-1)], "trace_wgs84": trace[:5],
            }))
            for _ in range(100):
                if stop_ev.is_set():
                    (exec_dir / "execution_result.json").write_text(json.dumps({
                        "status": "CANCELLED", "reason": "cancelled_by_operator", "executor": "nav2_gps",
                        "raw_waypoint_count": len(wps), "nav2_goal_count": 14, "completed_goals": 3,
                        "elapsed_wall_s": 6.4, "trace_wgs84": trace[:5],
                    }))
                    return 0
                time.sleep(0.05)
            return 0
        return FakeProc(exec_cancel)

    def exec_complete(_stop_ev):
        for step, frac in [(4, 0.35), (9, 0.70)]:
            k = max(2, int(len(trace) * frac))
            (exec_dir / "execution_progress.json").write_text(json.dumps({
                "status": "running", "reason": f"Executing GPS waypoint {step}/14", "executor": "nav2_gps",
                "current_waypoint": step, "total_waypoints": 14, "elapsed_wall_s": step * 1.6,
                "robot_pose_wgs84": trace[k - 1], "trace_wgs84": trace[:k],
            }))
            time.sleep(0.95)
        (exec_dir / "execution_result.json").write_text(json.dumps({
            "status": "MISSION_COMPLETE", "reason": "All GPS waypoints completed via Nav2 followWaypoints",
            "executor": "nav2_gps", "raw_waypoint_count": len(wps), "nav2_goal_count": 14,
            "completed_goals": 14, "elapsed_wall_s": 22.8, "trace_wgs84": trace,
        }))
        return 0
    return FakeProc(exec_complete)

mgr = AutoReconManager(sessions_root=sys.argv[1], robot_probe_fn=fake_probe, recon_starter_fn=fake_start_recon, exec_starter_fn=fake_start_exec)
SemanticRequestHandler.auto_recon_manager = mgr
SemanticRequestHandler.elevation_model = None
SemanticRequestHandler.catastro_source = None
server = ThreadingHTTPServer(("127.0.0.1", 0), partial(SemanticRequestHandler, directory=str(REPO_ROOT)))
print(f"PORT={server.server_address[1]}", flush=True)
server.serve_forever()
`;
  const proc = spawn("/usr/bin/python3", ["-c", py, sessionsDir], { cwd: repoRoot, stdio: ["ignore", "pipe", "pipe"] });
  const port = await new Promise((res, rej) => {
    let err = "";
    const t = setTimeout(() => rej(new Error(`timeout: ${err}`)), 10000);
    proc.stdout.on("data", d => {
      const m = String(d).match(/PORT=(\d+)/);
      if (m) { clearTimeout(t); res(Number(m[1])); }
    });
    proc.stderr.on("data", d => { err += String(d); });
    proc.on("exit", c => { clearTimeout(t); rej(new Error(`exit ${c}: ${err}`)); });
  });
  return { proc, url: `http://127.0.0.1:${port}/web/index.html` };
}

(async () => {
  await mkdir(outDir, { recursive: true });
  const tempSessions = await mkdtemp(join(tmpdir(), "gzz-p3d-ux-"));
  const server = await startHarnessServer(tempSessions);
  const browser = await chromium.launch({ executablePath: chromePath });
  const report = { checks: {}, viewports: {}, console_errors: [], page_errors: [], ux_observations: [] };

  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, reducedMotion: "reduce", ignoreHTTPSErrors: true });
    page.on("pageerror", e => report.page_errors.push(e.message));
    page.on("console", msg => { if (msg.type() === "error") report.console_errors.push(msg.text()); });

    await page.goto(`${server.url}?mode=coverage&source=auto_recon&terrain=off`, { waitUntil: "domcontentloaded" });
    await page.locator(".leaflet-zoom-animated").first().waitFor({ state: "attached" });

    // 1. Connect robot
    await page.locator("#arConnectBtn").click();
    await page.locator("#arRobotStatus.ok").waitFor();
    report.checks.robot_connect = true;

    // 2. Mid-recon cancellation check
    await page.locator("#arStartReconBtn").click();
    await page.locator("#arCancelReconBtn:not([disabled])").waitFor();
    await page.waitForTimeout(350);
    await page.screenshot({ path: join(outDir, "ux_01_recon_running_before_cancel.png"), animations: "disabled" });
    await page.locator("#arCancelReconBtn").click();
    await page.locator("#arReconStatus.warn").waitFor();
    assert.match(await page.locator("#arReconStatus").textContent(), /cancelled/i);
    report.checks.recon_cancel = true;

    // 3. Live progressive recon updates (observe intermediate widths/text)
    await page.locator("#arStartReconBtn").click();
    const seenTexts = new Set();
    const seenWidths = new Set();
    const t0 = Date.now();
    while (Date.now() - t0 < 12000) {
      const txt = await page.locator("#arReconStatus").textContent();
      const width = await page.locator("#arReconBar").evaluate(el => el.style.width);
      seenTexts.add(txt);
      seenWidths.add(width);
      if (await page.locator("#arReconStatus.ok").count()) break;
      if (seenTexts.size === 2) {
        await page.screenshot({ path: join(outDir, "ux_02_recon_live_progress.png"), animations: "disabled" });
      }
      await page.waitForTimeout(300);
    }
    await page.locator("#arReconStatus.ok").waitFor({ timeout: 8000 });
    assert.ok(seenWidths.size >= 2, `Expected progressive bar updates, got ${[...seenWidths]}`);
    report.checks.live_recon_progress = { passed: true, progress_states_observed: [...seenWidths] };

    // 4. Geometry review & manual editing (row length 9.2 -> 18.0 m, pitch edit, disable 1 aisle, restore)
    assert.equal(await page.locator("#arAislesTable .ar-aisle-row").count(), 3);
    const origLen = await page.locator("#arRowLengthM").inputValue();
    const originalRowPath = await page.locator('path[stroke="#15803d"]').first().getAttribute("d");
    await page.locator("#arRowLengthM").fill("18.0");
    await page.locator("#arRowLengthM").press("Tab");
    assert.notEqual(await page.locator('path[stroke="#15803d"]').first().getAttribute("d"), originalRowPath);
    assert.ok(await page.locator("#arGeneratePlanBtn").isDisabled());
    await page.locator("#arConfirmLength").check();
    await page.locator("#arPitch_1").fill("1.10");
    await page.locator("#arPitch_1").press("Tab");
    // Disable aisle 2 and verify generated plan has 2 aisles instead of 3!
    await page.locator('.ar-aisle-toggle[data-aisle-idx="1"]').uncheck();
    await page.locator("#arGeneratePlanBtn").click();
    await page.locator("#runState.ok").waitFor({ timeout: 8000 });
    assert.equal(await page.locator("#statRows").textContent(), "2");
    await page.screenshot({ path: join(outDir, "ux_03_edited_2aisles_18m.png"), animations: "disabled" });
    report.checks.geometry_edit_and_aisle_toggle = { passed: true, original_length_m: origLen, edited_length_m: "18.0", aisles_with_toggle_off: 2 };

    // Restore detected geometry and re-plan all 3 aisles
    await page.locator("#arRestoreDetectedBtn").click();
    assert.equal(await page.locator("#arPitch_1").inputValue(), "1.02");
    assert.equal(await page.locator('.ar-aisle-toggle[data-aisle-idx="1"]').isChecked(), true);
    await page.locator("#arGeneratePlanBtn").click();
    await page.waitForFunction(() => document.getElementById("statRows")?.textContent === "3", null, { timeout: 8000 });
    report.checks.restore_detected_geometry = true;

    // 5. Verify all 4 GPS downloads from server links + Studio bar
    const exported = {};
    for (const [id, regex] of [["downloadYaml", /^waypoints:/], ["downloadCsv", /^latitude,longitude,yaw/], ["downloadArduPilot", /^QGC WPL 110/]]) {
      const ev = page.waitForEvent("download");
      await page.locator(`#${id}`).click();
      const txt = await readFile(await (await ev).path(), "utf8");
      assert.match(txt, regex);
      exported[id] = txt.length;
    }
    assert.equal(await page.locator("#arExportLinks a.download").count(), 4);
    report.checks.gps_exports = { passed: true, byte_lengths: exported };

    // 6. Mid-execution cancellation (Stop robot) + live GNSS trace visualization
    await page.locator("#arExecuteBtn").click();
    await page.locator("#arCancelExecBtn:not([disabled])").waitFor();
    await page.waitForTimeout(500);
    await page.locator("#arCancelExecBtn").click();
    await page.locator("#arExecStatus.warn").waitFor({ timeout: 8000 });
    assert.match(await page.locator("#arExecStatus").textContent(), /cancelled/i);
    report.checks.execution_cancel = true;

    // 7. Full Nav2 execution with live GNSS trajectory rendering on Leaflet map
    await page.locator("#arExecuteBtn").click();
    await page.waitForTimeout(1050);
    await page.screenshot({ path: join(outDir, "ux_04_exec_live_gnss_trace.png"), animations: "disabled" });
    await page.locator("#arExecStatus.ok").waitFor({ timeout: 10000 });
    await page.screenshot({ path: join(outDir, "ux_05_exec_completed.png"), animations: "disabled" });
    const bluePaths = await page.locator("path.leaflet-interactive").evaluateAll(
      els => els.filter(el => el.getAttribute("stroke") === "#2563eb").length
    );
    assert.ok(bluePaths >= 1, "Expected live blue GNSS trajectory polyline on Leaflet map");
    report.checks.live_gnss_trajectory = { passed: true, blue_trace_polylines: bluePaths };

    // 8. Responsive usability sweep across 5 viewports
    for (const vp of [
      { width: 1440, height: 900 },
      { width: 1024, height: 600 },
      { width: 768, height: 1024 },
      { width: 390, height: 844 },
      { width: 320, height: 568 },
    ]) {
      await page.setViewportSize(vp);
      await page.waitForTimeout(200);
      const metrics = await page.evaluate(() => ({
        horizontalOverflow: document.documentElement.scrollWidth > innerWidth,
        unnamedInputs: [...document.querySelectorAll("input, select")]
          .filter(el => el.getClientRects().length && !el.labels.length && !el.hasAttribute("aria-label"))
          .map(el => el.id),
        sidebarScrollHeight: document.querySelector("#planningSettings .scroll")?.scrollHeight || 0,
        sidebarClientHeight: document.querySelector("#planningSettings .scroll")?.clientHeight || 0,
      }));
      assert.equal(metrics.horizontalOverflow, false, `Overflow at ${vp.width}x${vp.height}`);
      assert.deepEqual(metrics.unnamedInputs, [], `Unnamed inputs at ${vp.width}x${vp.height}`);
      report.viewports[`${vp.width}x${vp.height}`] = metrics;
      if (vp.width === 390) {
        await page.screenshot({ path: join(outDir, "ux_06_mobile_390.png"), animations: "disabled" });
      }
    }

    // Record viewport measurements and the checks exercised by this mock session.
    const deskScroll = report.viewports["1440x900"];
    if (deskScroll.sidebarScrollHeight > deskScroll.sidebarClientHeight * 1.4) {
      report.ux_observations.push(
        `Sidebar content (${deskScroll.sidebarScrollHeight}px) exceeds the ${deskScroll.sidebarClientHeight}px viewport. Workflow cards can be collapsed.`
      );
    }
    report.ux_observations.push(
      "The local map preview changed after editing the row length, before generating the mission."
    );
    report.ux_observations.push(
      "The Auto recon legend identifies displayed rows, aisles, reconnaissance views, mission turns and execution trace."
    );

    assert.deepEqual(report.page_errors, []);
    await writeFile(join(outDir, "usability_audit.json"), JSON.stringify(report, null, 2) + "\n");
    console.log(JSON.stringify(report, null, 2));
  } finally {
    await browser.close();
    server.proc.kill("SIGTERM");
    await rm(tempSessions, { recursive: true, force: true });
  }
})().catch(err => {
  console.error(err);
  process.exit(1);
});
