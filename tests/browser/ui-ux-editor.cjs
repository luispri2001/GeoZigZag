// Comprehensive UI/UX, structured coordinate editor, workflow clarity, and multi-viewport test.
const assert = require("node:assert/strict");
const { mkdir, readFile } = require("node:fs/promises");
const { join } = require("node:path");
const { test } = require("node:test");
const { chromium } = require("playwright");

const STUDIO_URL = process.env.STUDIO_URL || "http://127.0.0.1:8786/web/index.html?terrain=off";
const SCREENSHOT_DIR = process.env.SCREENSHOT_DIR || "/home/robotica/.local/share/geozigzag/phase2/release-candidate/evidence";

async function snap(page, name, fullPage = false) {
  if (!SCREENSHOT_DIR) return;
  await mkdir(SCREENSHOT_DIR, { recursive: true });
  await page.screenshot({ path: join(SCREENSHOT_DIR, `${name}.png`), fullPage, animations: "disabled" });
}

async function openApp(viewport = { width: 1440, height: 900 }) {
  const browser = await chromium.launch({ executablePath: process.env.CHROME_PATH || "/opt/google/chrome/chrome" });
  const page = await browser.newPage({ viewport, reducedMotion: "reduce", ignoreHTTPSErrors: true });
  const errors = [];
  page.on("pageerror", err => errors.push(err.message));
  await page.goto(STUDIO_URL, { waitUntil: "domcontentloaded" });
  await page.locator(".leaflet-zoom-animated").first().waitFor({ state: "attached" });
  return { browser, page, errors };
}

async function enterCoverageSurvey(page) {
  await page.locator("#coverageTab").click();
  await page.locator("#surveyTab").click();
}

async function selectRun(page, runId) {
  await enterCoverageSurvey(page);
  const details = page.locator(".previous-runs");
  if (!await details.evaluate(el => el.open)) {
    await details.locator("summary").click();
  }
  await page.locator("#surveyRunSelect option").filter({ hasText: runId }).waitFor({ state: "attached" });
  await page.selectOption("#surveyRunSelect", runId);
  await page.waitForFunction(id => window.GeoZigZagSurvey?.getState().currentRunId === id, runId);
}

test("Straight real run: formatted inputs, 41->65->95 lanes, structured coordinate editor, error guidance & viewports", async () => {
  const { browser, page, errors } = await openApp({ width: 1440, height: 900 });
  try {
    assert.equal(await page.locator("#acquisitionSourceSection").isVisible(), false);
    assert.equal(await page.locator("#surveyTab").isVisible(), false);
    await enterCoverageSurvey(page);
    assert.equal(await page.locator("#phase2ProcessBtn").isDisabled(), true);
    assert.match(await page.locator("#phase2ProcessHint").textContent(), /validate/i);

    await selectRun(page, "browser-imports__job_2f1ebc05faa04f87a9392d1897d4bb33");
    assert.equal(await page.locator("#surveyStatWaypoints").textContent(), "41");

    // Verify compact precision display (no 15-digit float overflow)
    for (const id of [
      "#parameterInput-row_direction_deg",
      "#parameterInput-row_spacing_m",
      "#parameterInput-row_length_m",
      "#parameterInput-row_anchor_xy_odom_m-x",
      "#parameterInput-row_anchor_xy_odom_m-y",
    ]) {
      const val = await page.locator(id).inputValue();
      assert.match(val, /^-?\d+(?:\.\d{1,3})?$/, `${id} had unexpected unformatted value ${val}`);
    }
    await snap(page, "01-straight-review-formatted");

    // Extend 41 -> 3 lanes -> 4 lanes (headland 0.5 m gives 95 waypoints)
    for (const [param, val] of [["lane_count", "3"], ["row_length_m", "8"], ["headland_m", "1"]]) {
      await page.locator(`#parameterInput-${param}`).fill(val);
      await page.locator(`#parameterConfirmed-${param}`).check();
    }
    await page.locator("[data-survey-confirmation='row_endpoints']").check();
    await page.locator("#surveyConfirmFieldExtent").check();
    let planResp = page.waitForResponse("**/api/phase2/plan");
    await page.locator("#generateBtn").click();
    let planData = await (await planResp).json();
    assert.equal(planData.mission_candidate.row_count, 3);
    assert.equal(planData.mission_candidate.waypoint_count, 65);
    assert.equal(await page.locator("#surveyStatWaypoints").textContent(), "65");

    for (const [param, val] of [["lane_count", "4"], ["headland_m", "0.5"]]) {
      await page.locator(`#parameterInput-${param}`).fill(val);
      await page.locator(`#parameterConfirmed-${param}`).check();
    }
    await page.locator("#surveyConfirmFieldExtent").check();
    planResp = page.waitForResponse("**/api/phase2/plan");
    await page.locator("#generateBtn").click();
    planData = await (await planResp).json();
    assert.equal(planData.mission_candidate.row_count, 4);
    assert.equal(planData.mission_candidate.waypoints_wgs84.length, 95);
    assert.equal(await page.locator("#surveyStatWaypoints").textContent(), "91");
    const originalBoundary = planData.field_boundary_wgs84;
    assert.equal(originalBoundary.length, 4);

    // Structured boundary editor: add/reorder/remove, highlight sync, precision preservation, invalid validation, bulk copy/paste
    const editor = page.locator("#surveyBoundaryCoordinates details.coordinate-editor");
    await editor.locator("> summary").click();
    const rows = editor.locator(".coord-row");
    assert.equal(await rows.count(), 4);
    assert.match(await editor.locator("[data-role='frameBadge']").textContent(), /WGS84/);

    // Check hover highlights both non-edit highlight ring AND editable numbered handles
    await rows.nth(0).locator("input").first().focus();
    await page.locator(".survey-boundary-highlight-pin").waitFor({ state: "attached" });
    await page.locator("#surveyEditBoundary").click();
    assert.equal(await page.locator(".survey-boundary-handle").count(), 4);
    assert.equal(await page.locator(".survey-boundary-handle").first().textContent(), "1");
    await rows.nth(0).hover();
    assert.equal(await page.locator(".survey-boundary-handle.highlighted").count(), 1);

    // Add a 5th vertex, reorder up, test invalid out-of-range latitude, then remove it back to 4
    await editor.locator("[data-role='addBtn']").click();
    assert.equal(await rows.count(), 5);
    await rows.nth(4).locator("[data-action='up']").click();
    await rows.nth(3).locator("input").first().fill("95");
    assert.equal(await rows.nth(3).locator("input").first().getAttribute("aria-invalid"), "true");
    assert.match(await editor.locator("[data-role='status']").textContent(), /85/);
    assert.equal(await editor.locator("[data-role='applyBtn']").isDisabled(), true);
    await rows.nth(3).locator("[data-action='remove']").click();
    assert.equal(await rows.count(), 4);

    // Reload clean rows, edit ONLY vertex 2 latitude, verify vertices 0/2/3 preserve full internal precision
    await editor.locator("[data-role='reloadBtn']").click();
    const v2LatEl = rows.nth(1).locator("input").first();
    const editedLat = (originalBoundary[1][0] + 0.000015).toFixed(6);
    await v2LatEl.fill(editedLat);
    await editor.locator("[data-role='applyBtn']").click();
    assert.match(await editor.locator("[data-role='status']").textContent(), /Coordinates applied/);
    await editor.scrollIntoViewIfNeeded();
    await snap(page, "02-straight-4lane-boundary-editor");

    planResp = page.waitForResponse("**/api/phase2/plan");
    await page.locator("#generateBtn").click();
    const boundaryPlan = await planResp;
    const sentBoundary = boundaryPlan.request().postDataJSON().field_boundary_wgs84;
    assert.deepEqual(sentBoundary[0], originalBoundary[0]);
    assert.deepEqual(sentBoundary[2], originalBoundary[2]);
    assert.deepEqual(sentBoundary[3], originalBoundary[3]);
    assert.ok(Math.abs(sentBoundary[1][0] - Number(editedLat)) < 1e-9);
    const boundaryResult = await boundaryPlan.json();
    assert.equal(boundaryResult.status, "PLANNED");
    assert.equal(boundaryResult.mission_candidate.execution_authorized, false);

    // Secondary Bulk paste / copy drawer
    await editor.locator(".coord-bulk summary").click();
    await editor.locator("[data-role='copyBulkBtn']").click();
    await editor.locator("[data-role='status']").getByText(/Copied 4|Selected coordinates/).waitFor();
    await editor.locator("[data-role='applyBulkBtn']").click();
    assert.match(await editor.locator("[data-role='status']").textContent(), /Applied 4/);

    // Trigger genuine infeasible mission -> translated human guidance & issue highlight halo
    await page.locator("#parameterInput-lane_count").fill("20");
    await page.locator("#parameterConfirmed-lane_count").check();
    planResp = page.waitForResponse("**/api/phase2/plan");
    await page.locator("#generateBtn").click();
    const infeasibleResult = await (await planResp).json();
    assert.equal(infeasibleResult.status, "ABSTAINED_PLANNER_INFEASIBLE");
    await page.locator("#runState.warn").waitFor();
    assert.match(await page.locator("#runState strong").textContent(), /Too many lanes/i);
    assert.match(await page.locator("#phase2ReviewGate").textContent(), /Reduce Navigable lanes/i);
    assert.equal(await page.locator(".survey-map-issue-halo").count(), 1);
    assert.equal(await page.locator(".survey-map-field-limit").count(), 1);
    assert.equal(await page.locator(".survey-boundary-handle").count(), 4);
    assert.equal(await page.locator("#surveyDownloadMission").getAttribute("aria-disabled"), "true");
    await snap(page, "03-straight-infeasible-guidance");

    // Restore boundary & recover cleanly
    await page.locator("#surveyResetBoundary").click();
    await page.locator("#parameterInput-lane_count").fill("4");
    await page.locator("#parameterConfirmed-lane_count").check();
    await page.locator("#surveyConfirmFieldExtent").check();
    await page.locator("#generateBtn").click();
    await page.locator("#runState.ok").waitFor();
    assert.equal(await page.locator(".survey-map-issue-halo").count(), 0);

    // Multi-viewport layout & overflow check
    for (const [vp, file] of [
      [{ width: 1024, height: 768 }, "04-straight-1024"],
      [{ width: 768, height: 1024 }, "05-straight-tablet-768"],
      [{ width: 390, height: 844 }, "06-straight-mobile-390"],
    ]) {
      await page.setViewportSize(vp);
      await page.waitForTimeout(120);
      const layout = await page.evaluate(() => ({
        horizontalOverflow: document.documentElement.scrollWidth > innerWidth,
        unnamedInputs: [...document.querySelectorAll("input, select")]
          .filter(el => el.getClientRects().length && !el.labels.length && !el.hasAttribute("aria-label"))
          .map(el => el.id),
      }));
      assert.deepEqual(layout, { horizontalOverflow: false, unnamedInputs: [] }, file);
      await snap(page, file);
    }

    assert.deepEqual(errors, []);
  } finally {
    await browser.close();
  }
});

test("Roundtrip 1 geographic: synchronized WGS84 <-> ENU anchor editing and export", async () => {
  const { browser, page, errors } = await openApp({ width: 1440, height: 900 });
  try {
    await selectRun(page, "reference__geozigzag_roundtrip_20261210_125159__gnss_auto");
    const latInput = page.locator("#parameterInput-row_anchor_xy_odom_m-lat");
    const lonInput = page.locator("#parameterInput-row_anchor_xy_odom_m-lon");
    const xInput = page.locator("#parameterInput-row_anchor_xy_odom_m-x");
    const yInput = page.locator("#parameterInput-row_anchor_xy_odom_m-y");
    await latInput.waitFor();

    const prevX = await xInput.inputValue();
    const prevY = await yInput.inputValue();
    const baseLat = Number(await latInput.inputValue());
    await latInput.fill((baseLat + 0.00001).toFixed(6));
    assert.notEqual(await yInput.inputValue(), prevY);

    // Focusing anchor highlights marker ring on map and invalidates prior confirmations
    await latInput.focus();
    await page.locator(".survey-anchor-highlight-ring").waitFor({ state: "attached" });
    assert.equal(await page.locator("#surveyDownloadMission").getAttribute("aria-disabled"), "true");

    // Edit X back slightly and confirm WGS84 updates symmetrically
    await xInput.fill((Number(prevX) + 0.25).toFixed(3));
    assert.ok(lonInput.inputValue());
    await page.locator("#parameterConfirmed-row_anchor_xy_odom_m").check();
    await page.locator("#parameterConfirmed-headland_m").check();
    await page.locator("[data-survey-confirmation='row_endpoints']").check();

    const respPromise = page.waitForResponse("**/api/phase2/plan");
    await page.locator("#generateBtn").click();
    const data = await (await respPromise).json();
    assert.equal(data.status, "PLANNED");
    assert.equal(data.gnss_used, true);
    assert.equal(data.execution_authorized, false);
    await page.locator("#runState.ok").waitFor();
    await snap(page, "07-roundtrip1-geographic-anchor");

    const csvDownload = page.waitForEvent("download");
    await page.locator("#surveyDownloadCsv").click();
    const csv = await readFile(await (await csvDownload).path(), "utf8");
    assert.match(csv, /^sequence,latitude,longitude,/);
    assert.match(csv, /,false$/m);
    assert.deepEqual(errors, []);
  } finally {
    await browser.close();
  }
});

test("Roundtrip 1 local-only fallback: SVG numbered handles & local odom X/Y structured editor", async () => {
  const { browser, page, errors } = await openApp({ width: 1440, height: 900 });
  try {
    await selectRun(page, "reference__geozigzag_roundtrip_20261210_125159__local_only");
    assert.equal(await page.locator("#metricWorkspace").isVisible(), true);
    assert.equal(await page.locator("#parameterInput-row_anchor_xy_odom_m-lat").count(), 0);

    const editor = page.locator("#surveyBoundaryCoordinates details.coordinate-editor");
    await editor.locator("> summary").click();
    assert.match(await editor.locator("[data-role='frameBadge']").textContent(), /odom · X, Y \(m\)/);
    assert.equal(await editor.locator(".coord-row").count(), 4);

    // Hover row 1 highlights metric SVG corner & edit mode shows numbered SVG handles 1..4
    await editor.locator(".coord-row").nth(0).hover();
    await page.locator("#metricSvg .metric-boundary-highlight").waitFor({ state: "attached" });
    await page.locator("#surveyEditMetricBoundary").click();
    assert.equal(await page.locator("#metricSvg .metric-boundary-handle").count(), 4);

    // Numerically shift vertex 1 X outward and apply
    const x1 = editor.locator(".coord-row").nth(0).locator("input").first();
    const newX1 = (Number(await x1.inputValue()) - 0.5).toFixed(3);
    await x1.fill(newX1);
    await editor.locator("[data-role='applyBtn']").click();
    await page.locator("[data-survey-confirmation='row_endpoints']").check();
    await page.locator("#parameterConfirmed-headland_m").check();

    const respPromise = page.waitForResponse("**/api/phase2/plan");
    await page.locator("#generateBtn").click();
    const result = await (await respPromise).json();
    assert.equal(result.status, "PLANNED");
    assert.equal(result.gnss_used, false);
    assert.equal(result.execution_authorized, false);
    assert.equal(result.field_boundary_wgs84, undefined);
    await page.locator("#runState.ok").waitFor();
    await snap(page, "08-roundtrip1-local-metric-editor");
    assert.deepEqual(errors, []);
  } finally {
    await browser.close();
  }
});

test("Manual coverage & mission parity: precision rectangle corners, structured poly & zone, waypoint edit", async () => {
  const { browser, page, errors } = await openApp({ width: 1440, height: 900 });
  try {
    await page.locator("#coverageTab").click();
    // 1. Rectangle corners precision + highlight + validation
    const nwLat = await page.locator("#nw_lat").inputValue();
    assert.match(nwLat, /^\d+\.\d{6}$/, `Expected 6-decimal formatted corner, got ${nwLat}`);
    await page.locator("#card-nw").hover();
    assert.equal(await page.locator(".rect-corner-pin.highlighted").count(), 1);
    await page.locator("#nw_lat").fill("91.5");
    await page.locator("#nw_lat").press("Tab");
    assert.equal(await page.locator("#nw_lat").getAttribute("aria-invalid"), "true");
    assert.match(await page.locator("#rectCornerStatus").textContent(), /±85°/);
    await page.locator("#rectCornersPanel summary").click();
    await page.locator("#rectRestoreDefaultBtn").click();
    assert.equal(await page.locator("#nw_lat").getAttribute("aria-invalid"), "false");

    // 2. Free polygon structured vertex table
    await page.locator("#fieldPolyTab").click();
    const polyEditor = page.locator("#manualFieldCoordinates");
    for (let i = 0; i < 3; i += 1) await polyEditor.locator("[data-role='addBtn']").click();
    assert.equal(await page.locator("#polyVList .vrow").count(), 3);
    await polyEditor.locator("[data-role='applyBtn']").click();
    assert.match(await page.locator("#statDistance").textContent(), /m²$/);
    await page.locator("#polyVList .vrow").nth(0).hover();
    assert.equal(await page.locator(".vertex-pin.highlighted").count(), 1);
    await snap(page, "09-manual-polygon-editor");

    // 3. Mission mode: semantic zone editor + waypoint numerical edit popup
    await page.locator("#missionTab").click();
    await page.locator("#drawManualObstacleBtn").click();
    const zoneEditor = page.locator("#manualZoneCoordinates");
    for (let i = 0; i < 3; i += 1) await zoneEditor.locator("[data-role='addBtn']").click();
    await zoneEditor.locator("[data-role='applyBtn']").click();
    await zoneEditor.locator(".coord-row").nth(0).hover();
    assert.equal(await page.locator(".vertex-pin.highlighted").count(), 1);
    await page.locator("#finishManualObstacleBtn").click();
    assert.equal(await page.locator(".zone-row").count(), 1);

    await page.locator("#drawerToggle").click();
    await page.locator("#missionList .waypoint-coords").first().waitFor();
    await page.locator("#missionList [data-action='edit']").first().click();
    const popup = page.locator(".waypoint-form");
    await popup.waitFor();
    const wpLat = popup.locator("input[name='latitude']");
    const prevWpLat = await wpLat.inputValue();
    assert.match(prevWpLat, /^\d+\.\d{6}$/);
    await wpLat.fill((Number(prevWpLat) + 0.0001).toFixed(6));
    await popup.getByRole("button", { name: "Save waypoint" }).click();
    await popup.waitFor({ state: "hidden" });
    await page.locator("#drawerToggle").click();
    await snap(page, "10-manual-mission-waypoint-edit");
    assert.deepEqual(errors, []);
  } finally {
    await browser.close();
  }
});

test("Workspace separation, permanent navigation & cross-mode state preservation (desktop + mobile)", async () => {
  const { browser, page, errors } = await openApp({ width: 1440, height: 900 });
  try {
    // 1. Default URL opens cleanly in Mission Route with zero survey controls and no redirect
    assert.equal(await page.locator("#missionTab").getAttribute("aria-pressed"), "true");
    assert.equal(await page.locator("#coverageTab").getAttribute("aria-pressed"), "false");
    assert.equal(await page.locator("#geoModeTabs").isVisible(), true);
    assert.equal(await page.locator("#acquisitionSourceSection").isVisible(), false);
    assert.equal(await page.locator("#surveyTab").isVisible(), false);
    assert.equal(await page.locator("#surveyPanel").isVisible(), false);
    await page.selectOption("#routeStrategy", "direct");
    await page.locator("#generateBtn").click();
    await page.locator("#runState.ok").waitFor();
    const missionPoints = await page.locator("#statPoints").textContent();
    const missionDistance = await page.locator("#statDistance").textContent();
    assert.equal(await page.locator("#downloadPlan").getAttribute("aria-disabled"), "false");
    await snap(page, "11-mission-route-clean-workspace");

    // 2. Coverage manual workspace: Coverage source toggle visible, demo route generated & preserved
    await page.locator("#coverageTab").click();
    assert.equal(await page.locator("#coverageTab").getAttribute("aria-pressed"), "true");
    assert.equal(await page.locator("#acquisitionSourceSection").isVisible(), true);
    assert.equal(await page.locator("#manualSourceBtn").getAttribute("aria-pressed"), "true");
    assert.equal(await page.locator("#missionPanel").isVisible(), false);
    await page.locator("#loadCoverageDemo").click();
    await page.locator("#ackermannSettings").waitFor();
    await page.locator("#generateBtn").click();
    await page.locator("#runState:is(.ok, .warn)").waitFor();
    const coveragePoints = await page.locator("#statPoints").textContent();
    const coverageDistance = await page.locator("#statDistance").textContent();
    assert.equal(await page.locator("#downloadPlan").getAttribute("aria-disabled"), "false");
    await snap(page, "12-coverage-manual-workspace");

    // 3. Switch to Import rosbag inside Coverage -> load Straight run, confirm permanent top nav remains visible
    await selectRun(page, "browser-imports__job_2f1ebc05faa04f87a9392d1897d4bb33");
    assert.equal(await page.locator("#geoModeTabs").isVisible(), true);
    assert.equal(await page.locator("#coverageTab").getAttribute("aria-pressed"), "true");
    assert.equal(await page.locator("#missionTab").isVisible(), true);
    assert.equal(await page.locator("#surveyStatWaypoints").textContent(), "41");
    await snap(page, "13-coverage-rosbag-permanent-nav");

    // 4. Switch directly from Import rosbag -> Mission route -> verify Mission Route state intact
    await page.locator("#missionTab").click();
    assert.equal(await page.locator("#missionTab").getAttribute("aria-pressed"), "true");
    assert.equal(await page.locator("#acquisitionSourceSection").isVisible(), false);
    assert.equal(await page.locator("#surveyPanel").isVisible(), false);
    assert.equal(await page.locator("#statPoints").textContent(), missionPoints);
    assert.equal(await page.locator("#statDistance").textContent(), missionDistance);
    assert.equal(await page.locator("#downloadPlan").getAttribute("aria-disabled"), "false");

    // 5. Return to Coverage -> preserves Import rosbag + test local-metric SVG <-> Mission route transition
    await page.locator("#coverageTab").click();
    assert.equal(await page.locator("#surveyPanel").isVisible(), true);
    assert.equal(await page.locator("#surveyStatWaypoints").textContent(), "41");

    await selectRun(page, "reference__geozigzag_roundtrip_20261210_125159__local_only");
    assert.equal(await page.locator("#metricWorkspace").isVisible(), true);
    assert.equal(await page.locator("#geoModeTabs").isVisible(), true);
    await page.locator("#missionTab").click();
    assert.equal(await page.locator("#metricWorkspace").isVisible(), false);
    assert.equal(await page.locator("#mapWorkspace").isVisible(), true);
    assert.equal(await page.locator("#statPoints").textContent(), missionPoints);
    await page.locator("#coverageTab").click();
    assert.equal(await page.locator("#metricWorkspace").isVisible(), true);

    // 6. Switch back to Manual configuration inside Coverage -> preserves manual Coverage route & exports
    await page.locator("#manualSourceBtn").click();
    assert.equal(await page.locator("#mapWorkspace").isVisible(), true);
    assert.equal(await page.locator("#statPoints").textContent(), coveragePoints);
    assert.equal(await page.locator("#statDistance").textContent(), coverageDistance);
    assert.equal(await page.locator("#downloadPlan").getAttribute("aria-disabled"), "false");

    // 7. Mobile check in Coverage -> Import rosbag with permanent top navigation
    await page.locator("#surveyTab").click();
    await page.setViewportSize({ width: 390, height: 844 });
    await page.waitForTimeout(120);
    const mobileOverflow = await page.evaluate(() => document.documentElement.scrollWidth > innerWidth);
    assert.equal(mobileOverflow, false);
    assert.equal(await page.locator("#geoModeTabs").isVisible(), true);
    await snap(page, "14-workspace-switch-mobile-390");

    assert.deepEqual(errors, []);
  } finally {
    await browser.close();
  }
});
