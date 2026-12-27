// Run against a local Phase 2 server with the ROBUST artifacts and raw bag root configured.
const assert = require("node:assert/strict");
const { mkdir, readFile, writeFile } = require("node:fs/promises");
const { join } = require("node:path");
const { test } = require("node:test");
const { chromium } = require("playwright");

const url = process.env.STUDIO_URL || "http://127.0.0.1:8786/web/index.html?terrain=off";
const evidence = process.env.SCREENSHOT_DIR;
const roundtrip = "geozigzag_roundtrip_20261210_125159";

async function screenshot(page, name) {
  if (!evidence) return;
  await mkdir(evidence, { recursive: true });
  await page.screenshot({path:join(evidence, name + ".png"), animations:"disabled"});
}

async function startBrowser() {
  const browser = await chromium.launch({executablePath:process.env.CHROME_PATH});
  const page = await browser.newPage({viewport:{width:1440,height:950}, ignoreHTTPSErrors:true, reducedMotion:"reduce"});
  return {browser, page};
}

async function selectRun(page, id) {
  const select = page.locator("#surveyRunSelect");
  await select.locator("option").filter({hasText:id}).waitFor({state:"attached"});
  if (await select.inputValue() !== id) await select.selectOption(id);
  await page.waitForFunction(value => window.GeoZigZagSurvey.getState().currentRunId === value, id);
}

test("raw Roundtrip 1 completes through the real web app, then reviews and exports", {timeout: 420000}, async () => {
  const {browser,page} = await startBrowser();
  const errors = [];
  page.on("pageerror", error => errors.push(error.message));
  try {
    await page.goto(url, {waitUntil:"domcontentloaded"});
    await page.locator("#coverageTab").click();
    await page.locator("#surveyTab").click();
    const bag = page.locator("#phase2RecordingSelect option").filter({hasText:roundtrip});
    await bag.waitFor({state:"attached"});
    await page.locator("#phase2RecordingSelect").selectOption(await bag.getAttribute("value"));
    await page.locator("#phase2ValidateRecordingBtn").click();
    await page.locator("#phase2ValidateStatus").getByText(/Recording is valid/i).waitFor({timeout:60000});
    const response = page.waitForResponse(r => r.url().endsWith("/api/phase2/jobs") && r.request().method()==="POST");
    await page.locator("#phase2ProcessBtn").click();
    const started = await (await response).json();
    assert.ok(started.job_id, JSON.stringify(started));
    const status = page.locator("#phase2JobStatus");
    await page.locator("#phase2JobStatus[data-state='RUNNING'],#phase2JobStatus[data-state='VALIDATING']").waitFor({timeout:20000});
    await screenshot(page,"01-roundtrip-processing");
    await page.reload({waitUntil:"domcontentloaded"});
    await page.locator("#coverageTab").click();
    await page.locator("#surveyTab").click();
    await page.waitForFunction(() => ["COMPLETED","FAILED","UNAVAILABLE"].includes(document.querySelector("#phase2JobStatus").dataset.state), null, {timeout:360000});
    assert.equal(await status.getAttribute("data-state"),"COMPLETED",await status.textContent());
    const job = await (await page.request.get(new URL("/api/phase2/jobs/" + started.job_id,url).href)).json();
    assert.equal(job.run_status,"PLAN_READY_EXECUTION_DISABLED");
    await page.waitForFunction(id => window.GeoZigZagSurvey.getState().currentRunId === id, job.run_id);
    assert.equal(await page.locator("#surveyStatWaypoints").textContent(),"71");
    assert.equal(await page.locator("#generateBtn").isDisabled(),true);
    assert.equal(await page.locator("#surveyDownloadMission").getAttribute("aria-disabled"),"true");
    assert.equal(await page.locator(".survey-map-wall").count(),3);
    await page.locator("[data-survey-confirmation='row_endpoints']").scrollIntoViewIfNeeded();
    await screenshot(page,"02-roundtrip-review");

    await page.locator("[data-survey-confirmation='row_endpoints']").check();
    await page.locator("#parameterInput-headland_m").fill("0.55");
    assert.equal(await page.locator("#generateBtn").isDisabled(),true);
    await page.locator("#parameterConfirmed-headland_m").check();
    await page.locator("#generateBtn").click();
    await page.locator("#runState.ok").waitFor();
    assert.equal(await page.locator(".survey-map-lane").count(),2);
    assert.ok(await page.locator(".survey-map-headland").count());
    assert.ok(await page.locator(".survey-map-observed-extent").count());
    const pendingDownload = page.waitForEvent("download");
    await page.locator("#surveyDownloadMission").click();
    const mission = JSON.parse(await readFile(await (await pendingDownload).path(),"utf8"));
    assert.equal(mission.gnss_used,true);
    assert.equal(mission.frame_id,"local_enu");
    assert.equal(mission.execution_authorized,false);
    assert.equal(mission.requires_operator_confirmation,false);
    assert.ok(mission.waypoints_wgs84.length);
    assert.equal(mission.parameter_review.parameters.headland_m.value,0.55);
    assert.equal(mission.parameter_review.parameters.headland_m.original_final_provenance,"configured");
    assert.equal(mission.parameter_review.parameters.headland_m.automatic_estimate,null);
    assert.ok(mission.parameter_review.confirmed_items.includes("row_endpoints"));

    const pendingCsv = page.waitForEvent("download");
    await page.locator("#surveyDownloadCsv").click();
    const csv = await readFile(await (await pendingCsv).path(),"utf8");
    assert.match(csv,/^sequence,latitude,longitude,/);
    assert.match(csv,/WGS84,deg,rad,/);
    await screenshot(page,"03-roundtrip-geographic-plan");
    if (evidence) await writeFile(join(evidence,"real-run-summary.json"),JSON.stringify({
      job_id:job.job_id, run_id:job.run_id, run_status:job.run_status, original_waypoints:71,
      reviewed_headland_m:0.55, reviewed_geographic_waypoints:mission.waypoints_wgs84.length, execution_authorized:false,
    },null,2)+"\n");
    assert.deepEqual(errors,[]);
  } finally { await browser.close(); }
});

test("ROBUST reference runs preserve status, source, geometry and frame", async () => {
  const cases = [
    ["straight_20261210_125000", "gnss_auto", "PLAN_READY_EXECUTION_DISABLED", "zed_odom", 41],
    ["roundtrip_20261210_125159", "gnss_auto", "PLAN_READY_EXECUTION_DISABLED", "primary_odom", 71],
    ["roundtrip_20261210_125243", "gnss_auto", "PLAN_READY_EXECUTION_DISABLED", "zed_odom", 53],
    ["roundtrip_20261210_125159", "local_only", "PLAN_READY_EXECUTION_DISABLED", null, 69],
    ["static_20261210_124935", "gnss_auto", "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY", null, 0],
    ["full_20261210_125506", "gnss_auto", "ABSTAINED_INSUFFICIENT_FIELD_GEOMETRY", "zed_odom", 0],
    ["full_20261210_125527", "gnss_auto", "ABSTAINED_INSUFFICIENT_LOCALIZATION_CONFIDENCE", null, 0],
  ];
  const {browser,page} = await startBrowser();
  try {
    await page.goto(url,{waitUntil:"domcontentloaded"});
    await page.locator("#coverageTab").click();
    await page.locator("#surveyTab").click();
    await page.locator(".previous-runs:has(#surveyRunSelect) > summary").click();
    const runs = await (await page.request.get(new URL("/api/phase2/runs",url).href)).json();
    for (const [bag,mode,status,source,waypoints] of cases) {
      const match = runs.runs.find(run => run.run_id.endsWith(`geozigzag_${bag}__${mode}`));
      assert.ok(match,bag);
      await selectRun(page,match.run_id);
      const summary = await page.evaluate(() => {
        const { runData, missionCandidate } = window.GeoZigZagSurvey.getState();
        return [runData.manifest.status, runData.selected_odom_source ?? null, missionCandidate?.waypoint_count || 0,
          document.querySelector("#metricWorkspace").classList.contains("hidden")];
      });
      assert.deepEqual(summary.slice(0,3),[status,source,waypoints],bag);
      if (mode === "local_only") {
        assert.equal(summary[3],false);
        assert.equal(await page.locator(".survey-map-wall").count(),0);
        await screenshot(page,"04-local-metric-fallback");
      } else if (waypoints) {
        assert.equal(summary[3],true);
        assert.equal(await page.locator("#surveyStatWalls").textContent(),"3");
        assert.equal(await page.locator("#surveyStatLanes").textContent(),"2");
        assert.equal(await page.locator(".survey-map-wall").count(),3);
      } else {
        assert.equal(await page.locator("#generateBtn").isDisabled(),true);
      }
    }
    await screenshot(page,"05-localization-abstention");
  } finally { await browser.close(); }
});

test("standalone geometry review exports a local plan through the actual backend", async () => {
  const {browser,page} = await startBrowser();
  try {
    await page.goto(url,{waitUntil:"domcontentloaded"});
    await page.locator("#coverageTab").click();
    await page.locator("#surveyTab").click();
    const runs = await (await page.request.get(new URL("/api/phase2/runs",url).href)).json();
    const run = runs.runs.find(item => item.run_id.endsWith(roundtrip + "__local_only"));
    assert.ok(run);
    const detail = await (await page.request.get(new URL("/api/phase2/runs/" + run.run_id,url).href)).json();
    await page.locator(".survey-advanced summary").first().click();
    await page.locator("#surveyFileInput").setInputFiles({
      name:"field_geometry.json",mimeType:"application/json",
      buffer:Buffer.from(JSON.stringify(detail.geometry_model)),
    });
    await page.locator("#surveyConfirmLocalFile").check();
    await page.locator("#generateBtn").click();
    await page.locator("#runState.ok").waitFor();
    const pendingDownload = page.waitForEvent("download");
    await page.locator("#surveyDownloadMission").click();
    const mission = JSON.parse(await readFile(await (await pendingDownload).path(),"utf8"));
    assert.equal(mission.frame_id,"odom");
    assert.equal(mission.gnss_used,false);
    assert.equal(mission.requires_operator_confirmation,false);
    assert.equal(mission.execution_authorized,false);
    assert.equal(mission.endpoints_all_observed,false);
    assert.equal(mission.local_geometry_review.confirmed_by_operator,true);
  } finally { await browser.close(); }
});
