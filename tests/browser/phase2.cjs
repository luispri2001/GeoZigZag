// Run with Node.js, Playwright, and a local GeoZigZag web server.
// Set STUDIO_URL, CHROME_PATH or SCREENSHOT_DIR to override the defaults.
const assert = require("node:assert/strict");
const { mkdir, readFile } = require("node:fs/promises");
const { join } = require("node:path");
const { test } = require("node:test");
const { chromium } = require("playwright");

const studioUrl = process.env.STUDIO_URL || "http://127.0.0.1:8000/";
const screenshotDir = process.env.SCREENSHOT_DIR;
const runId = "P2-BROWSER__run_accepted";
const mandatory = {
  row_direction_deg: { value: 34.8, units: "deg" },
  row_spacing_m: { value: 1.02, units: "m" },
  lane_count: { value: 1, units: "count" },
  row_length_m: { value: 8, units: "m" },
  row_anchor_xy_odom_m: { value: [2, 3], units: "m" },
  headland_m: { value: 0.5, units: "m" },
};

const parameterSummary = {
  parameters: Object.fromEntries(Object.entries(mandatory).map(([name, entry]) => [name, {
    mandatory: true,
    units: entry.units,
    coordinate_frame: "odom",
    automatic_estimate: entry.value,
    automatic_provenance: name === "row_direction_deg" || name === "row_spacing_m" ? "detected" : "inferred",
    automatic_uncertainty: 0.1,
    automatic_source: "browser fixture",
    final_value: entry.value,
    final_provenance: name === "headland_m" ? "configured" : (name === "row_direction_deg" || name === "row_spacing_m" ? "detected" : "inferred"),
    validation_status: "passed_automatic_acceptance",
  }]))
};

const runDetail = {
  run_id: runId,
  gnss_used: false,
  execution_authorized: false,
  manifest: { status: "PLAN_READY_EXECUTION_DISABLED" },
  configuration: { planner: { clearance_m: 0.3, headland_m: 0.5, point_spacing_m: 0.5 } },
  geometry_model: {
    coordinate_frame: "odom",
    row_direction_deg: 34.8,
    row_spacing_m: 1.02,
    lane_count: 1,
    row_anchor_xy_odom_m: [2, 3],
    common_longitudinal_extent_m: [0, 8],
    wall_count: 2,
    walls: [
      { wall_index: 0, offset_m: 0, endpoints_xy_odom_m: [[0, 0], [8, 0]], endpoint_status: ["observed", "inferred"], endpoint_uncertainty_1sigma_m: [0.02, 0.1] },
      { wall_index: 1, offset_m: 1, endpoints_xy_odom_m: [[0, 1], [8, 1]], endpoint_status: ["observed", "observed"], endpoint_uncertainty_1sigma_m: [0.02, 0.03] },
    ],
  },
  mission_candidate: null,
  experimental_mission_candidate: null,
  parameter_summary: parameterSummary,
  parameters_by_status: { detected: {}, inferred: {}, configured: {} },
  observation_points_xy: [],
  trajectory_xy: [],
  available_assets: {},
};

const abstainedRunId = "P2-BROWSER__run_abstained";
const abstainedRun = {
  ...runDetail,
  run_id: abstainedRunId,
  manifest: { status: "ABSTAINED_SPACING_INCONSISTENT" },
  geometry_model: null,
  abstention_report: {
    status: "ABSTAINED_SPACING_INCONSISTENT",
    partial_estimates: { wall_candidates: runDetail.geometry_model.walls },
  },
  parameter_summary: {
    parameters: {
      ...parameterSummary.parameters,
      row_spacing_m: { final_value: null, final_provenance: "missing" },
    },
  },
  experimental_mission_candidate: { assumed_parameters: [{ parameter: "row_spacing_m", assumed_value: 1.02, units: "m" }] },
};

async function setup(page, onPlan = () => {}) {
  let activeJob = null;
  await page.route("**/api/phase2/recordings", route => route.fulfill({ json: {
    recordings: [{
      recording_id: "r_1234567890abcdef12345678",
      name: "wildboar2_field_01",
      size_bytes: 987654321,
      duration_s: 116.2,
      message_count: 12560,
      storage_id: "sqlite3",
      topics: ["/zed/zed_node/rgb/image_rect_color", "/zed/zed_node/depth/depth_registered", "/tf", "/odom"],
      sensors: ["camera", "depth", "odometry", "tf"],
      metadata_state: "available",
    }, {
      recording_id: "r_abcdef1234567890abcdef12",
      name: "incomplete_recording",
      size_bytes: 4096,
      duration_s: 4,
      message_count: null,
      storage_id: "sqlite3",
      topics: [],
      sensors: [],
      metadata_state: "invalid",
    }], count: 2,
  }}));
  await page.route("**/api/phase2/recordings/validate", async route => {
    const body = route.request().postDataJSON();
    if (body.recording_id === "r_abcdef1234567890abcdef12") {
      await route.fulfill({ json: { recording_id: body.recording_id, valid: false, metadata_state: "invalid", errors: ["metadata.yaml is invalid or incomplete."] } });
    } else {
      await route.fulfill({ json: {
        recording_id: body.recording_id,
        valid: true,
        metadata_state: "available",
        storage_id: "sqlite3",
        expected_message_count: 12560,
        actual_message_count: 12560,
        database_checks: [{ name: "wildboar2_field_01_0.db3", valid: true, integrity: "ok" }],
        errors: [],
      }});
    }
  });
  await page.route("**/api/phase2/runs", route => route.fulfill({ json: { runs: [{
    run_id: runId,
    task_id: "P2-BROWSER",
    status: "PLAN_READY_EXECUTION_DISABLED",
    has_geometry: true,
    has_mission: false,
    has_experimental_mission: false,
    has_parameter_summary: true,
  }, {
    run_id: abstainedRunId,
    status: "ABSTAINED_SPACING_INCONSISTENT",
    has_geometry: false,
    has_experimental_mission: true,
  }], count: 2 }}));
  await page.route(`**/api/phase2/runs/${runId}`, route => route.fulfill({ json: runDetail }));
  await page.route(`**/api/phase2/runs/${abstainedRunId}`, route => route.fulfill({ json: abstainedRun }));
  await page.route("**/api/phase2/jobs", async route => {
    if (route.request().method() === "POST") {
      activeJob = {
        job_id: "job_0123456789abcdef0123456789abcdef",
        recording_id: "r_1234567890abcdef12345678",
        status: "RUNNING",
        stage: "reconstruction",
        elapsed_seconds: 4.2,
        cancel_requested: false,
        log_tail: ["Frame reconstruction started."],
      };
      await route.fulfill({ status: 202, json: activeJob });
    } else await route.fulfill({ json: { jobs: activeJob ? [activeJob] : [], count: activeJob ? 1 : 0 } });
  });
  await page.route("**/api/phase2/jobs/job_0123456789abcdef0123456789abcdef", route => route.fulfill({ json: activeJob || {} }));
  await page.route("**/api/phase2/jobs/job_0123456789abcdef0123456789abcdef/cancel", route => {
    activeJob = { ...activeJob, status: "CANCELLED", stage: "cancelled", cancel_requested: true };
    return route.fulfill({ status: 202, json: activeJob });
  });
  await page.route("**/api/phase2/plan", async route => {
    await onPlan(route.request().postDataJSON());
    return route.fulfill({ json: {
      gnss_used: false,
      physical_robot_accessed: false,
      execution_authorized: false,
      status: "PLANNED",
      reason: "Local odometry mission passed clearance checks.",
      geometry_model: runDetail.geometry_model,
      mission_candidate: {
        frame_id: "odom",
        units: { position: "m", yaw: "rad" },
        route_length_m: 11.7,
        waypoint_count: 2,
        minimum_wall_clearance_m: 0.51,
        polygon_xy_odom_m: [[0, 0], [8, 0], [8, 1], [0, 1]],
        row_paths_odom_m: [[[0, 0.5], [8, 0.5]]],
        headland_paths_odom_m: [],
        waypoints: [
          { sequence: 0, x_m: 0, y_m: 0.5, yaw_rad: 0, action: "drive", phase: "row" },
          { sequence: 1, x_m: 8, y_m: 0.5, yaw_rad: 0, action: "drive", phase: "row" },
        ],
      },
      parameter_review: { status: "READY" },
    }});
  });
  await page.goto(studioUrl, { waitUntil: "domcontentloaded" });
}

async function screenshot(page, name) {
  if (!screenshotDir) return;
  await mkdir(screenshotDir, { recursive: true });
  await page.screenshot({ path: join(screenshotDir, name + ".png"), fullPage: true, animations: "disabled" });
}

async function openCoverageSurvey(page) {
  await page.locator("#coverageTab").click();
  await page.locator("#surveyTab").click();
}

test("Phase 2 imports, validates, reviews, plans and exports a local-metric mission", async () => {
  const browser = await chromium.launch({ executablePath: process.env.CHROME_PATH });
  try {
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 }, reducedMotion: "reduce" });
    const errors = [];
    page.on("pageerror", error => errors.push(error.message));
    await setup(page);
    assert.equal(await page.locator("#acquisitionSourceSection").isVisible(), false);
    assert.equal(await page.locator("#surveyTab").isVisible(), false);
    await openCoverageSurvey(page);
    await page.locator("#phase2RecordingSelect option").nth(1).waitFor({ state: "attached" });
    await page.selectOption("#phase2RecordingSelect", "r_abcdef1234567890abcdef12");
    await page.locator("#phase2ValidateRecordingBtn").click();
    await page.locator("#phase2ValidateStatus").getByText(/Recording is invalid/i).waitFor();
    assert.equal(await page.locator("#phase2ProcessBtn").isDisabled(), true);
    await page.selectOption("#phase2RecordingSelect", "r_1234567890abcdef12345678");
    assert.match(await page.locator("#phase2RecordingMeta").textContent(), /1 min 56 s/);
    assert.match(await page.locator("#phase2RecordingMeta").textContent(), /depth/);
    await screenshot(page, "phase2-recording-selected-fixture");
    await page.locator("#phase2ValidateRecordingBtn").click();
    await page.locator("#phase2ValidateStatus").getByText(/Recording is valid/i).waitFor();
    assert.equal(await page.locator("#phase2QuickCapture").isDisabled(), true);
    assert.equal(await page.locator("#phase2LiveSurvey").isDisabled(), true);

    await page.locator("#phase2ProcessBtn").click();
    await page.locator("#phase2JobStatus").getByText(/reconstruction/i).waitFor();
    assert.match(await page.locator("#phase2JobStatus").textContent(), /4\.2 s/);
    assert.doesNotMatch(await page.locator("#phase2JobStatus").textContent(), /\b\d+%/);
    assert.equal(await page.locator("#phase2CancelBtn").isVisible(), true);
    await screenshot(page, "phase2-processing-fixture");
    await page.reload({ waitUntil: "domcontentloaded" });
    await openCoverageSurvey(page);
    await page.locator("#phase2JobStatus").getByText(/reconstruction/i).waitFor();
    await page.locator("#phase2CancelBtn").click();
    await page.locator("#phase2JobStatus").getByText(/cancelled/i).waitFor();

    await page.locator(".previous-runs:has(#surveyRunSelect) > summary").click();
    await page.locator("#surveyRunSelect option").nth(1).waitFor({ state: "attached" });
    await page.selectOption("#surveyRunSelect", runId);
    await page.locator("#surveyParamsList .parameter-review-row[data-parameter='row_anchor_xy_odom_m']").waitFor();
    assert.equal(await page.locator("#surveyParamsList .parameter-review-row").count(), 6);
    await screenshot(page, "phase2-parameter-review-fixture");
    await page.locator("#generateBtn").click();
    await page.locator("#runState.ok").waitFor();
    assert.match(await page.locator("#metricSvg").getAttribute("aria-label"), /odom/i);
    assert.equal(await page.locator("#surveyDownloadCsv").getAttribute("aria-disabled"), "false");

    const missionEvent = page.waitForEvent("download");
    await page.locator("#surveyDownloadMission").click();
    const mission = JSON.parse(await readFile(await (await missionEvent).path(), "utf8"));
    assert.equal(mission.frame_id, "odom");
    assert.deepEqual(mission.units, { position: "m", yaw: "rad" });
    assert.equal(mission.gnss_used, false);
    assert.equal(mission.execution_authorized, false);

    const csvEvent = page.waitForEvent("download");
    await page.locator("#surveyDownloadCsv").click();
    const csv = await readFile(await (await csvEvent).path(), "utf8");
    assert.match(csv, /^sequence,x_m,y_m,yaw_rad,action,phase,frame_id,position_units,yaw_units/);
    assert.match(csv, /odom,m,rad/);
    assert.match(csv, /false$/m);
    await screenshot(page, "phase2-generated-mission-export-fixture");
    assert.deepEqual(errors, []);
  } finally {
    await browser.close();
  }
});

test("Phase 2 parameter inputs stay within the viewport on mobile", async () => {
  const browser = await chromium.launch({ executablePath: process.env.CHROME_PATH });
  try {
    const page = await browser.newPage({ viewport: { width: 390, height: 844 }, hasTouch: true });
    await setup(page);
    await openCoverageSurvey(page);
    const metrics = await page.evaluate(() => ({
      overflow: document.documentElement.scrollWidth > innerWidth,
      inputsOutside: [...document.querySelectorAll("#surveyPanel input, #surveyPanel select, #surveyPanel button")]
        .filter(el => el.getClientRects().length && el.getBoundingClientRect().right > innerWidth + 1)
        .map(el => el.id),
    }));
    assert.deepEqual(metrics, { overflow: false, inputsOutside: [] });
  } finally {
    await browser.close();
  }
});

async function withPhase2Page(run) {
  const browser = await chromium.launch({ executablePath: process.env.CHROME_PATH });
  try {
    await run(await browser.newPage({ viewport: { width: 1440, height: 900 } }));
  } finally {
    await browser.close();
  }
}

async function openSavedRun(page, id = runId) {
  await openCoverageSurvey(page);
  await page.locator(".previous-runs:has(#surveyRunSelect) > summary").click();
  await page.selectOption("#surveyRunSelect", id);
  await page.locator("#parameterInput-row_spacing_m").waitFor();
}

test("phase2ParameterEditRetainsEstimateAndMakesMissionPending", async () => {
  await withPhase2Page(async page => {
    await setup(page);
    await openSavedRun(page);
    await page.locator("#generateBtn").click();
    await page.locator("#runState.ok").waitFor();
    await page.locator("#parameterInput-row_spacing_m").fill("1.1");
    const spacing = page.locator("article[data-parameter='row_spacing_m']");
    assert.match(await spacing.textContent(), /Automatic estimate: 1\.02 ± 0\.1 m/);
    assert.match(await spacing.textContent(), /detected/);
    assert.match(await spacing.textContent(), /browser fixture.*passed_automatic_acceptance/);
    assert.match(await page.locator("#runState").textContent(), /Pending changes/);
    for (const id of ["surveyDownloadMission", "surveyDownloadCsv"]) {
      assert.equal(await page.locator("#" + id).getAttribute("aria-disabled"), "true");
      assert.equal(await page.locator("#" + id).getAttribute("href"), null);
    }
    await page.locator("#manualSourceBtn").click();
    await page.locator("#surveyTab").click();
    assert.equal(await page.locator("#parameterInput-row_spacing_m").inputValue(), "1.1");
    assert.equal(await page.locator("#parameterConfirmed-row_spacing_m").isChecked(), false);
    await page.locator("#surveyResetOverridesBtn").click();
    assert.equal(await page.locator("#surveyRunSelect").inputValue(), runId);
    assert.equal(await page.locator("#parameterInput-row_spacing_m").inputValue(), "1.02");
    assert.equal(await page.locator("#parameterConfirmed-row_spacing_m").isChecked(), true);
    assert.equal(await page.locator("#surveyDownloadMission").getAttribute("aria-disabled"), "true");
  });
});

test("segmentAParameterCompletionDoesNotAcceptPartialGeometry", async () => {
  await withPhase2Page(async page => {
    await setup(page);
    await openSavedRun(page, abstainedRunId);
    await page.locator("#parameterInput-row_spacing_m").fill("1.1");
    await page.locator("#parameterConfirmed-row_spacing_m").check();
    assert.match(await page.locator("#phase2ProposalWarning").textContent(), /Experimental proposal/i);
    assert.match(await page.locator("#phase2ReviewGate").textContent(), /accepted wall geometry/);
    assert.equal(await page.locator("#generateBtn").isVisible(), true);
    assert.equal(await page.locator("#generateBtn").isDisabled(), true);
  });
});

test("segmentBReplansAsPlanOnly", async () => {
  await withPhase2Page(async page => {
    let payload;
    await setup(page, body => { payload = body; });
    await openSavedRun(page);
    await page.locator("#parameterInput-row_spacing_m").fill("1.1");
    assert.equal(await page.locator("#generateBtn").isDisabled(), true);
    await page.locator("#parameterConfirmed-row_spacing_m").check();
    const response = page.waitForResponse("**/api/phase2/plan");
    await page.locator("#generateBtn").click();
    assert.equal((await (await response).json()).execution_authorized, false);
    await page.locator("#runState.ok").waitFor();
    assert.deepEqual(Object.keys(payload.parameter_review.parameters).sort(), Object.keys(mandatory).sort());
    assert.deepEqual(payload.parameter_review.parameters.row_spacing_m, { value: 1.1, confirmed: true });
    assert.match(await page.locator("#runState").textContent(), /execution disabled/i);
  });
});

test("futureAcquisitionModesRemainDisabled", async () => {
  await withPhase2Page(async page => {
    await setup(page);
    await openCoverageSurvey(page);
    for (const id of ["phase2QuickCapture", "phase2LiveSurvey"]) {
      assert.equal(await page.locator("#" + id).isVisible(), true);
      assert.equal(await page.locator("#" + id).isDisabled(), true);
    }
  });
});

test("delayedResponseCannotRefreshEditedPhase2Plan", async () => {
  await withPhase2Page(async page => {
    let releaseResponse;
    const pending = new Promise(resolve => { releaseResponse = resolve; });
    await setup(page, () => pending);
    await openSavedRun(page);
    const request = page.waitForRequest("**/api/phase2/plan");
    try {
      await page.locator("#generateBtn").click();
      await request;
      await page.locator("#parameterInput-row_spacing_m").fill("1.1");
    } finally {
      releaseResponse();
    }
    await page.locator("#generateBtn:not(.busy)").waitFor();
    assert.match(await page.locator("#runState").textContent(), /Pending changes/);
    assert.equal(await page.locator("#surveyDownloadMission").getAttribute("href"), null);
    assert.equal(await page.locator("#surveyDownloadCsv").getAttribute("href"), null);
  });
});

test("excluded structures are visible and require acknowledgement in either frame", async () => {
  await withPhase2Page(async page => {
    await setup(page);
    let aligned = true;
    const obstacle = { endpoints_xy_odom_m: [[1, 2], [6, 2]], endpoints_wgs84: [[42.6, -5.57], [42.60005, -5.57]] };
    await page.route(`**/api/phase2/runs/${runId}`, route => route.fulfill({ json: {
      ...runDetail,
      gnss_used: aligned,
      geographic_reference: { valid: aligned, origin_wgs84: [42.6, -5.57] },
      geometry_model: { ...runDetail.geometry_model, coordinate_frame: aligned ? "local_enu" : "odom",
        excluded_obstacle_structures: [obstacle], excluded_obstacle_structures_wgs84: [obstacle] },
      manual_confirmation_required: [{ item: "excluded_obstacle_structures", reason: "Planner retains the obstruction." }],
      requires_operator_confirmation: true,
    }}));
    await openSavedRun(page);
    await page.locator(".survey-map-obstacle").waitFor({state:"attached"});
    assert.equal(await page.locator("#mapWorkspace").isVisible(), true);
    assert.equal(await page.locator("#generateBtn").isDisabled(), true);
    await page.locator("[data-survey-confirmation='excluded_obstacle_structures']").check();
    assert.equal(await page.locator("#generateBtn").isEnabled(), true);

    aligned = false;
    await page.selectOption("#surveyRunSelect", abstainedRunId);
    await page.locator("#phase2ProposalWarning").getByText(/experimental proposal/i).first().waitFor();
    await page.selectOption("#surveyRunSelect", runId);
    await page.locator("#metricSvg [data-layer='excluded-obstacle']").waitFor({state:"attached"});
    assert.equal(await page.locator("#metricWorkspace").isVisible(), true);
    assert.equal(await page.locator(".survey-map-obstacle").count(), 0);
    assert.equal(await page.locator("#generateBtn").isDisabled(), true);
  });
});

test("late validation cannot authorize a different recording selection", async () => {
  await withPhase2Page(async page => {
    await setup(page);
    let release;
    const pending = new Promise(resolve => { release = resolve; });
    await page.route("**/api/phase2/recordings/validate", async route => {
      await pending;
      await route.fulfill({ json: { recording_id: "r_1234567890abcdef12345678", valid: true } });
    });
    await openCoverageSurvey(page);
    await page.selectOption("#phase2RecordingSelect", "r_1234567890abcdef12345678");
    const request = page.waitForRequest("**/api/phase2/recordings/validate");
    const response = page.waitForResponse("**/api/phase2/recordings/validate");
    try {
      await page.locator("#phase2ValidateRecordingBtn").click();
      await request;
      await page.selectOption("#phase2RecordingSelect", "r_abcdef1234567890abcdef12");
    } finally {
      release();
    }
    await response;
    assert.equal(await page.locator("#phase2ProcessBtn").isDisabled(), true);
    assert.match(await page.locator("#phase2ValidateStatus").textContent(), /Validate this recording/);
  });
});

test("imported local geometry can generate an explicitly reviewed offline plan", async () => {
  await withPhase2Page(async page => {
    let payload;
    await setup(page, body => { payload = body; });
    await openCoverageSurvey(page);
    await page.locator(".survey-advanced summary").first().click();
    const geometry = { ...runDetail.geometry_model,
      geographic_reference: { valid: true, origin_wgs84: [42.6, -5.57] } };
    await page.locator("#surveyFileInput").setInputFiles({
      name:"field_geometry.json",mimeType:"application/json",buffer:Buffer.from(JSON.stringify(geometry)),
    });
    await page.locator("#surveyConfirmLocalFile").waitFor();
    assert.equal(await page.locator("#generateBtn").isDisabled(), true);
    await page.locator("#surveyConfirmLocalFile").check();
    await page.locator("#generateBtn").click();
    await page.locator("#runState.ok").waitFor();
    assert.equal(payload.geometry_model.coordinate_frame,"odom");
    assert.equal(payload.geometry_model.geographic_reference,undefined);
    assert.equal(payload.run_id,undefined);
    assert.equal(payload.local_geometry_confirmed,true);
    assert.equal(await page.locator("#surveyDownloadMission").getAttribute("aria-disabled"),"false");
    assert.equal(await page.locator("#metricWorkspace").isVisible(),true);
  });
});
