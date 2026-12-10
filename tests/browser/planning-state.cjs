"use strict";

const assert = require("assert").strict;
const planning = require("../../web/static/planning-state.js");

function phase2Run() {
  return {
    run_id: "segment-b",
    manifest: { status: "PLAN_READY_EXECUTION_DISABLED" },
    gnss_used: false,
    execution_authorized: false,
    geometry_model: { coordinate_frame: "odom", anchor: [4, 5] },
    parameter_summary: {
      coordinate_frame: "odom",
      parameters: {
        row_spacing_m: {
          final_value: 1.02,
          automatic_estimate: 1.02,
          automatic_uncertainty: 0.1,
          automatic_source: "survey",
          automatic_provenance: "detected",
          validation_status: "passed_automatic_acceptance",
        },
      },
    },
    mission_candidate: { waypoints: [[4, 5]] },
    experimental_mission_candidate: { waypoints: [[5, 6]] },
  };
}

function loadPhase2RunPreservesOriginalEstimatesAndStatus() {
  const run = phase2Run();
  planning.loadPhase2Run(run);
  const phase2 = planning.getState().phase2;
  const record = phase2.parameter_summary.parameters.row_spacing_m;
  assert.equal(record.automatic_estimate, 1.02);
  assert.equal(record.automatic_uncertainty, 0.1);
  assert.equal(record.automatic_provenance, "detected");
  assert.equal(phase2.status, "PLAN_READY_EXECUTION_DISABLED");
  assert.equal(phase2.execution_authorized, false);
  assert.equal(phase2.frame, "odom");
  assert.deepEqual(phase2.mission_candidate, { waypoints: [[4, 5]] });
  assert.deepEqual(phase2.experimental_mission_candidate, { waypoints: [[5, 6]] });
  assert.deepEqual(phase2.mission, phase2.mission_candidate);
  assert.equal(planning.isMissionCurrent("phase2"), true);

  phase2.mission_candidate.waypoints[0][0] = 100;
  phase2.parameter_summary.parameters.row_spacing_m.automatic_estimate = 100;
  run.geometry_model.anchor[0] = 100;
  assert.deepEqual(planning.getState().phase2.geometry.anchor, [4, 5]);
  assert.deepEqual(planning.getState().phase2.mission_candidate.waypoints, [[4, 5]]);
  assert.equal(planning.getState().phase2.parameter_summary.parameters.row_spacing_m.automatic_estimate, 1.02);
}

function manualOverrideDoesNotReplaceAutomaticEvidence() {
  const run = phase2Run();
  planning.loadPhase2Run(run);
  planning.updateParameter("phase2", "row_spacing_m", { value: 1.1, confirmed: true, automatic_source: "operator" });
  const phase2 = planning.getState().phase2;
  const record = phase2.parameters.row_spacing_m;
  assert.equal(record.value, 1.1);
  assert.deepEqual(record.override, { value: 1.1, confirmed: true });
  assert.equal(record.automatic_estimate, 1.02);
  assert.equal(record.automatic_uncertainty, 0.1);
  assert.equal(record.automatic_source, "survey");
  assert.equal(record.automatic_provenance, "detected");
  assert.deepEqual(phase2.parameter_summary, phase2Run().parameter_summary);
  assert.deepEqual(run, phase2Run());
}

function resetRestoresRunValuesWithoutChangingSourceOrGeometry() {
  planning.loadPhase2Run(phase2Run());
  planning.setActiveSource("phase2");
  planning.updateParameter("phase2", "row_spacing_m", { value: 1.1, confirmed: false });
  planning.setMission("phase2", { waypoints: [[7, 8]] });
  assert.equal(planning.isMissionCurrent("phase2"), true);

  planning.resetPhase2Parameters();
  const { activeSource, phase2 } = planning.getState();
  assert.equal(activeSource, "phase2");
  assert.equal(phase2.run_id, "segment-b");
  assert.deepEqual(phase2.geometry, { coordinate_frame: "odom", anchor: [4, 5] });
  assert.equal(phase2.status, "PLAN_READY_EXECUTION_DISABLED");
  assert.equal(phase2.parameters.row_spacing_m.value, 1.02);
  assert.equal(phase2.parameters.row_spacing_m.confirmed, true);
  assert.equal(phase2.parameters.row_spacing_m.validation_status, "passed_automatic_acceptance");
  assert.equal(phase2.parameters.row_spacing_m.override, null);
  assert.equal(phase2.mission, null);
  assert.equal(planning.isMissionCurrent("phase2"), false);
}

function sourceSwitchPreservesIndependentManualAndPhase2State() {
  const geometry = { boundary: [[-6, 42], [-6, 43], [-5, 43]] };
  planning.setManualGeometry(geometry, { row_spacing_m: 2 });
  planning.setMission("manual", { waypoints: [[-6, 42]] });
  planning.loadPhase2Run(phase2Run());
  planning.setActiveSource("manual");
  const { manual } = planning.getState();
  assert.equal(planning.getState().activeSource, "manual");
  assert.deepEqual(manual.geometry, geometry);
  assert.equal(manual.frame, "geo");
  assert.equal(manual.parameters.row_spacing_m.value, 2);
  assert.equal(planning.isMissionCurrent("manual"), true);

  planning.setActiveSource("phase2");
  const switched = planning.getState();
  assert.equal(switched.activeSource, "phase2");
  assert.deepEqual(switched.manual, manual);
  assert.deepEqual(switched.phase2.geometry.anchor, [4, 5]);
  assert.equal(switched.phase2.parameters.row_spacing_m.value, 1.02);
}

function parameterEditInvalidatesOnlyItsSourceMission() {
  planning.loadPhase2Run(phase2Run());
  planning.setManualGeometry({ boundary: [[-6, 42]] }, { row_spacing_m: 2 });
  planning.setMission("manual", { waypoints: [[-6, 42]] });
  planning.setMission("phase2", { waypoints: [[4, 5]] });
  assert.equal(planning.isMissionCurrent("manual"), true);
  assert.equal(planning.isMissionCurrent("phase2"), true);

  planning.updateParameter("phase2", "row_spacing_m", { value: 1.1, confirmed: true });
  assert.equal(planning.isMissionCurrent("manual"), true);
  assert.equal(planning.isMissionCurrent("phase2"), false);

  planning.setMission("phase2", { waypoints: [[4, 5]] });
  planning.markEdited("manual");
  assert.equal(planning.isMissionCurrent("manual"), false);
  assert.equal(planning.isMissionCurrent("phase2"), true);
}

const cases = [
  loadPhase2RunPreservesOriginalEstimatesAndStatus,
  manualOverrideDoesNotReplaceAutomaticEvidence,
  resetRestoresRunValuesWithoutChangingSourceOrGeometry,
  sourceSwitchPreservesIndependentManualAndPhase2State,
  parameterEditInvalidatesOnlyItsSourceMission,
];
for (const test of cases) test();
console.log(`Passed ${cases.length} planning state cases.`);
