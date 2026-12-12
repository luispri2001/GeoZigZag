(function (factory) {
  "use strict";

  if (typeof module === "object" && module.exports) {
    module.exports = factory();
  } else {
    window.GeoZigZagPlanningState = factory();
  }
})(function () {
  "use strict";

  // Planning inputs are plain data from the web forms and JSON API.
  function copy(value) {
    if (Array.isArray(value)) return value.map(copy);
    if (value === null || typeof value !== "object") return value;
    return Object.fromEntries(Object.entries(value).map(([key, item]) => [key, copy(item)]));
  }

  function createSource(frame) {
    return { frame, geometry: null, parameters: {}, revision: 0, mission: null, missionRevision: null };
  }

  const state = {
    activeSource: "manual",
    manual: createSource("geo"),
    phase2: {
      ...createSource("odom"),
      run_id: null,
      status: null,
      parameter_summary: null,
      mission_candidate: null,
      experimental_mission_candidate: null,
      gnss_used: false,
      execution_authorized: false,
    },
  };

  function sourceState(source) {
    if (source !== "manual" && source !== "phase2") {
      throw new RangeError("Unknown planning source: " + source);
    }
    return state[source];
  }

  function getState() {
    return copy(state);
  }

  function setActiveSource(source) {
    sourceState(source);
    state.activeSource = source;
  }

  function savedPhase2Parameters(summary) {
    return Object.fromEntries(Object.entries((summary && summary.parameters) || {}).map(([name, record]) => {
      const needsExplicitConfirmation = (summary.manual_confirmation_required || []).some(item => item.item === name);
      const confirmed = needsExplicitConfirmation ? false : record.confirmed === undefined
        ? ["passed_automatic_acceptance", "operator_confirmed", "configured_default", "manual_operator_override"]
          .includes(record.validation_status)
        : record.confirmed === true;
      return [name, { ...record, value: record.final_value, confirmed, override: null }];
    }));
  }

  function loadPhase2Run(runData) {
    const run = copy(runData);
    const geometry = run.geometry_model || null;
    const summary = run.parameter_summary || null;
    if (summary && Array.isArray(run.manual_confirmation_required)) {
      summary.manual_confirmation_required = run.manual_confirmation_required;
    }
    const revision = state.phase2.revision + 1;
    const acceptedMission = run.mission_candidate || null;
    state.phase2 = {
      frame: (geometry && geometry.coordinate_frame) || (summary && summary.coordinate_frame) || "odom",
      geometry,
      parameters: savedPhase2Parameters(summary),
      revision,
      mission: acceptedMission,
      missionRevision: acceptedMission === null ? null : revision,
      run_id: run.run_id || null,
      status: (run.manifest && run.manifest.status) || run.status || null,
      parameter_summary: summary,
      mission_candidate: acceptedMission,
      experimental_mission_candidate: run.experimental_mission_candidate || null,
      gnss_used: run.gnss_used === true,
      execution_authorized: false,
    };
  }

  function updateParameter(source, name, update) {
    const bucket = sourceState(source);
    const previous = Object.prototype.hasOwnProperty.call(bucket.parameters, name) ? bucket.parameters[name] : {};
    const hasValue = Object.prototype.hasOwnProperty.call(update, "value");
    const value = hasValue ? copy(update.value) : previous.value;
    const confirmed = Object.prototype.hasOwnProperty.call(update, "confirmed")
      ? update.confirmed === true
      : !hasValue && previous.confirmed === true;
    const override = { value, confirmed };
    bucket.parameters = { ...bucket.parameters, [name]: { ...previous, value, confirmed, override } };
    markEdited(source);
  }

  function setManualGeometry(geometry, parameters) {
    state.manual.geometry = copy(geometry);
    if (parameters !== undefined) {
      state.manual.parameters = Object.fromEntries(Object.entries(parameters).map(([name, value]) => [
        name, { value: copy(value), confirmed: false, override: null },
      ]));
    }
    markEdited("manual");
  }

  function setMission(source, mission) {
    const bucket = sourceState(source);
    bucket.mission = copy(mission == null ? null : mission);
    bucket.missionRevision = bucket.mission === null ? null : bucket.revision;
  }

  function markEdited(source) {
    sourceState(source).revision += 1;
  }

  function resetPhase2Parameters() {
    state.phase2.parameters = savedPhase2Parameters(state.phase2.parameter_summary);
    markEdited("phase2");
    setMission("phase2", null);
  }

  function isMissionCurrent(source) {
    const bucket = sourceState(source);
    return bucket.mission !== null && bucket.missionRevision === bucket.revision;
  }

  return {
    getState, setActiveSource, loadPhase2Run, updateParameter, setManualGeometry, setMission,
    markEdited, resetPhase2Parameters, isMissionCurrent,
  };
});
