/* Rosbag acquisition, persistent jobs, parameter review, and local-metric export. */
(() => {
  "use strict";

  const $ = id => document.getElementById(id);
  const RUN_LOADING_STATES = new Set(["PENDING", "VALIDATING", "RUNNING", "CANCEL_REQUESTED"]);
  const FIELD_ORDER = [
    { name: "row_direction_deg", label: "Row orientation", units: "deg", min: 0, max: 179.999, step: 0.1 },
    { name: "row_spacing_m", label: "Lane spacing", units: "m", min: 0.1, max: 1000, step: 0.01 },
    { name: "lane_count", label: "Navigable lanes", units: "count", min: 1, max: 1000, step: 1, integer: true },
    { name: "row_length_m", label: "Row length", units: "m", min: 0.1, max: 10000, step: 0.1 },
    { name: "row_anchor_xy_odom_m", label: "Lane 0 anchor", units: "m · odom [x, y]", coordinates: true },
    { name: "headland_m", label: "Headland clearance", units: "m", min: 0, max: 1000, step: 0.05 },
  ];
  const state = {
    recordings: [],
    runs: [],
    selectedRecordingId: "",
    recordingValidation: null,
    activeJob: null,
    jobTimer: null,
    jobRequestBusy: false,
    loadedRunId: null,
    inputOriginals: {},
    lastGate: { ready: false, blockers: [] },
    hasActivated: false,
  };

  function escapeHtml(value) {
    return String(value ?? "")
      .replaceAll("&", "&amp;")
      .replaceAll("<", "&lt;")
      .replaceAll(">", "&gt;")
      .replaceAll('"', "&quot;")
      .replaceAll("'", "&#39;");
  }

  function formatBytes(value) {
    if (!Number.isFinite(Number(value))) return "Size unavailable";
    const bytes = Number(value);
    const unit = bytes >= 1e9 ? "GB" : bytes >= 1e6 ? "MB" : bytes >= 1e3 ? "KB" : "B";
    const divisor = unit === "GB" ? 1e9 : unit === "MB" ? 1e6 : unit === "KB" ? 1e3 : 1;
    return `${(bytes / divisor).toFixed(unit === "GB" ? 2 : 1)} ${unit}`;
  }

  function formatDuration(seconds) {
    if (!Number.isFinite(Number(seconds))) return "Duration unavailable";
    const value = Number(seconds);
    if (value < 60) return `${value.toFixed(1)} s`;
    const minutes = Math.floor(value / 60);
    const remainder = Math.round(value - minutes * 60);
    return remainder ? `${minutes} min ${remainder} s` : `${minutes} min`;
  }

  async function requestJson(path, options = {}) {
    const response = await fetch(path, { cache: "no-store", ...options });
    let data = {};
    try { data = await response.json(); } catch (_) { data = {}; }
    if (!response.ok) {
      const error = new Error(data.error || `HTTP ${response.status}`);
      error.response = data;
      error.status = response.status;
      throw error;
    }
    return data;
  }

  function setInlineStatus(message, tone = "") {
    const status = $("phase2ValidateStatus");
    if (!status) return;
    status.textContent = message;
    status.className = `inline-status ${tone}`.trim();
  }

  function updateStepRail(active, completed = []) {
    document.querySelectorAll("[data-workflow-step]").forEach(item => {
      const step = item.dataset.workflowStep;
      item.classList.toggle("active", step === active);
      item.classList.toggle("done", completed.includes(step));
      if (step === active) item.setAttribute("aria-current", "step");
      else item.removeAttribute("aria-current");
    });
  }

  function renderRecordingMeta() {
    const box = $("phase2RecordingMeta");
    const select = $("phase2RecordingSelect");
    if (!box || !select) return;
    const recording = state.recordings.find(item => item.recording_id === select.value);
    state.selectedRecordingId = recording ? recording.recording_id : "";
    state.recordingValidation = null;
    $("phase2ValidateRecordingBtn").disabled = !recording;
    $("phase2ProcessBtn").disabled = true;
    setInlineStatus(recording ? "Validate this recording before processing." : "Choose a recording to continue.");
    if (!recording) {
      box.textContent = "Choose a recording to see its size, duration and sensors.";
      return;
    }
    const sensors = Array.isArray(recording.sensors) ? recording.sensors : [];
    const topics = Array.isArray(recording.topics) ? recording.topics : [];
    const sensorTags = sensors.map(sensor => `<span class="sensor-tag">${escapeHtml(sensor)}</span>`).join("");
    const topicCount = topics.length;
    box.innerHTML = `<strong>${escapeHtml(recording.name || "ROS 2 recording")}</strong>` +
      `<div>${escapeHtml(formatBytes(recording.size_bytes))} · ${escapeHtml(formatDuration(recording.duration_s))} · ${Number(recording.message_count || 0).toLocaleString()} messages</div>` +
      `<div class="sensor-tags">${sensorTags || `<span class="sensor-tag">Sensors not listed</span>`}</div>` +
      `<div>${topicCount} topic${topicCount === 1 ? "" : "s"} · ${escapeHtml(recording.storage_id || "storage unknown")} · metadata ${escapeHtml(recording.metadata_state || "unknown")}</div>`;
    updateStepRail("source");
  }

  async function loadRecordings() {
    const select = $("phase2RecordingSelect");
    if (!select) return;
    select.innerHTML = `<option value="">Loading recordings…</option>`;
    try {
      const data = await requestJson("/api/phase2/recordings");
      state.recordings = Array.isArray(data.recordings) ? data.recordings : [];
      if (!state.recordings.length) {
        select.innerHTML = `<option value="">No server recordings found</option>`;
        renderRecordingMeta();
        if (!state.runs.length) setInlineStatus("No ROS 2 recordings found in the configured server folders.", "err");
        return;
      }
      select.innerHTML = `<option value="">Select a recording…</option>` + state.recordings.map(item =>
        `<option value="${escapeHtml(item.recording_id)}">${escapeHtml(item.name)} · ${escapeHtml(formatDuration(item.duration_s))}</option>`
      ).join("");
      renderRecordingMeta();
    } catch (error) {
      select.innerHTML = `<option value="">Recording catalog unavailable</option>`;
      renderRecordingMeta();
      setInlineStatus(error.message, "err");
    }
  }

  async function validateRecording() {
    const recordingId = state.selectedRecordingId;
    if (!recordingId) return;
    const button = $("phase2ValidateRecordingBtn");
    button.disabled = true;
    setInlineStatus("Checking metadata and SQLite storage…");
    try {
      const result = await requestJson("/api/phase2/recordings/validate", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ recording_id: recordingId }),
      });
      state.recordingValidation = result;
      if (result.valid) {
        setInlineStatus("Recording is valid. Processing can start.", "ok");
        $("phase2ProcessBtn").disabled = Boolean(state.activeJob && RUN_LOADING_STATES.has(state.activeJob.status));
        updateStepRail("process", ["source"]);
      } else {
        const failures = (result.errors || []).join(" ") || "The bag did not pass integrity checks.";
        setInlineStatus(`Recording is invalid: ${failures}`, "err");
        $("phase2ProcessBtn").disabled = true;
      }
    } catch (error) {
      state.recordingValidation = null;
      setInlineStatus(`Validation failed: ${error.message}`, "err");
      $("phase2ProcessBtn").disabled = true;
    } finally {
      button.disabled = !state.selectedRecordingId;
    }
  }

  function renderJob(job) {
    const box = $("phase2JobStatus");
    const logBox = $("phase2JobLog");
    if (!job) {
      box.dataset.state = "IDLE";
      box.textContent = "No processing job selected.";
      logBox.classList.add("hidden");
      $("phase2CancelBtn").disabled = true;
      return;
    }
    state.activeJob = job;
    const status = job.status || "UNKNOWN";
    const stage = job.stage ? ` · ${String(job.stage).replaceAll("_", " ")}` : "";
    const elapsed = Number.isFinite(Number(job.elapsed_seconds)) ? ` · ${Number(job.elapsed_seconds).toFixed(1)} s elapsed` : "";
    const summary = job.error || job.run_status || job.recording_name || "Phase 2 pipeline";
    box.dataset.state = status;
    box.innerHTML = `<strong>${escapeHtml(status.replaceAll("_", " "))}${escapeHtml(stage)}</strong><div>${escapeHtml(summary)}${escapeHtml(elapsed)}</div>`;
    const lines = Array.isArray(job.log_tail) ? job.log_tail.slice(-20) : [];
    logBox.textContent = lines.join("\n");
    logBox.classList.toggle("hidden", !lines.length);
    $("phase2CancelBtn").disabled = !RUN_LOADING_STATES.has(status) || Boolean(job.cancel_requested);
    $("phase2ProcessBtn").disabled = Boolean(RUN_LOADING_STATES.has(status) || !state.recordingValidation?.valid);
    if (status === "COMPLETED") {
      updateStepRail("review", ["source", "process"]);
      if (job.run_id) {
        loadRuns().then(() => window.GeoZigZagSurvey?.loadRunById(job.run_id));
      } else loadRuns();
    } else if (RUN_LOADING_STATES.has(status)) {
      updateStepRail("process", ["source"]);
    } else if (status === "FAILED" || status === "CANCELLED" || status === "INTERRUPTED") {
      updateStepRail("process", ["source"]);
    }
  }

  function stopJobPolling() {
    if (state.jobTimer) window.clearTimeout(state.jobTimer);
    state.jobTimer = null;
  }

  async function pollJob(jobId) {
    if (!jobId || state.jobRequestBusy) return;
    state.jobRequestBusy = true;
    try {
      const job = await requestJson(`/api/phase2/jobs/${encodeURIComponent(jobId)}`);
      renderJob(job);
      if (RUN_LOADING_STATES.has(job.status)) {
        state.jobTimer = window.setTimeout(() => pollJob(jobId), 1500);
      } else {
        stopJobPolling();
      }
    } catch (error) {
      renderJob({ job_id: jobId, status: "UNAVAILABLE", error: error.message });
      stopJobPolling();
    } finally {
      state.jobRequestBusy = false;
    }
  }

  async function loadJobs() {
    try {
      const data = await requestJson("/api/phase2/jobs");
      const jobs = Array.isArray(data.jobs) ? data.jobs : [];
      const active = jobs.find(job => RUN_LOADING_STATES.has(job.status));
      if (active) {
        renderJob(active);
        stopJobPolling();
        pollJob(active.job_id);
      } else if (!state.activeJob || !RUN_LOADING_STATES.has(state.activeJob.status)) {
        renderJob(state.activeJob);
      }
    } catch (error) {
      const box = $("phase2JobStatus");
      box.textContent = `Processing jobs unavailable: ${error.message}`;
      box.dataset.state = "UNAVAILABLE";
    }
  }

  async function startJob() {
    if (!state.selectedRecordingId || !state.recordingValidation?.valid) return;
    $("phase2ProcessBtn").disabled = true;
    try {
      const job = await requestJson("/api/phase2/jobs", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          recording_id: state.selectedRecordingId,
          config_id: "wildboar2_survey",
          experimental_proposal: Boolean($("phase2ExperimentalProposal").checked),
        }),
      });
      state.activeJob = job;
      renderJob(job);
      stopJobPolling();
      pollJob(job.job_id);
    } catch (error) {
      $("phase2JobStatus").textContent = `Could not start processing: ${error.message}`;
      $("phase2JobStatus").dataset.state = "FAILED";
      $("phase2ProcessBtn").disabled = !state.recordingValidation?.valid;
    }
  }

  async function cancelJob() {
    const job = state.activeJob;
    if (!job?.job_id || !RUN_LOADING_STATES.has(job.status)) return;
    $("phase2CancelBtn").disabled = true;
    try {
      renderJob(await requestJson(`/api/phase2/jobs/${encodeURIComponent(job.job_id)}/cancel`, { method: "POST" }));
      stopJobPolling();
      pollJob(job.job_id);
    } catch (error) {
      $("phase2JobStatus").textContent = `Cancellation failed: ${error.message}`;
      $("phase2CancelBtn").disabled = false;
    }
  }

  async function loadRuns() {
    const select = $("surveyRunSelect");
    if (!select) return;
    try {
      const data = await requestJson("/api/phase2/runs");
      state.runs = Array.isArray(data.runs) ? data.runs : [];
      const previous = select.value;
      if (!state.runs.length) {
        select.innerHTML = `<option value="">No processed experiments found</option>`;
        return;
      }
      select.innerHTML = `<option value="">Select a processed experiment…</option>` + state.runs.map(run => {
        const experimental = run.has_experimental_mission ? " · experimental proposal" : "";
        return `<option value="${escapeHtml(run.run_id)}">${escapeHtml(run.run_id)} · ${escapeHtml(run.status || "unknown")}${experimental}</option>`;
      }).join("");
      if (previous && state.runs.some(run => run.run_id === previous)) select.value = previous;
    } catch (error) {
      select.innerHTML = `<option value="">Processed experiments unavailable</option>`;
    }
  }

  function provenanceFor(record) {
    return record?.final_provenance || record?.automatic_provenance || "missing";
  }

  function isAutomaticAcceptance(record) {
    return ["passed_automatic_acceptance", "operator_confirmed"].includes(record?.validation_status);
  }

  function reviewNeedsConfirmation(record, changed) {
    const provenance = provenanceFor(record);
    return changed || ["assumed", "missing"].includes(provenance) ||
      (["detected", "inferred"].includes(provenance) && !isAutomaticAcceptance(record));
  }

  function fieldFromValue(value, coordinates, axis) {
    if (coordinates) return Array.isArray(value) && Number.isFinite(Number(value[axis === "x" ? 0 : 1])) ? Number(value[axis === "x" ? 0 : 1]) : "";
    return value !== null && value !== undefined && Number.isFinite(Number(value)) ? Number(value) : "";
  }

  function renderProposalWarning(runState) {
    const box = $("phase2ProposalWarning");
    const experimental = runState?.experimentalMissionCandidate;
    const assumptions = (experimental && experimental.assumed_parameters) || [];
    if (!box) return;
    const report = runState?.abstentionReport || {};
    const partials = report.partial_estimates || {};
    const spacing = Array.isArray(partials.navigable_spacings_m) ? partials.navigable_spacings_m : [];
    const irregular = partials.irregular_spacing_detected || String(report.status || "").includes("SPACING_INCONSISTENT");
    if (runState?.missionCandidate && experimental && !runState.showExperimentalMission) {
      box.innerHTML = `<strong>Accepted planning result</strong><div>This run also contains an experimental alternative with ${assumptions.length} assumed parameter(s).</div><button type="button" class="use-assumption" data-view-experimental>Inspect experimental alternative</button>`;
      box.classList.remove("hidden");
      box.querySelector("[data-view-experimental]").addEventListener("click", () => window.GeoZigZagSurvey?.showExperimentalMission(true));
      return;
    }
    if (!experimental && !String(report.status || "").startsWith("ABSTAINED_")) {
      box.classList.add("hidden");
      box.replaceChildren();
      return;
    }
    let html = "";
    if (experimental) {
      html += `<strong>${runState.showExperimentalMission ? "Unvalidated experimental proposal" : "Experimental proposal available"}</strong>` +
        `<div>${assumptions.length} assumed parameter(s). This candidate is for review only; it is not an automatically accepted plan and cannot authorize execution.</div>`;
      if (runState.showExperimentalMission && runState.missionCandidate) {
        html += `<button type="button" class="use-assumption" data-view-accepted>Return to accepted planning result</button>`;
      }
      if (assumptions.length) {
        html += `<ul>${assumptions.map(item => `<li><b>${escapeHtml(item.parameter)}</b>: ${escapeHtml(JSON.stringify(item.assumed_value))} ${escapeHtml(item.units || "")}` +
          `${item.why_not_estimated_automatically ? `<br><span>${escapeHtml(item.why_not_estimated_automatically)}</span>` : ""}` +
          `<button type="button" class="use-assumption" data-use-assumption="${escapeHtml(item.parameter)}">Use value for review</button></li>`).join("")}</ul>`;
      }
    }
    if (irregular || String(report.status || "").startsWith("ABSTAINED_")) {
      const spacingText = spacing.length ? spacing.map(value => Number(value).toFixed(2)).join(", ") + " m" : "not available";
      html += `<div class="partial-diagnostic"><b>Automatic geometry:</b> ${escapeHtml(report.status || runState?.manifest?.status || "abstained")}. ` +
        `${irregular ? "Irregular lane spacing is preserved as partial evidence." : "Partial geometry is available."} ` +
        `Observed navigable gaps: ${escapeHtml(spacingText)}.` +
        `${partials.spacing_mad_m !== undefined ? ` MAD ${Number(partials.spacing_mad_m).toFixed(3)} m.` : ""}` +
        `${report.reason ? ` ${escapeHtml(report.reason)}` : ""}</div>`;
    }
    box.innerHTML = html;
    box.classList.remove("hidden");
    box.querySelector("[data-view-accepted]")?.addEventListener("click", () => window.GeoZigZagSurvey?.showExperimentalMission(false));
    box.querySelectorAll("[data-use-assumption]").forEach(button => button.addEventListener("click", () => {
      const item = assumptions.find(candidate => candidate.parameter === button.dataset.useAssumption);
      if (!item) return;
      const value = item.assumed_value;
      if (Array.isArray(value)) {
        const x = $("parameterInput-row_anchor_xy_odom_m-x");
        const y = $("parameterInput-row_anchor_xy_odom_m-y");
        if (x && y && value.length === 2) { x.value = String(value[0]); y.value = String(value[1]); }
      } else {
        const input = $(`parameterInput-${item.parameter}`);
        if (input) input.value = String(value);
      }
      const confirm = $(`parameterConfirmed-${item.parameter}`);
      if (confirm) confirm.checked = false;
      handleReviewChange();
    }));
  }

  function renderParameters() {
    const container = $("surveyParamsList");
    const runState = window.GeoZigZagSurvey?.getState();
    const summary = runState?.parameterSummary;
    if (!container) return;
    renderProposalWarning(runState);
    if (!runState?.currentRunId || !summary?.parameters) {
      container.innerHTML = `<div class="empty-state">Open an experiment with a parameter summary. Missing mandatory values will stay empty until entered.</div>`;
      state.loadedRunId = null;
      state.inputOriginals = {};
      updateReviewGate();
      return;
    }
    if (state.loadedRunId !== runState.currentRunId) {
      state.loadedRunId = runState.currentRunId;
      state.inputOriginals = {};
      for (const field of FIELD_ORDER) {
        const record = summary.parameters[field.name] || {};
        state.inputOriginals[field.name] = record.final_value === undefined ? null : record.final_value;
      }
    }
    const html = FIELD_ORDER.map(field => {
      const record = summary.parameters[field.name] || {};
      const provenance = provenanceFor(record);
      const automatic = record.automatic_estimate;
      const current = record.final_value;
      const uncertainty = record.automatic_uncertainty;
      const notes = [record.automatic_source, record.notes, record.assumption_record?.why_not_estimated_automatically].filter(Boolean).join(" · ");
      const validation = record.validation_status || "";
      const badge = `<span class="status-badge badge-${escapeHtml(provenance)}">${escapeHtml(provenance)}</span>`;
      const originalLabel = current !== null && current !== undefined ? `Saved value: ${escapeHtml(JSON.stringify(current))} ${escapeHtml(field.units)}` : "No saved final value";
      const estimateLabel = automatic !== null && automatic !== undefined
        ? `Automatic estimate: ${escapeHtml(JSON.stringify(automatic))}${uncertainty !== null && uncertainty !== undefined ? ` ± ${escapeHtml(JSON.stringify(uncertainty))}` : ""} ${escapeHtml(field.units)}`
        : "No automatic estimate";
      const valueInputs = field.coordinates
        ? `<div class="parameter-inputs coordinates"><label for="parameterInput-${field.name}-x">X (odom m)<input id="parameterInput-${field.name}-x" type="number" step="0.01" value="${escapeHtml(fieldFromValue(current, true, "x"))}" aria-label="Lane 0 anchor X coordinate in odom metres" data-parameter="${field.name}" data-axis="x"></label>` +
          `<label for="parameterInput-${field.name}-y">Y (odom m)<input id="parameterInput-${field.name}-y" type="number" step="0.01" value="${escapeHtml(fieldFromValue(current, true, "y"))}" aria-label="Lane 0 anchor Y coordinate in odom metres" data-parameter="${field.name}" data-axis="y"></label></div>`
        : `<div class="parameter-inputs"><label for="parameterInput-${field.name}">${escapeHtml(field.label)} (${escapeHtml(field.units)})<input id="parameterInput-${field.name}" type="number" min="${field.min}" max="${field.max}" step="${field.step}" value="${escapeHtml(fieldFromValue(current, false))}" aria-label="${escapeHtml(field.label)} in ${escapeHtml(field.units)}" data-parameter="${field.name}"${field.integer ? " inputmode=\"numeric\"" : ""}></label></div>`;
      const confirmationNeeded = reviewNeedsConfirmation(record, false);
      const checked = confirmationNeeded ? "" : " checked";
      const confirmLabel = confirmationNeeded ? "I confirm this inferred, assumed or entered value" : "I have reviewed this value";
      return `<article class="parameter-review-row" data-parameter="${field.name}" data-provenance="${escapeHtml(provenance)}">` +
        `<div class="parameter-review-head"><strong title="${escapeHtml(notes || field.label)}">${escapeHtml(field.label)}</strong>${badge}</div>` +
        `<div class="parameter-review-meta"><span>${escapeHtml(originalLabel)}</span><br><span>${escapeHtml(estimateLabel)}</span><br>` +
        `<span class="parameter-review-source">Source: ${escapeHtml(notes || "not recorded")} · ${escapeHtml(runState.geometryModel?.coordinate_frame || "odom")} · ${escapeHtml(validation || "validation status unavailable")}</span></div>` +
        valueInputs +
        `<label class="parameter-confirm" for="parameterConfirmed-${field.name}"><input id="parameterConfirmed-${field.name}" type="checkbox" data-confirm="${field.name}"${checked}><span>${confirmLabel}</span></label>` +
        `<p class="parameter-issue hidden" data-issue="${field.name}"></p></article>`;
    }).join("");
    container.innerHTML = html;
    container.querySelectorAll("[data-parameter]").forEach(input => input.addEventListener("input", handleReviewChange));
    container.querySelectorAll("[data-confirm]").forEach(input => input.addEventListener("change", handleReviewChange));
    if ($("surveyResetOverridesBtn")) $("surveyResetOverridesBtn").disabled = false;
    updateReviewGate();
  }

  function readParameterValue(field) {
    if (field.coordinates) {
      const rawX = $("parameterInput-row_anchor_xy_odom_m-x")?.value.trim() || "";
      const rawY = $("parameterInput-row_anchor_xy_odom_m-y")?.value.trim() || "";
      if (!rawX || !rawY) return null;
      const x = Number(rawX); const y = Number(rawY);
      return Number.isFinite(x) && Number.isFinite(y) ? [x, y] : null;
    }
    const raw = $(`parameterInput-${field.name}`)?.value.trim() || "";
    if (!raw) return null;
    const number = Number(raw);
    return Number.isFinite(number) ? number : null;
  }

  function valuesEqual(a, b) {
    if (Array.isArray(a) && Array.isArray(b)) return a.length === b.length && a.every((value, i) => Math.abs(Number(value) - Number(b[i])) < 1e-8);
    return a === null || b === null ? a === b : Number.isFinite(Number(a)) && Number.isFinite(Number(b)) && Math.abs(Number(a) - Number(b)) < 1e-8;
  }

  function validateValue(field, value) {
    if (value === null) return "Required value is missing.";
    const values = Array.isArray(value) ? value : [value];
    if (!values.every(Number.isFinite)) return "Enter finite numeric values.";
    if (field.coordinates) return null;
    if (field.integer && !Number.isInteger(value)) return "Enter a whole number.";
    if (value < field.min || value > field.max) return `Enter a value between ${field.min} and ${field.max} ${field.units}.`;
    return null;
  }

  function collectReview() {
    const runState = window.GeoZigZagSurvey?.getState();
    const records = runState?.parameterSummary?.parameters || {};
    const review = { parameters: {} };
    const blockers = [];
    for (const field of FIELD_ORDER) {
      const record = records[field.name] || {};
      const value = readParameterValue(field);
      const original = record.final_value === undefined ? null : record.final_value;
      const changed = !valuesEqual(value, original);
      const confirmationRequired = reviewNeedsConfirmation(record, changed);
      const confirmed = Boolean($(`parameterConfirmed-${field.name}`)?.checked);
      const errors = [];
      const valueError = validateValue(field, value);
      if (valueError) errors.push(valueError);
      if (confirmationRequired && !confirmed) errors.push("Operator confirmation is required.");
      review.parameters[field.name] = { value, confirmed };
      if (errors.length) blockers.push({ name: field.name, errors });
      const issue = document.querySelector(`[data-issue="${field.name}"]`);
      if (issue) {
        issue.textContent = errors.join(" ");
        issue.classList.toggle("hidden", !errors.length);
      }
    }
    const hasWalls = Array.isArray(runState?.geometryModel?.walls) && runState.geometryModel.walls.length > 0;
    if (!hasWalls) blockers.push({ name: "field_geometry", errors: ["The run has no accepted crop-wall geometry. Its experimental proposal can be inspected, but cannot be replanned as an accepted mission."] });
    return { review, blockers, hasWalls };
  }

  function updateReviewGate() {
    const runState = window.GeoZigZagSurvey?.getState();
    const gate = $("phase2ReviewGate");
    const button = $("surveyReplanBtn");
    if (!gate || !button) return;
    if (!runState?.currentRunId || !runState?.parameterSummary?.parameters) {
      state.lastGate = { ready: false, blockers: ["Choose a processed run with a parameter summary."] };
      gate.className = "review-gate blocked";
      gate.textContent = state.lastGate.blockers[0];
      button.disabled = true;
      updateStepRail("review", state.recordingValidation?.valid ? ["source", "process"] : []);
      return;
    }
    const { blockers } = collectReview();
    state.lastGate = { ready: blockers.length === 0, blockers };
    if (blockers.length) {
      gate.className = "review-gate blocked";
      const fieldNames = blockers.map(item => item.name === "field_geometry" ? "accepted wall geometry" : item.name.replaceAll("_", " "));
      gate.innerHTML = `<strong>Mission generation is blocked.</strong> ${fieldNames.map(escapeHtml).join(" · ")}`;
      button.disabled = true;
      updateStepRail("review", ["source", "process"]);
    } else {
      gate.className = "review-gate ready";
      gate.innerHTML = "<strong>Parameters ready.</strong> All six required values are complete and valid.";
      button.disabled = false;
      updateStepRail("mission", ["source", "process", "review"]);
    }
  }

  function handleReviewChange() {
    window.GeoZigZagSurvey?.clearMission({ render: false });
    updateReviewGate();
    renderCsvLink();
  }

  function collectOverrides() {
    const number = id => {
      const raw = $(id)?.value.trim() || "";
      if (!raw || !Number.isFinite(Number(raw))) return undefined;
      return Number(raw);
    };
    const overrides = {};
    const clearance = number("surveyClearanceInput");
    const pointSpacing = number("surveyStepInput");
    if (clearance !== undefined) overrides.clearance_m = clearance;
    if (pointSpacing !== undefined) overrides.point_spacing_m = pointSpacing;
    if ($("surveyRobotKind")?.value) overrides.robot_kind = $("surveyRobotKind").value;
    if ($("surveyStartCorner")?.value) overrides.start_corner = $("surveyStartCorner").value;
    return overrides;
  }

  async function generateMission() {
    const ready = collectReview();
    if (ready.blockers.length) {
      updateReviewGate();
      return;
    }
    const button = $("surveyReplanBtn");
    button.disabled = true;
    button.textContent = "Planning…";
    updateStepRail("mission", ["source", "process", "review"]);
    const result = await window.GeoZigZagSurvey.replanSurvey(ready.review);
    button.textContent = "Generate mission";
    updateReviewGate();
    renderCsvLink();
    if (result?.ok && ["PLANNED", "PLAN_READY_EXECUTION_DISABLED"].includes(result.data.status)) {
      updateStepRail("export", ["source", "process", "review", "mission"]);
    } else if (result?.details?.blocking_parameters?.length) {
      const gate = $("phase2ReviewGate");
      gate.className = "review-gate blocked";
      gate.textContent = `Server validation blocked: ${result.details.blocking_parameters.join(", ")}`;
      button.disabled = true;
    } else if (!result?.ok && result?.error) {
      $("phase2ReviewGate").className = "review-gate blocked";
      $("phase2ReviewGate").textContent = result.error;
    }
  }

  function csvEscape(value) {
    const text = String(value ?? "");
    return /[",\n\r]/.test(text) ? `"${text.replaceAll('"', '""')}"` : text;
  }

  function renderCsvLink() {
    const link = $("surveyDownloadCsv");
    if (!link) return;
    const runState = window.GeoZigZagSurvey?.getState();
    const mission = window.GeoZigZagSurvey?.activeMissionCandidate();
    if (!mission || !Array.isArray(mission.waypoints) || !mission.waypoints.length) {
      link.removeAttribute("href");
      link.setAttribute("aria-disabled", "true");
      link.setAttribute("tabindex", "-1");
      return;
    }
    const experimental = Boolean(runState.showExperimentalMission);
    const validationStatus = experimental ? "unvalidated_experimental_proposal" : (mission.validation_status || "reviewed_plan");
    const header = ["sequence", "x_m", "y_m", "yaw_rad", "action", "phase", "frame_id", "position_units", "yaw_units", "validation_status", "execution_authorized"];
    const rows = mission.waypoints.map((point, index) => [
      point.sequence ?? index,
      point.x_m,
      point.y_m,
      point.yaw_rad,
      point.action || "drive",
      point.phase || "row",
      "odom",
      "m",
      "rad",
      validationStatus,
      "false",
    ]);
    const csv = [header, ...rows].map(row => row.map(csvEscape).join(",")).join("\n") + "\n";
    if (link.dataset.blobUrl) URL.revokeObjectURL(link.dataset.blobUrl);
    const blob = new Blob([csv], { type: "text/csv;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    link.dataset.blobUrl = url;
    link.href = url;
    link.download = `geozigzag_local_waypoints_${runState.currentRunId || "custom"}.csv`;
    link.setAttribute("aria-disabled", "false");
    link.removeAttribute("tabindex");
    updateStepRail("export", ["source", "process", "review", "mission"]);
  }

  function resetParameters() {
    const runState = window.GeoZigZagSurvey?.getState();
    if (!runState?.parameterSummary?.parameters) return;
    state.loadedRunId = null;
    renderParameters();
    window.GeoZigZagSurvey?.clearMission();
    updateReviewGate();
  }

  function renderWorkflowState() {
    renderProposalWarning(window.GeoZigZagSurvey?.getState());
    renderCsvLink();
    updateReviewGate();
  }

  function bindEvents() {
    $("phase2RecordingSelect")?.addEventListener("change", renderRecordingMeta);
    $("phase2ValidateRecordingBtn")?.addEventListener("click", validateRecording);
    $("phase2ProcessBtn")?.addEventListener("click", startJob);
    $("phase2CancelBtn")?.addEventListener("click", cancelJob);
    $("surveyRefreshBtn")?.addEventListener("click", async () => {
      await Promise.all([loadRecordings(), loadRuns(), loadJobs()]);
    });
    $("surveyResetOverridesBtn")?.addEventListener("click", resetParameters);
    $("surveyReplanBtn")?.addEventListener("click", generateMission);
    window.addEventListener("geozigzag:runloaded", event => {
      state.loadedRunId = null;
      renderParameters();
      renderWorkflowState();
    });
    window.addEventListener("geozigzag:planupdated", () => renderWorkflowState());
  }

  async function onActivate() {
    if (state.hasActivated) return;
    state.hasActivated = true;
    updateStepRail("source");
    await Promise.all([loadRecordings(), loadRuns(), loadJobs()]);
  }

  window.GeoZigZagPhase2Workflow = {
    onActivate,
    renderParameters,
    renderWorkflowState,
    loadRecordings,
    loadRuns,
    loadJobs,
    getState: () => state,
  };

  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", bindEvents);
  else bindEvents();
})();
