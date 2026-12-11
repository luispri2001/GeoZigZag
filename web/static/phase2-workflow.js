/* Rosbag acquisition, persistent jobs, parameter review, and local-metric export. */
(() => {
  "use strict";

  const $ = id => document.getElementById(id);
  const planning = window.GeoZigZagPlanningState;
  const SAVED_JOB = "geozigzag.phase2.latestJob";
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
    recordingSelectionRevision: 0,
    activeJob: null,
    jobTimer: null,
    jobRequestBusy: false,
    planningBusy: false,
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
    state.recordingSelectionRevision += 1;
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
    const revision = state.recordingSelectionRevision;
    const button = $("phase2ValidateRecordingBtn");
    button.disabled = true;
    setInlineStatus("Checking metadata and SQLite storage…");
    try {
      const result = await requestJson("/api/phase2/recordings/validate", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ recording_id: recordingId }),
      });
      if (revision !== state.recordingSelectionRevision) return;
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
      if (revision !== state.recordingSelectionRevision) return;
      state.recordingValidation = null;
      setInlineStatus(`Validation failed: ${error.message}`, "err");
      $("phase2ProcessBtn").disabled = true;
    } finally {
      if (revision === state.recordingSelectionRevision) button.disabled = !state.selectedRecordingId;
    }
  }

  function renderJob(job) {
    const box = $("phase2JobStatus");
    const logBox = $("phase2JobLog");
    const diagnostics = $("phase2JobDiagnostics");
    if (!job) {
      box.dataset.state = "IDLE";
      box.textContent = "No processing job selected.";
      diagnostics.classList.add("hidden");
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
    diagnostics.classList.toggle("hidden", !lines.length);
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
        renderJob(state.activeJob || jobs.find(job => job.job_id === sessionStorage.getItem(SAVED_JOB)));
      }
    } catch (error) {
      const box = $("phase2JobStatus");
      box.textContent = `Processing jobs unavailable: ${error.message}`;
      box.dataset.state = "UNAVAILABLE";
    }
  }

  async function startJob() {
    if (!state.selectedRecordingId || !state.recordingValidation?.valid ||
        state.recordingValidation.recording_id !== state.selectedRecordingId) return;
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
      sessionStorage.setItem(SAVED_JOB, job.job_id);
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

  function mandatoryConfirmations() {
    return planning.getState().phase2.parameter_summary?.manual_confirmation_required || [];
  }

  function reviewNeedsConfirmation(record, changed, name) {
    if (mandatoryConfirmations().some(item => item.item === name)) return true;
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
      updateReviewedParameter(item.parameter);
    }));
  }

  function renderParameters() {
    const container = $("surveyParamsList");
    const runState = window.GeoZigZagSurvey?.getState();
    const { parameter_summary: summary, parameters } = planning.getState().phase2;
    if (!container) return;
    const confirmations = $("surveyConfirmations");
    const extra = mandatoryConfirmations().filter(item => !FIELD_ORDER.some(field => field.name === item.item));
    confirmations.classList.toggle("hidden", !extra.length);
    confirmations.replaceChildren();
    for (const item of extra) {
      const label = document.createElement("label");
      label.className = "parameter-confirm";
      const input = document.createElement("input");
      input.type = "checkbox";
      input.dataset.surveyConfirmation = item.item;
      const title = item.item === "row_endpoints" ? "Review the inferred row ends on the map" :
        item.item === "excluded_obstacle_structures" ? "Review the excluded obstacles on the map" : item.action_required || item.item;
      label.title = [item.reason, item.action_required].filter(Boolean).join(" ");
      label.append(input, title);
      input.addEventListener("change", () => {
        planning.markEdited("phase2");
        renderPendingMission();
      });
      confirmations.append(label);
    }
    if (!runState?.currentRunId && runState?.geometryModel?.walls?.length) {
      container.innerHTML = '<label class="parameter-confirm"><input id="surveyConfirmLocalFile" type="checkbox">Confirm imported row ends, obstacles and headland for an offline plan</label>';
      $("surveyConfirmLocalFile").addEventListener("change", () => {
        planning.markEdited("phase2");
        renderPendingMission();
      });
      $("surveyResetOverridesBtn").disabled = true;
      return;
    }
    if (!runState?.currentRunId || !summary?.parameters) {
      container.innerHTML = `<div class="empty-state">Open an experiment with a parameter summary. Missing mandatory values will stay empty until entered.</div>`;
      $("surveyResetOverridesBtn").disabled = true;
      return;
    }
    const html = FIELD_ORDER.map(field => {
      const record = parameters[field.name] || {};
      const provenance = provenanceFor(record);
      const automatic = record.automatic_estimate;
      const saved = record.final_value;
      const current = record.value;
      const uncertainty = record.automatic_uncertainty;
      const notes = [record.automatic_source, record.notes, record.assumption_record?.why_not_estimated_automatically].filter(Boolean).join(" · ");
      const validation = record.validation_status || "";
      const automaticProvenance = record.automatic_provenance;
      const badge = `<span class="status-badge badge-${escapeHtml(provenance)}">${escapeHtml(provenance)}</span>`;
      const originalLabel = saved !== null && saved !== undefined ? `Saved value: ${JSON.stringify(saved)} ${field.units}` : "No saved final value";
      const estimateLabel = automatic !== null && automatic !== undefined
        ? `Automatic estimate: ${JSON.stringify(automatic)}${uncertainty !== null && uncertainty !== undefined ? ` ± ${JSON.stringify(uncertainty)}` : ""} ${field.units}`
        : "No automatic estimate";
      const valueInputs = field.coordinates
        ? `<div class="parameter-inputs coordinates"><label for="parameterInput-${field.name}-x">X (${escapeHtml(runState.geometryModel?.coordinate_frame || "odom")} m)<input id="parameterInput-${field.name}-x" type="number" step="0.01" value="${escapeHtml(fieldFromValue(current, true, "x"))}" aria-label="Lane 0 anchor X coordinate in odom metres" data-parameter="${field.name}" data-axis="x"></label>` +
          `<label for="parameterInput-${field.name}-y">Y (${escapeHtml(runState.geometryModel?.coordinate_frame || "odom")} m)<input id="parameterInput-${field.name}-y" type="number" step="0.01" value="${escapeHtml(fieldFromValue(current, true, "y"))}" aria-label="Lane 0 anchor Y coordinate in odom metres" data-parameter="${field.name}" data-axis="y"></label></div>`
        : `<div class="parameter-inputs"><label for="parameterInput-${field.name}">${escapeHtml(field.label)} (${escapeHtml(field.units)})<input id="parameterInput-${field.name}" type="number" min="${field.min}" max="${field.max}" step="${field.step}" value="${escapeHtml(fieldFromValue(current, false))}" aria-label="${escapeHtml(field.label)} in ${escapeHtml(field.units)}" data-parameter="${field.name}"${field.integer ? " inputmode=\"numeric\"" : ""}></label></div>`;
      const confirmationNeeded = reviewNeedsConfirmation(record, !valuesEqual(current ?? null, saved ?? null), field.name);
      const checked = record.confirmed ? " checked" : "";
      const confirmLabel = field.name === "headland_m" && confirmationNeeded
        ? "Confirm free turning space for the entered depth"
        : confirmationNeeded ? "Confirm this planning value" : "Reviewed";
      return `<article class="parameter-review-row" data-parameter="${field.name}" data-provenance="${escapeHtml(provenance)}">` +
        `<div class="parameter-review-head"><strong title="${escapeHtml(notes || field.label)}">${escapeHtml(field.label)}</strong>${badge}</div>` +
        `<details class="parameter-review-meta"><summary>Estimate details</summary><span>${escapeHtml(originalLabel)}</span><br><span>${escapeHtml(estimateLabel)}${automaticProvenance ? ` · ${escapeHtml(automaticProvenance)}` : ""}</span><br>` +
        `<span class="parameter-review-source">Source: ${escapeHtml(notes || "not recorded")} · ${escapeHtml(runState.geometryModel?.coordinate_frame || "odom")} · ${escapeHtml(validation || "validation status unavailable")}</span></details>` +
        valueInputs +
        `<label class="parameter-confirm" for="parameterConfirmed-${field.name}"><input id="parameterConfirmed-${field.name}" type="checkbox" data-confirm="${field.name}"${checked}><span>${confirmLabel}</span></label>` +
        `<p class="parameter-issue hidden" data-issue="${field.name}"></p></article>`;
    }).join("");
    container.innerHTML = html;
    container.querySelectorAll("input[data-parameter]").forEach(input => input.addEventListener("input", () => updateReviewedParameter(input.dataset.parameter)));
    container.querySelectorAll("input[data-confirm]").forEach(input => input.addEventListener("change", () => {
      planning.updateParameter("phase2", input.dataset.confirm, { confirmed: input.checked });
      renderPendingMission();
    }));
    if ($("surveyResetOverridesBtn")) $("surveyResetOverridesBtn").disabled = false;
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
    const { geometry, parameters: records } = planning.getState().phase2;
    const review = { parameters: {} };
    const blockers = [];
    for (const field of FIELD_ORDER) {
      const record = records[field.name] || {};
      const value = record.value ?? null;
      const original = record.final_value === undefined ? null : record.final_value;
      const changed = !valuesEqual(value, original);
      const confirmationRequired = reviewNeedsConfirmation(record, changed, field.name);
      const confirmed = record.confirmed === true;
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
    for (const checkbox of $("surveyConfirmations").querySelectorAll("input")) {
      review.confirmations ??= {};
      review.confirmations[checkbox.dataset.surveyConfirmation] = checkbox.checked;
      if (!checkbox.checked) blockers.push({ name: checkbox.dataset.surveyConfirmation, errors: ["Review and confirm this item."] });
    }
    const hasWalls = Array.isArray(geometry?.walls) && geometry.walls.length > 0;
    if (!hasWalls) blockers.push({ name: "field_geometry", errors: ["The run has no accepted crop-wall geometry. Its experimental proposal can be inspected, but cannot be replanned as an accepted mission."] });
    return { review, blockers };
  }

  function updateReviewGate() {
    const runState = window.GeoZigZagSurvey.getState();
    const gate = $("phase2ReviewGate");
    const localReview = $("surveyConfirmLocalFile");
    if (localReview) {
      state.lastGate = { ready: localReview.checked, blockers: [] };
      gate.className = `review-gate ${localReview.checked ? "ready" : "blocked"}`;
      gate.textContent = localReview.checked ? "Imported geometry ready for offline planning." :
        "Review the imported field and headland before generating.";
    } else if (!runState.currentRunId || !runState.parameterSummary?.parameters) {
      state.lastGate = { ready: false, blockers: ["Choose a processed run with a parameter summary."] };
      gate.className = "review-gate blocked";
      gate.textContent = state.lastGate.blockers[0];
      updateStepRail("review", state.recordingValidation?.valid ? ["source", "process"] : []);
    } else {
      const { blockers } = collectReview();
      state.lastGate = { ready: blockers.length === 0, blockers };
      if (blockers.length) {
        gate.className = "review-gate blocked";
        const fieldNames = blockers.map(item => item.name === "field_geometry" ? "accepted wall geometry" : item.name.replaceAll("_", " "));
        gate.innerHTML = `<strong>Mission generation is blocked.</strong> ${fieldNames.map(escapeHtml).join(" · ")}`;
        updateStepRail("review", ["source", "process"]);
      } else {
        gate.className = "review-gate ready";
        gate.innerHTML = "<strong>Parameters ready.</strong> All six required values are complete and valid.";
        updateStepRail("mission", ["source", "process", "review"]);
      }
    }
    window.dispatchEvent(new Event("geozigzag:phase2state"));
  }

  function renderPendingMission() {
    window.GeoZigZagSurvey.markMissionPending();
    renderWorkflowState();
  }

  function updateReviewedParameter(name) {
    const field = FIELD_ORDER.find(item => item.name === name);
    if (!field) return;
    const value = readParameterValue(field);
    const checkbox = $(`parameterConfirmed-${name}`);
    checkbox.checked = false;
    checkbox.nextElementSibling.textContent = name === "headland_m" ? "Confirm free turning space for the entered depth" : "Confirm this planning value";
    planning.updateParameter("phase2", name, { value, confirmed: false });
    const record = planning.getState().phase2.parameters[name];
    const badge = checkbox.closest("article").querySelector(".status-badge");
    const provenance = valuesEqual(value, record.final_value) ? provenanceFor(record) : "manual";
    badge.className = `status-badge badge-${provenance}`;
    badge.textContent = provenance === "manual" ? "Edited" : provenance;
    renderPendingMission();
  }

  async function generateMission() {
    if (state.planningBusy || !state.lastGate.ready) return;
    const localGeometryConfirmed = $("surveyConfirmLocalFile")?.checked === true;
    const { review, blockers } = localGeometryConfirmed ? { review: null, blockers: [] } : collectReview();
    if (blockers.length) {
      updateReviewGate();
      return;
    }
    state.planningBusy = true;
    updateStepRail("mission", ["source", "process", "review"]);
    let result;
    try {
      result = await window.GeoZigZagSurvey.replanSurvey(review, localGeometryConfirmed);
    } finally {
      state.planningBusy = false;
      renderWorkflowState();
    }
    if (result?.details?.blocking_parameters?.length) {
      const gate = $("phase2ReviewGate");
      gate.className = "review-gate blocked";
      gate.textContent = `Server validation blocked: ${result.details.blocking_parameters.join(", ")}`;
      state.lastGate = { ready: false, blockers: result.details.blocking_parameters };
      window.dispatchEvent(new Event("geozigzag:phase2state"));
    } else if (result?.error) {
      $("phase2ReviewGate").className = "review-gate blocked";
      $("phase2ReviewGate").textContent = result.error;
    }
    return result;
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
    if (link.dataset.blobUrl) {
      URL.revokeObjectURL(link.dataset.blobUrl);
      delete link.dataset.blobUrl;
    }
    const geographic = window.GeoZigZagSurvey.hasGeographicEvidence() && mission?.gnss_used === true &&
      Array.isArray(mission.waypoints_wgs84) && mission.waypoints_wgs84.length > 0;
    const waypoints = geographic ? mission.waypoints_wgs84 : mission?.waypoints;
    if (runState.pending || !window.GeoZigZagSurvey.canExportMission() || !waypoints?.length) {
      link.removeAttribute("href");
      link.setAttribute("aria-disabled", "true");
      link.setAttribute("tabindex", "-1");
      return;
    }
    const experimental = Boolean(runState.showExperimentalMission);
    const validationStatus = experimental ? "unvalidated_experimental_proposal" : (mission.validation_status || "reviewed_plan");
    const header = ["sequence", "x_m", "y_m", "yaw_rad", "action", "phase", "frame_id", "position_units", "yaw_units", "validation_status", "execution_authorized"];
    if (geographic) {
      header.splice(1, 2, "latitude", "longitude");
    }
    const frame = geographic ? "WGS84" : mission.frame_id || "odom";
    const rows = waypoints.map((point, index) => [
      point.sequence ?? index,
      geographic ? point.latitude : point.x_m,
      geographic ? point.longitude : point.y_m,
      point.yaw_rad,
      point.action || "drive",
      point.phase || "row",
      frame,
      geographic ? "deg" : "m",
      "rad",
      validationStatus,
      "false",
    ]);
    const csv = [header, ...rows].map(row => row.map(csvEscape).join(",")).join("\n") + "\n";
    const blob = new Blob([csv], { type: "text/csv;charset=utf-8" });
    const url = URL.createObjectURL(blob);
    link.dataset.blobUrl = url;
    link.href = url;
    link.download = `geozigzag_${geographic ? "wgs84" : "local"}_waypoints_${runState.currentRunId || "custom"}.csv`;
    link.setAttribute("aria-disabled", "false");
    link.removeAttribute("tabindex");
    updateStepRail("export", ["source", "process", "review", "mission"]);
  }

  function resetParameters() {
    const runState = window.GeoZigZagSurvey?.getState();
    if (!runState?.parameterSummary?.parameters) return;
    planning.resetPhase2Parameters();
    window.GeoZigZagSurvey.populateOverrideInputs();
    renderParameters();
    renderPendingMission();
  }

  function renderWorkflowState() {
    renderProposalWarning(window.GeoZigZagSurvey.getState());
    updateReviewGate();
    renderCsvLink();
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
    for (const id of ["surveyClearanceInput", "surveyStepInput", "surveyRobotKind", "surveyStartCorner"]) {
      $(id).addEventListener("input", () => {
        planning.markEdited("phase2");
        renderPendingMission();
      });
    }
  }

  async function onActivate() {
    if (state.hasActivated) return;
    state.hasActivated = true;
    updateStepRail("source");
    await Promise.all([loadRecordings(), loadRuns(), loadJobs()]);
  }

  window.GeoZigZagPhase2Workflow = {
    onActivate,
    generateMission,
    getGenerationState: () => ({ busy: state.planningBusy, ready: state.lastGate.ready }),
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
