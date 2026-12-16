/* Experimental Live Guided Field Acquisition controller (shadow mode). */
(() => {
  "use strict";

  const $ = id => document.getElementById(id);
  const IMPORT_CONTAINERS = ["phase2WorkflowRail", "phase2ImportSourceBody", "phase2ImportWorkflow"];
  const POLL_MS = 1000;

  const state = {
    capabilities: { enabled: false, pose_sources: [], ros2_available: false },
    activePanel: false,
    inputMode: "rosbag_replay",
    sessionId: null,
    sessionStatus: "IDLE",
    snapshot: null,
    recordingStatus: null,
    pollTimer: null,
    pollBusy: false,
    requestBusy: false,
  };

  function escapeHtml(value) {
    return String(value ?? "")
      .replaceAll("&", "&amp;")
      .replaceAll("<", "&lt;")
      .replaceAll(">", "&gt;")
      .replaceAll('"', "&quot;")
      .replaceAll("'", "&#39;");
  }

  async function requestJson(path, options = {}) {
    const response = await fetch(path, { cache: "no-store", ...options });
    let data = {};
    try { data = await response.json(); } catch (_) { data = {}; }
    if (!response.ok) {
      const error = new Error(data.error || `HTTP ${response.status}`);
      error.status = response.status;
      error.response = data;
      throw error;
    }
    return data;
  }

  function formatDuration(seconds) {
    if (!Number.isFinite(Number(seconds))) return "—";
    const s = Number(seconds);
    if (s < 60) return `${s.toFixed(1)} s`;
    const m = Math.floor(s / 60);
    return `${m}m ${Math.round(s - m * 60)}s`;
  }

  function populateRecordings(recordings) {
    const select = $("liveRecordingSelect");
    if (!select) return;
    const prev = select.value;
    const list = Array.isArray(recordings) ? recordings : [];
    if (!list.length) {
      select.innerHTML = `<option value="">No archived recordings found</option>`;
      return;
    }
    select.innerHTML = `<option value="">Select recording for 1× replay…</option>` + list.map(item =>
      `<option value="${escapeHtml(item.recording_id)}">${escapeHtml(item.name)} · ${escapeHtml(formatDuration(item.duration_s))}</option>`
    ).join("");
    if (prev && list.some(r => r.recording_id === prev)) {
      select.value = prev;
    } else if (!prev) {
      const preferred = list.find(r => /straight|roundtrip/i.test(String(r.name || r.recording_id || "")));
      if (preferred) select.value = preferred.recording_id;
    }
  }

  async function refreshRecordingsList() {
    try {
      const data = await requestJson("/api/phase2/recordings");
      populateRecordings(data.recordings || []);
    } catch (_) {
      /* Ignore transient lookup failure until user retries. */
    }
  }

  function populateCapabilities(caps) {
    state.capabilities = caps || { enabled: false };
    const card = $("phase2LiveSurvey");
    if (!card) return;
    if (!state.capabilities.enabled) {
      card.disabled = true;
      card.classList.add("future");
      return;
    }
    card.disabled = false;
    card.classList.remove("future");
    card.title = "Live guided acquisition and 1× replay (Experimental shadow mode)";
    const sub = card.querySelector("span");
    if (sub) sub.textContent = "Guided capture · beta";

    const poseSel = $("livePoseSourceSelect");
    if (poseSel && Array.isArray(state.capabilities.pose_sources) && state.capabilities.pose_sources.length) {
      const prev = poseSel.value;
      poseSel.innerHTML = state.capabilities.pose_sources.map(src =>
        `<option value="${escapeHtml(src.id)}">${escapeHtml(src.label)}</option>`
      ).join("");
      if (prev && state.capabilities.pose_sources.some(s => s.id === prev)) poseSel.value = prev;
    }

    const rosBtn = $("liveSourceRos2Btn");
    if (rosBtn) {
      rosBtn.title = state.capabilities.ros2_available
        ? "Subscribe read-only to live ROS 2 topics"
        : "ROS 2 rclpy runtime unavailable in this process; Rosbag replay 1× remains available";
    }
  }

  function setPanelActive(liveActive) {
    if (liveActive && !state.capabilities.enabled) return;
    state.activePanel = Boolean(liveActive);

    const importBtn = $("phase2ImportMode");
    const liveBtn = $("phase2LiveSurvey");
    if (importBtn) {
      importBtn.classList.toggle("selected", !state.activePanel);
      importBtn.setAttribute("aria-pressed", String(!state.activePanel));
    }
    if (liveBtn) {
      liveBtn.classList.toggle("selected", state.activePanel);
      liveBtn.setAttribute("aria-pressed", String(state.activePanel));
    }

    for (const id of IMPORT_CONTAINERS) {
      $(id)?.classList.toggle("hidden", state.activePanel);
    }
    $("liveAcquisitionPanel")?.classList.toggle("hidden", !state.activePanel);
    renderBanner(state.snapshot?.operator_recommendation || null);

    if (state.activePanel && (!$("liveRecordingSelect")?.options.length || $("liveRecordingSelect")?.options.length <= 1)) {
      const shared = window.GeoZigZagPhase2Workflow?.getState?.().recordings;
      if (Array.isArray(shared) && shared.length) populateRecordings(shared);
      else refreshRecordingsList();
    }
    window.dispatchEvent(new Event("geozigzag:phase2state"));
  }

  function setInputMode(mode) {
    state.inputMode = mode === "ros2_live" ? "ros2_live" : "rosbag_replay";
    const replay = state.inputMode === "rosbag_replay";
    $("liveSourceReplayBtn")?.classList.toggle("active", replay);
    $("liveSourceReplayBtn")?.setAttribute("aria-pressed", String(replay));
    $("liveSourceRos2Btn")?.classList.toggle("active", !replay);
    $("liveSourceRos2Btn")?.setAttribute("aria-pressed", String(!replay));
    $("liveReplayFields")?.classList.toggle("hidden", !replay);
    $("liveRos2Fields")?.classList.toggle("hidden", replay);
    updateControlButtons();
  }

  function readMetadataForm() {
    return {
      field_name: $("liveMetaField")?.value?.trim() || "",
      operator: $("liveMetaOperator")?.value?.trim() || "",
      crop: $("liveMetaCrop")?.value?.trim() || "",
      notes: $("liveMetaNotes")?.value?.trim() || "",
    };
  }

  function updateControlButtons() {
    const running = state.sessionStatus === "RUNNING";
    const paused = state.sessionStatus === "PAUSED";
    const active = running || paused;
    const isRos2 = state.inputMode === "ros2_live";

    if ($("liveStartBtn")) $("liveStartBtn").disabled = state.requestBusy || active;
    if ($("livePauseBtn")) {
      $("livePauseBtn").disabled = state.requestBusy || !active || isRos2;
      $("livePauseBtn").textContent = paused ? "Resume" : "Pause";
    }
    if ($("liveStopBtn")) $("liveStopBtn").disabled = state.requestBusy || !active;
    if ($("liveStopRecBtn")) {
      const recActive = Boolean(state.recordingStatus?.active);
      $("liveStopRecBtn").classList.toggle("hidden", !recActive && !state.recordingStatus?.path);
      $("liveStopRecBtn").disabled = state.requestBusy || !recActive;
    }
    if ($("liveRefreshRecsBtn")) {
      const showRef = Boolean(state.recordingStatus?.path && !state.recordingStatus?.active);
      $("liveRefreshRecsBtn").classList.toggle("hidden", !showRef);
    }
  }

  function renderBanner(rec) {
    const severity = rec?.severity || "neutral";
    const headline = rec?.headline || "Live survey shadow mode ready";
    const vpTag = rec?.viewpoint_first_active
      ? "Viewpoint first"
      : (rec?.recheck_after_orientation_change ? "Viewpoint checked" : "Shadow guide");
    const html = `<strong>${escapeHtml(vpTag)}:</strong> ${escapeHtml(headline)} <span>· ${escapeHtml(rec?.action_hint || rec?.detail || "")}</span>`;

    const metricBanner = $("liveMetricBanner");
    const geoBanner = $("liveGeoBanner");
    const showLocal = state.activePanel && !hasGeographicEvidence();
    const showGeo = state.activePanel && hasGeographicEvidence();

    if (metricBanner) {
      metricBanner.className = `live-metric-banner ${severity}${showLocal ? "" : " hidden"}`;
      if (showLocal) metricBanner.innerHTML = html;
      $("metricWorkspace")?.classList.toggle("live-banner-visible", showLocal);
    }
    if (geoBanner) {
      geoBanner.className = `live-map-banner ${severity}${showGeo ? "" : " hidden"}`;
      if (showGeo) geoBanner.innerHTML = html;
    }
  }

  function renderGuidance(snap) {
    const card = $("liveGuidanceCard");
    if (!card) return;
    if (!snap) {
      card.className = "survey-step live-guidance-card waiting";
      renderBanner(null);
      return;
    }
    const rec = snap.operator_recommendation || {};
    const p29 = snap.guidance || {};
    const sev = rec.severity || "neutral";
    card.className = `survey-step live-guidance-card ${sev}`;

    const badgeMap = {
      ok: "PATTERN READY",
      warn: rec.viewpoint_first_active ? "TURN CAMERA FIRST" : "NEEDS DATA",
      error: "CHECK SENSORS",
      neutral: "OBSERVING",
    };
    if ($("liveGuidanceBadge")) {
      $("liveGuidanceBadge").className = `live-action-pill ${sev}`;
      $("liveGuidanceBadge").textContent = badgeMap[sev] || "LIVE";
    }
    if ($("liveGuidanceCode")) {
      const p29Text = p29.status ? `Phase 2.9 v${p29.schema_version || "1.0"} · ${p29.status}` : "";
      $("liveGuidanceCode").textContent = p29Text;
    }
    if ($("liveGuidanceHeadline")) $("liveGuidanceHeadline").textContent = rec.headline || "Observing scene";
    if ($("liveGuidanceDetail")) {
      const hint = rec.action_hint && rec.action_hint !== rec.detail ? `${rec.detail || ""} ${rec.action_hint}` : (rec.detail || rec.action_hint || "");
      $("liveGuidanceDetail").textContent = hint.trim();
    }

    const deficitsEl = $("liveGuidanceDeficits");
    if (deficitsEl) {
      const chips = [];
      const defs = rec.deficits || {};
      if (rec.viewpoint_first_active) {
        chips.push(`<span class="live-deficit-chip priority">Rotate camera &ge;10&deg; toward rows before advancing</span>`);
      } else if (rec.recheck_after_orientation_change) {
        const deg = Number(rec.orientation_state?.orientation_change_deg ?? rec.orientation_state?.last_orientation_change_deg ?? 0);
        chips.push(`<span class="live-deficit-chip">Turn verified (${deg.toFixed(0)}&deg;) &amp; re-checked</span>`);
      }
      if (defs.common_span_m !== null && defs.common_span_m !== undefined && defs.minimum_common_span_m !== null && defs.minimum_common_span_m !== undefined) {
        chips.push(`<span class="live-deficit-chip">Overlap ${Number(defs.common_span_m).toFixed(2)} / ${Number(defs.minimum_common_span_m).toFixed(2)} m</span>`);
      }
      const lim = defs.limiting_walls || {};
      const limWalls = [...new Set([...(lim.latest_start || []), ...(lim.earliest_end || [])])];
      if (limWalls.length) {
        chips.push(`<span class="live-deficit-chip priority">Limiting rows: ${limWalls.map(i => `W${i} (Row ${Number(i) + 1})`).join(", ")}</span>`);
      }
      const gm = snap.geometry_model || {};
      const partial = snap.partial_estimates || snap.sparse_diagnostic || {};
      const dir = gm.row_direction_deg ?? partial.row_direction_deg;
      const spacing = gm.row_spacing_m ?? partial.row_spacing_m;
      if (dir !== null && dir !== undefined) chips.push(`<span class="live-deficit-chip">Angle ${Number(dir).toFixed(1)}&deg;</span>`);
      if (spacing !== null && spacing !== undefined) chips.push(`<span class="live-deficit-chip">Spacing ${Number(spacing).toFixed(2)} m</span>`);
      deficitsEl.innerHTML = chips.join("");
    }

    const checklistEl = $("liveChecklist");
    if (checklistEl && Array.isArray(rec.checklist)) {
      checklistEl.innerHTML = rec.checklist.map(item =>
        `<div class="live-check-item${item.satisfied ? " satisfied" : ""}">${item.satisfied ? "&#10003;" : "&#9675;"} <span>${escapeHtml(item.label)}</span></div>`
      ).join("");
    }

    renderBanner(rec);
  }

  function renderHealthAndTelemetry(snap) {
    const lightsWrap = $("liveHealthLights");
    const alertsWrap = $("liveAlertsBox");
    const teleEl = $("liveTelemetryStats");
    const diag = snap?.diagnostics;
    if (!diag) return;

    if (lightsWrap && diag.health_lights) {
      const order = [
        ["camera", "RGB-D Sync"],
        ["pose", "Robot Pose"],
        ["gnss", "GNSS / RTK"],
        ["processing", "Latency"],
      ];
      lightsWrap.innerHTML = order.map(([key, title]) => {
        const l = diag.health_lights[key] || { level: "neutral", label: "—", detail: "" };
        const lvl = l.level || l.status || "neutral";
        return `<div class="live-light ${escapeHtml(lvl)}"><span>${escapeHtml(title)}</span><strong>${escapeHtml(l.label)}</strong><small>${escapeHtml(l.detail)}</small></div>`;
      }).join("");
    }

    if (alertsWrap) {
      const alerts = Array.isArray(diag.alerts) ? diag.alerts : [];
      alertsWrap.classList.toggle("hidden", !alerts.length);
      alertsWrap.innerHTML = alerts.map(a =>
        `<div class="live-alert-item ${escapeHtml(a.severity)}">${escapeHtml(a.message)}</div>`
      ).join("");
    }

    if (teleEl) {
      const st = diag.streams || {};
      const sync = diag.sync || {};
      const loc = diag.localization || {};
      const proc = diag.processing || {};
      const e2e = proc.end_to_end_latency_ms || {};
      const fit = proc.geometry_fit_ms || {};
      const cad = proc.actual_update_interval_s || {};
      teleEl.innerHTML =
        `<div><strong>Streams:</strong> RGB ${(st.rgb?.hz ?? 0).toFixed(1)} Hz · Depth ${(st.depth?.hz ?? 0).toFixed(1)} Hz · Pose ${(st.pose?.hz ?? 0).toFixed(1)} Hz · GNSS ${(st.gnss?.hz ?? 0).toFixed(1)} Hz</div>` +
        `<div><strong>Sync &amp; frames:</strong> ${sync.processed_frames ?? 0}/${sync.paired_frames ?? 0} processed · dropped queue ${proc.dropped_backpressure_pairs ?? 0} · max delta ${sync.max_abs_sync_ms ?? 0} ms · pose miss ${sync.pose_unavailable ?? 0} · obs ${snap.retained_observations ?? 0}</div>` +
        `<div><strong>Localization:</strong> ${escapeHtml(loc.source_id || snap.pose_source || "auto")} · travel ${(loc.travel_m ?? 0).toFixed(2)} m · jumps ${loc.jump_count ?? 0} · RTK ${escapeHtml(loc.gnss_tier || "none")}</div>` +
        `<div><strong>Resources &amp; latency:</strong> Frame E2E p50/p95 ${e2e.p50 ?? "—"} / ${e2e.p95 ?? "—"} ms · Fit p95 ${fit.p95 ?? "—"} ms · Update p50 ${cad.p50 ?? "—"} s (+1.0s UI poll) · RSS ${proc.peak_rss_mb ?? "—"} MB · CPU ${proc.cpu_pct ?? "—"}%</div>`;
    }
  }

  function renderSessionResponse(data) {
    state.sessionId = data.session_id || state.sessionId;
    state.sessionStatus = data.status || "UNKNOWN";
    state.recordingStatus = data.recording || null;
    state.snapshot = data.snapshot || state.snapshot;

    const statusEl = $("liveSessionStatus");
    if (statusEl) {
      const elapsed = state.snapshot?.diagnostics?.session_elapsed_s;
      const timeStr = Number.isFinite(elapsed) ? ` · ${elapsed.toFixed(1)} s` : "";
      const errStr = data.source_error ? ` · Error: ${data.source_error}` : "";
      statusEl.textContent = `Session ${state.sessionStatus}${timeStr} (${state.snapshot?.pose_source || data.pose_source || "auto"})${errStr}`;
      statusEl.className = `inline-status process-hint ${data.source_error ? "err" : (state.sessionStatus === "RUNNING" ? "ok" : "")}`.trim();
    }

    const recStateEl = $("liveRecordState");
    if (recStateEl) {
      if (state.recordingStatus?.active) {
        recStateEl.textContent = `Recording active -> ${state.recordingStatus.path}`;
        recStateEl.className = "inline-status ok";
      } else if (state.recordingStatus?.path) {
        recStateEl.textContent = `Saved recording (${state.recordingStatus.validated ? "integrity OK" : "check integrity"}) -> ${state.recordingStatus.path}`;
        recStateEl.className = `inline-status ${state.recordingStatus.validated ? "ok" : "err"}`;
      } else {
        recStateEl.textContent = "Manual bag recording inactive.";
        recStateEl.className = "inline-status";
      }
    }

    renderGuidance(state.snapshot);
    renderHealthAndTelemetry(state.snapshot);
    updateControlButtons();
    window.dispatchEvent(new Event("geozigzag:phase2state"));
  }

  function stopPolling() {
    if (state.pollTimer) {
      clearInterval(state.pollTimer);
      state.pollTimer = null;
    }
  }

  async function pollOnce() {
    if (!state.sessionId || state.pollBusy) return;
    state.pollBusy = true;
    try {
      const data = await requestJson(`/api/phase2/live/sessions/${encodeURIComponent(state.sessionId)}`);
      renderSessionResponse(data);
      if (!["RUNNING", "PAUSED"].includes(data.status)) {
        stopPolling();
      }
    } catch (err) {
      const statusEl = $("liveSessionStatus");
      if (statusEl) {
        statusEl.textContent = `Live polling error: ${err.message}`;
        statusEl.className = "inline-status process-hint err";
      }
    } finally {
      state.pollBusy = false;
    }
  }

  function startPolling() {
    stopPolling();
    state.pollTimer = setInterval(pollOnce, POLL_MS);
  }

  async function startSession() {
    if (state.requestBusy) return;
    const isReplay = state.inputMode === "rosbag_replay";
    const recordingId = $("liveRecordingSelect")?.value || "";
    if (isReplay && !recordingId) {
      const st = $("liveSessionStatus");
      if (st) {
        st.textContent = "Choose an archived recording before starting 1× replay.";
        st.className = "inline-status process-hint err";
      }
      return;
    }
    state.requestBusy = true;
    updateControlButtons();
    try {
      const payload = {
        mode: state.inputMode,
        pose_source: $("livePoseSourceSelect")?.value || "auto",
        update_interval_s: Number($("liveUpdateInterval")?.value || 1.5),
        metadata: readMetadataForm(),
      };
      if (isReplay) {
        payload.recording_id = recordingId;
        payload.playback_rate = Number($("livePlaybackRate")?.value || 1.0);
      } else {
        payload.record_bag = Boolean($("liveRecordBagCheck")?.checked);
        const recName = $("liveRecordNameInput")?.value?.trim();
        if (recName) payload.record_name = recName;
      }
      const data = await requestJson("/api/phase2/live/sessions", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      renderSessionResponse(data);
      startPolling();
    } catch (err) {
      const st = $("liveSessionStatus");
      if (st) {
        st.textContent = err.message || "Could not start live session.";
        st.className = "inline-status process-hint err";
      }
    } finally {
      state.requestBusy = false;
      updateControlButtons();
    }
  }

  async function controlSession(action) {
    if (!state.sessionId || state.requestBusy) return;
    state.requestBusy = true;
    updateControlButtons();
    try {
      const data = await requestJson(`/api/phase2/live/sessions/${encodeURIComponent(state.sessionId)}/control`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ action }),
      });
      renderSessionResponse(data);
      if (action === "stop" || !["RUNNING", "PAUSED"].includes(data.status)) stopPolling();
    } catch (err) {
      const st = $("liveSessionStatus");
      if (st) {
        st.textContent = `Control failed: ${err.message}`;
        st.className = "inline-status process-hint err";
      }
    } finally {
      state.requestBusy = false;
      updateControlButtons();
    }
  }

  async function saveMetadata() {
    const metaStatus = $("liveMetaStatus");
    if (!state.sessionId) {
      if (metaStatus) metaStatus.textContent = "Metadata will be attached when the session starts.";
      return;
    }
    try {
      await requestJson(`/api/phase2/live/sessions/${encodeURIComponent(state.sessionId)}/metadata`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ metadata: readMetadataForm() }),
      });
      if (metaStatus) {
        metaStatus.textContent = "Metadata saved.";
        metaStatus.className = "inline-status ok";
      }
    } catch (err) {
      if (metaStatus) {
        metaStatus.textContent = err.message;
        metaStatus.className = "inline-status err";
      }
    }
  }

  function hasGeographicEvidence() {
    return Boolean(state.activePanel && state.snapshot?.geographic_preview?.valid);
  }

  function hasLocalEvidence() {
    return Boolean(state.activePanel && !hasGeographicEvidence());
  }

  function getVisualState() {
    if (!state.activePanel) return null;
    const s = state.snapshot;
    if (!s) {
      return {
        emptyMessage: "Start a 1× replay or connect live ROS 2 topics to see progressive rows and robot pose",
        observation_points_xy: [],
        trajectory_xy: [],
        display_walls: [],
        observed_extent_xy: [],
        robot_pose_odom: null,
        limiting_walls: [],
        geographic_preview: null,
      };
    }
    const defs = s.operator_recommendation?.deficits || {};
    const lim = defs.limiting_walls || {};
    const limiting = [...new Set([...(lim.latest_start || []), ...(lim.earliest_end || [])])];
    return {
      emptyMessage: s.operator_recommendation?.headline || "Observing live RGB-D stream...",
      observation_points_xy: s.observation_points_xy || [],
      trajectory_xy: s.trajectory_xy || [],
      display_walls: s.display_walls || [],
      display_walls_source: s.display_walls_source || "none",
      observed_extent_xy: s.partial_estimates?.observed_extent_xy || [],
      robot_pose_odom: s.robot_pose_odom || null,
      limiting_walls: limiting,
      geographic_preview: s.geographic_preview || null,
      geometry_model: s.geometry_model || null,
    };
  }

  function drawLeafletOverlay(layerGroup) {
    if (!hasGeographicEvidence() || !layerGroup || typeof L === "undefined") return false;
    const geo = state.snapshot.geographic_preview;
    const validPt = p => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite);
    if (Array.isArray(geo.trajectory_wgs84) && geo.trajectory_wgs84.length >= 2) {
      L.polyline(geo.trajectory_wgs84.filter(validPt), { color: "#e2e8f0", weight: 2.5, dashArray: "4 4" }).addTo(layerGroup);
    }
    for (const w of geo.walls_wgs84 || []) {
      if (validPt(w.start_wgs84) && validPt(w.end_wgs84)) {
        L.polyline([w.start_wgs84, w.end_wgs84], { color: "#f87171", weight: 3.5 }).addTo(layerGroup);
      }
    }
    if (validPt(geo.robot_pose_wgs84)) {
      L.circleMarker(geo.robot_pose_wgs84, {
        radius: 6, color: "#14532d", fillColor: "#22c55e", fillOpacity: 1, weight: 2,
      }).bindTooltip("Live robot pose (RTK preview)").addTo(layerGroup);
    }
    return true;
  }

  async function init() {
    $("phase2ImportMode")?.addEventListener("click", () => setPanelActive(false));
    $("phase2LiveSurvey")?.addEventListener("click", () => setPanelActive(true));
    $("liveSourceReplayBtn")?.addEventListener("click", () => setInputMode("rosbag_replay"));
    $("liveSourceRos2Btn")?.addEventListener("click", () => setInputMode("ros2_live"));
    $("liveStartBtn")?.addEventListener("click", startSession);
    $("livePauseBtn")?.addEventListener("click", () => {
      controlSession(state.sessionStatus === "PAUSED" ? "resume" : "pause");
    });
    $("liveStopBtn")?.addEventListener("click", () => controlSession("stop"));
    $("liveStopRecBtn")?.addEventListener("click", () => controlSession("stop_recording"));
    $("liveSaveMetaBtn")?.addEventListener("click", saveMetadata);
    $("liveRefreshRecsBtn")?.addEventListener("click", async () => {
      await Promise.all([refreshRecordingsList(), window.GeoZigZagPhase2Workflow?.loadRecordings?.()]);
    });

    try {
      const caps = await requestJson("/api/phase2/live/capabilities");
      populateCapabilities(caps);
    } catch (_) {
      populateCapabilities({ enabled: false });
    }
    updateControlButtons();
  }

  window.GeoZigZagLive = {
    isEnabled: () => Boolean(state.capabilities.enabled),
    isActivePanel: () => Boolean(state.capabilities.enabled && state.activePanel),
    hasLocalEvidence,
    hasGeographicEvidence,
    getVisualState,
    drawLeafletOverlay,
    setPanelActive,
    syncRecordings: populateRecordings,
    getSessionState: () => ({ ...state }),
  };

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
})();
