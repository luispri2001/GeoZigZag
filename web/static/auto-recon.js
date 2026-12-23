(function (global) {
  "use strict";

  const POLL_MS = 900;

  function $(id) {
    return document.getElementById(id);
  }

  function escapeHtml(value) {
    return String(value ?? "")
      .replaceAll("&", "&amp;")
      .replaceAll("<", "&lt;")
      .replaceAll(">", "&gt;")
      .replaceAll('"', "&quot;");
  }

  async function apiJson(url, options = {}) {
    const response = await fetch(url, {
      headers: options.body ? { "Content-Type": "application/json", ...(options.headers || {}) } : (options.headers || {}),
      ...options,
    });
    const text = await response.text();
    let payload = {};
    try {
      payload = text ? JSON.parse(text) : {};
    } catch (_err) {
      payload = { error: text || `HTTP ${response.status}` };
    }
    if (!response.ok) {
      throw new Error(payload.error || `Request failed (${response.status})`);
    }
    return payload;
  }

  const state = {
    active: false,
    hooks: null,
    robot: null,
    sessions: [],
    sessionId: null,
    session: null,
    geometry: null,
    mission: null,
    execution: null,
    editedPitches: null,
    planDirty: false,
    disabledAisles: new Set(),
    busyPlan: false,
    pollTimer: null,
    fittedKey: null,
  };

  function setStepStates() {
    const list = document.querySelectorAll("#autoReconPanel [data-ar-step]");
    const connected = Boolean(state.robot && state.robot.connected);
    const hasGeo = Boolean(state.geometry);
    const hasMission = Boolean(state.mission);
    const execDone = Boolean(state.execution && state.execution.status === "completed");
    let current = "connect";
    if (execDone || (state.execution && state.execution.running)) current = "execute";
    else if (hasMission) current = "execute";
    else if (hasGeo) current = "review";
    else if (state.session && state.session.running) current = "recon";
    else if (connected) current = "recon";

    const doneMap = {
      connect: connected,
      recon: hasGeo,
      review: hasMission,
      plan: hasMission,
      execute: execDone,
    };
    list.forEach(item => {
      const key = item.dataset.arStep;
      item.classList.toggle("active", key === current);
      item.classList.toggle("done", Boolean(doneMap[key]) && key !== current);
    });
  }

  function renderRobotStatus() {
    const r = state.robot;
    const statusEl = $("arRobotStatus");
    const badgesEl = $("arSensorBadges");
    if (!statusEl || !badgesEl) return;
    if (!r) {
      statusEl.textContent = "Not connected. Configure namespace/domain and click Connect robot.";
      statusEl.className = "job-status";
      badgesEl.innerHTML = "";
      return;
    }
    const sensors = r.sensors || {};
    const pills = [
      ["GNSS fix", sensors.gnss_fix],
      ["IMU", sensors.imu],
      ["RGB-D", sensors.rgbd],
      ["Odom", sensors.odom],
      ["cmd_vel", sensors.cmd_vel],
      ["Nav2 /fromLL", r.nav2_ready],
    ];
    badgesEl.innerHTML = pills
      .map(
        ([label, ok]) =>
          `<span class="ar-pill ${ok ? "ok" : "warn"}">${escapeHtml(label)}: ${ok ? "OK" : "OFF"}</span>`
      )
      .join("");
    const fixText =
      Array.isArray(r.robot_pose_wgs84) && r.robot_pose_wgs84.length === 2
        ? ` · GPS ${r.robot_pose_wgs84[0].toFixed(6)}, ${r.robot_pose_wgs84[1].toFixed(6)}`
        : "";
    statusEl.textContent = `${r.message || (r.connected ? "Connected." : "Disconnected.")}${fixText}`;
    statusEl.className = `job-status ${r.connected ? "ok" : "err"}`;
  }

  function renderSessionList() {
    const select = $("arSessionSelect");
    if (!select) return;
    const prev = state.sessionId || "";
    const options = ['<option value="">— Select or start a session —</option>'];
    for (const s of state.sessions) {
      const label = `${s.session_id} (${s.status}${s.rows ? `, ${s.rows} rows` : ""})`;
      options.push(`<option value="${escapeHtml(s.session_id)}">${escapeHtml(label)}</option>`);
    }
    select.innerHTML = options.join("");
    if (prev && state.sessions.some(s => s.session_id === prev)) {
      select.value = prev;
    }
  }

  function renderReconProgress() {
    const statusEl = $("arReconStatus");
    const barEl = $("arReconBar");
    const startBtn = $("arStartReconBtn");
    const cancelBtn = $("arCancelReconBtn");
    if (!statusEl || !barEl || !startBtn || !cancelBtn) return;

    const sess = state.session;
    const running = Boolean(sess && sess.running);
    const execRunning = Boolean(state.execution && state.execution.running);
    startBtn.disabled = running || execRunning;
    cancelBtn.disabled = !running;

    if (!sess) {
      statusEl.textContent = "Ready to start adaptive headland reconnaissance.";
      statusEl.className = "job-status";
      barEl.style.width = "0%";
      return;
    }
    const prog = sess.progress || {};
    const obs = Number(prog.observations ?? sess.geometry?.observations ?? 0);
    const maxViews = Number(prog.max_views ?? sess.meta?.max_views ?? 44);
    const travel = Number(prog.travel_m ?? sess.geometry?.travel_m ?? 0);
    const rows = Number(prog.detected_rows_count ?? sess.geometry?.total_rows ?? 0);
    const bilateral = Number(prog.bilateral_rows_count ?? sess.geometry?.bilateral_rows ?? 0);
    const pct =
      sess.status === "completed"
        ? 100
        : Math.max(running ? 8 : 0, Math.min(95, Math.round((obs / Math.max(1, maxViews)) * 100)));
    barEl.style.width = `${pct}%`;

    const summary = `Status: ${sess.status} · Views: ${obs} · Travel: ${travel.toFixed(2)} m · Rows: ${rows} (bilateral ${bilateral})`;
    statusEl.textContent = sess.reason ? `${summary} — ${sess.reason}` : summary;
    statusEl.className =
      sess.status === "completed"
        ? "job-status ok"
        : sess.status === "failed"
        ? "job-status err"
        : sess.status === "cancelled"
        ? "job-status warn"
        : "job-status";
  }

  function syncGeometryInputsFromState(geo, { resetEdits = false } = {}) {
    if (!geo) return;
    if ($("arDirectionDeg")) $("arDirectionDeg").value = Number(geo.row_direction_deg).toFixed(2);
    if ($("arRowLengthM")) $("arRowLengthM").value = Number(geo.row_length_m).toFixed(2);
    if (resetEdits || !state.editedPitches || state.editedPitches.length !== geo.pitches_m.length) {
      state.editedPitches = geo.pitches_m.map(v => Number(v));
      state.disabledAisles = new Set(
        (geo.aisles || []).filter(a => !a.enabled).map(a => Number(a.aisle_index))
      );
    }
    renderAislesTable();
  }

  function renderAislesTable() {
    const container = $("arAislesTable");
    const restoreBtn = $("arRestoreDetectedBtn");
    const planBtn = $("arGeneratePlanBtn");
    if (!container) return;
    const geo = state.geometry;
    if (!geo || !Array.isArray(geo.aisles) || !geo.aisles.length) {
      container.innerHTML =
        '<div class="empty-state">Complete automatic reconnaissance to inspect and edit reconstructed crop rows and variable spacings.</div>';
      if (restoreBtn) restoreBtn.disabled = true;
      if (planBtn) planBtn.disabled = true;
      return;
    }
    if (restoreBtn) restoreBtn.disabled = false;
    if (planBtn) planBtn.disabled = state.busyPlan || Boolean(state.session && state.session.running);

    const clearance = Number($("arClearanceM")?.value || 0.3);
    const pitches = state.editedPitches || geo.pitches_m;
    const rowsHtml = geo.aisles
      .map((aisle, idx) => {
        const pitchVal = Number(pitches[idx] ?? aisle.width_m);
        const wallClear = 0.5 * pitchVal - clearance;
        const navigable = wallClear >= 0.06;
        const checked = navigable && !state.disabledAisles.has(idx);
        const detWidth = Number(geo.detected?.aisles?.[idx]?.width_m ?? aisle.width_m);
        return `
          <div class="ar-aisle-row" data-aisle-idx="${idx}">
            <label class="ar-aisle-check">
              <input type="checkbox" class="ar-aisle-toggle" data-aisle-idx="${idx}" aria-label="Include aisle ${idx + 1}" ${checked ? "checked" : ""} ${navigable ? "" : "disabled"}>
              <span>Aisle ${idx + 1}</span>
            </label>
            <div class="ar-aisle-pitch">
              <label for="arPitch_${idx}" class="sr-only">Aisle ${idx + 1} spacing (m)</label>
              <input id="arPitch_${idx}" class="ar-pitch-input" data-aisle-idx="${idx}" type="number" min="0.30" max="10.0" step="0.01" value="${pitchVal.toFixed(2)}" aria-label="Aisle ${idx + 1} spacing in metres">
              <span class="ar-aisle-meta">m · clr ${(wallClear * 100).toFixed(0)} cm (det ${detWidth.toFixed(2)} m)</span>
            </div>
          </div>`;
      })
      .join("");
    container.innerHTML = rowsHtml;

    container.querySelectorAll(".ar-pitch-input").forEach(input => {
      input.addEventListener("input", invalidateMission);
      input.addEventListener("change", () => {
        const idx = Number(input.dataset.aisleIdx);
        const val = Number(input.value);
        if (Number.isFinite(val) && val >= 0.3) {
          state.editedPitches[idx] = val;
          renderAislesTable();
        }
      });
    });
    container.querySelectorAll(".ar-aisle-toggle").forEach(box => {
      box.addEventListener("change", invalidateMission);
      box.addEventListener("change", () => {
        const idx = Number(box.dataset.aisleIdx);
        if (box.checked) state.disabledAisles.delete(idx);
        else state.disabledAisles.add(idx);
      });
    });
  }

  function collectPlanRequest() {
    const geo = state.geometry;
    const dirVal = Number($("arDirectionDeg")?.value);
    const lenVal = Number($("arRowLengthM")?.value);
    const edits = {};
    if (Number.isFinite(dirVal)) edits.row_direction_deg = dirVal;
    if (Number.isFinite(lenVal) && lenVal >= 0.5) edits.row_length_m = lenVal;
    if (Array.isArray(state.editedPitches) && state.editedPitches.length) {
      edits.pitches_m = state.editedPitches.map(Number);
    }
    if (state.disabledAisles.size > 0) {
      edits.disabled_aisles = [...state.disabledAisles].sort((a, b) => a - b);
    }
    return {
      edits,
      point_spacing_m: Number($("arPointSpacingM")?.value || 0.5),
      headland_m: Number($("arHeadlandM")?.value || 1.15),
      clearance_m: Number($("arClearanceM")?.value || 0.3),
      row_exit_margin_m: Number($("arExitMarginM")?.value || 0.85),
      robot_kind: $("arRobotKind")?.value || "skid_steer",
      start_corner: $("arStartCorner")?.value || "auto",
      _baseRows: geo ? geo.total_rows : 0,
    };
  }

  function renderExportsAndExecution() {
    const linksEl = $("arExportLinks");
    const execBtn = $("arExecuteBtn");
    const cancelExecBtn = $("arCancelExecBtn");
    const execStatusEl = $("arExecStatus");
    const execBarEl = $("arExecBar");
    if (!linksEl || !execBtn || !cancelExecBtn || !execStatusEl || !execBarEl) return;

    const m = state.mission;
    if (m && m.export_urls) {
      const labels = {
        "waypoints.yaml": "ROS YAML",
        "waypoints.csv": "GPS CSV",
        "route.geojson": "GeoJSON",
        "mission.waypoints": "ArduPilot WPL",
      };
      linksEl.innerHTML = Object.entries(m.export_urls)
        .map(
          ([fname, url]) =>
            `<a class="download" href="${escapeHtml(url)}" download="${escapeHtml(fname)}">${escapeHtml(labels[fname] || fname)}</a>`
        )
        .join("");
      linksEl.classList.remove("hidden");
    } else {
      linksEl.innerHTML = "";
      linksEl.classList.add("hidden");
    }

    const ex = state.execution;
    const execRunning = Boolean(ex && ex.running);
    const reconRunning = Boolean(state.session && state.session.running);
    execBtn.disabled = state.busyPlan || !m || execRunning || reconRunning;
    cancelExecBtn.disabled = !execRunning;

    if (!ex || ex.status === "idle") {
      execStatusEl.textContent = m
        ? "GPS mission ready. Click Send & execute GPS mission to dispatch via Nav2 (/fromLL + followWaypoints)."
        : "Generate the WGS84 GPS mission in Step 4 to enable robot execution.";
      execStatusEl.className = "job-status";
      execBarEl.style.width = "0%";
      return;
    }

    const total = Number(ex.total_waypoints || 0);
    const done = Number(ex.status === "completed" ? total : (ex.completed_goals ?? ex.current_waypoint ?? 0));
    const pct = ex.status === "completed" ? 100 : total > 0 ? Math.min(98, Math.round((done / total) * 100)) : (execRunning ? 10 : 0);
    execBarEl.style.width = `${pct}%`;
    const elapsed = Number(ex.elapsed_wall_s || 0);
    execStatusEl.textContent = `Nav2 GPS: ${ex.status} · Goals: ${done}/${total || "?"} · ${elapsed.toFixed(1)} s${ex.reason ? ` — ${ex.reason}` : ""}`;
    execStatusEl.className =
      ex.status === "completed"
        ? "job-status ok"
        : ex.status === "failed"
        ? "job-status err"
        : ex.status === "cancelled"
        ? "job-status warn"
        : "job-status";
  }

  function renderMapOverlay({ fit = false } = {}) {
    if (!state.hooks || !state.hooks.layer) return;
    const layer = state.hooks.layer;
    layer.clearLayers();
    if (!state.active) return;

    const Lref = global.L;
    if (!Lref) return;
    const bounds = Lref.latLngBounds([]);

    // 1. Live progress or completed reconnaissance views
    const prog = state.session?.progress;
    const geo = state.mission?.geometry || state.geometry;
    const views = geo?.views_wgs84 || prog?.views_wgs84 || [];
    if (views.length >= 2) {
      Lref.polyline(views, { color: "#475569", weight: 2, dashArray: "4 4", opacity: 0.85 }).addTo(layer);
    }
    for (const pt of views) {
      bounds.extend(pt);
      Lref.circleMarker(pt, { radius: 3.5, color: "#334155", fillColor: "#94a3b8", fillOpacity: 0.9, weight: 1 }).addTo(layer);
    }

    // 2. Live rows during active recon (before final geometry)
    if (!geo && Array.isArray(prog?.current_rows_wgs84)) {
      for (const seg of prog.current_rows_wgs84) {
        Lref.polyline(seg, { color: "#16a34a", weight: 3, dashArray: "6 4", opacity: 0.85 }).addTo(layer);
        seg.forEach(p => bounds.extend(p));
      }
    }

    // 3. Reconstructed field polygon, crop rows, and variable aisles
    if (geo) {
      if (Array.isArray(geo.polygon_wgs84) && geo.polygon_wgs84.length >= 3) {
        Lref.polygon(geo.polygon_wgs84, {
          color: "#3a7d44",
          weight: 1.5,
          dashArray: "6 5",
          fillColor: "#3a7d44",
          fillOpacity: 0.07,
        }).addTo(layer);
        geo.polygon_wgs84.forEach(p => bounds.extend(p));
      }
      for (const row of geo.rows || []) {
        if (Array.isArray(row.endpoints_wgs84) && row.endpoints_wgs84.length === 2) {
          Lref.polyline(row.endpoints_wgs84, { color: "#15803d", weight: 4, opacity: 0.9 })
            .bindTooltip(`Crop row ${row.row_index + 1}`, { sticky: true })
            .addTo(layer);
          row.endpoints_wgs84.forEach(p => bounds.extend(p));
        }
      }
      for (const aisle of geo.aisles || []) {
        if (Array.isArray(aisle.centerline_wgs84) && aisle.centerline_wgs84.length === 2) {
          Lref.polyline(aisle.centerline_wgs84, {
            color: aisle.enabled ? "#0284c7" : "#94a3b8",
            weight: aisle.enabled ? 2.5 : 1.5,
            dashArray: "5 5",
            opacity: 0.85,
          })
            .bindTooltip(`Aisle ${aisle.aisle_index + 1} · ${Number(aisle.width_m).toFixed(2)} m`, { sticky: true })
            .addTo(layer);
          aisle.centerline_wgs84.forEach(p => bounds.extend(p));
        }
      }
    }

    // 4. Generated WGS84 GeoZigZag mission (row legs + headland turns + start/end markers)
    const cov = state.mission?.coverage;
    if (cov) {
      for (const rowPath of cov.row_paths || []) {
        Lref.polyline(rowPath, { color: "#059669", weight: 3.5, opacity: 0.95 }).addTo(layer);
        rowPath.forEach(p => bounds.extend(p));
      }
      for (const hlPath of cov.headland_paths || []) {
        Lref.polyline(hlPath, { color: "#d97706", weight: 3, dashArray: "5 4", opacity: 0.95 }).addTo(layer);
        hlPath.forEach(p => bounds.extend(p));
      }
      const wps = cov.waypoints || [];
      if (wps.length >= 2) {
        const first = [wps[0].latitude, wps[0].longitude];
        const last = [wps[wps.length - 1].latitude, wps[wps.length - 1].longitude];
        Lref.circleMarker(first, { radius: 6, color: "#065f46", fillColor: "#10b981", fillOpacity: 1, weight: 2 })
          .bindTooltip("Mission start (WP 1)")
          .addTo(layer);
        Lref.circleMarker(last, { radius: 6, color: "#9a3412", fillColor: "#f97316", fillOpacity: 1, weight: 2 })
          .bindTooltip(`Mission end (WP ${wps.length})`)
          .addTo(layer);
      }
    }

    // 5. Live Nav2 execution trace
    const trace = state.execution?.trace_wgs84 || [];
    if (trace.length >= 2) {
      Lref.polyline(trace, { color: "#2563eb", weight: 4, opacity: 0.95 }).addTo(layer);
      trace.forEach(p => bounds.extend(p));
    }

    // 6. Live robot GPS marker (latest among execution, active recon, completed recon, or robot probe)
    const robotPt =
      state.execution?.robot_pose_wgs84 ||
      (trace.length ? trace[trace.length - 1] : null) ||
      prog?.live_pose_wgs84 ||
      geo?.robot_pose_wgs84 ||
      state.robot?.robot_pose_wgs84;
    if (Array.isArray(robotPt) && robotPt.length === 2) {
      bounds.extend(robotPt);
      Lref.circleMarker(robotPt, {
        radius: 7,
        color: "#ffffff",
        fillColor: "#1d4ed8",
        fillOpacity: 1,
        weight: 2.5,
      })
        .bindTooltip("Wildboar robot (live GPS)")
        .addTo(layer);
    }

    const fitKey = `${state.sessionId || "none"}:${geo ? "geo" : "nogeo"}:${cov ? "cov" : "nocov"}:${robotPt ? "r" : "nr"}`;
    if (bounds.isValid() && (fit || state.fittedKey !== fitKey)) {
      state.fittedKey = fitKey;
      if (state.hooks.fitBounds) state.hooks.fitBounds(bounds);
    }
  }

  function renderAll({ fit = false } = {}) {
    renderRobotStatus();
    renderSessionList();
    renderReconProgress();
    renderAislesTable();
    renderExportsAndExecution();
    setStepStates();
    renderMapOverlay({ fit });
    if (state.hooks && state.hooks.onStateChange) state.hooks.onStateChange(getPublicState());
  }

  function stopPolling() {
    if (state.pollTimer) {
      clearInterval(state.pollTimer);
      state.pollTimer = null;
    }
  }

  function ensurePolling() {
    const needPoll = Boolean(
      (state.session && state.session.running) || (state.execution && state.execution.running)
    );
    if (!needPoll) {
      stopPolling();
      return;
    }
    if (!state.pollTimer) {
      state.pollTimer = setInterval(() => {
        if (state.sessionId) refreshSession(state.sessionId).catch(() => {});
      }, POLL_MS);
    }
  }

  async function connectRobot() {
    const btn = $("arConnectBtn");
    if (btn) btn.disabled = true;
    try {
      const payload = {
        robot_ns: ($("arRobotNs")?.value || "/wildboar_sim").trim(),
        ros_domain_id: Number($("arRosDomain")?.value ?? 221),
        use_sim_time: Boolean($("arUseSimTime")?.checked),
      };
      state.robot = await apiJson("/api/auto-recon/robot/connect", {
        method: "POST",
        body: JSON.stringify(payload),
      });
      renderAll({ fit: !state.geometry });
    } catch (err) {
      state.robot = {
        connected: false,
        message: err.message,
        sensors: {},
        nav2_ready: false,
      };
      renderAll();
    } finally {
      if (btn) btn.disabled = false;
    }
  }

  async function refreshSessionList() {
    try {
      const data = await apiJson("/api/auto-recon/sessions");
      state.sessions = data.sessions || [];
      renderSessionList();
    } catch (_err) {
      // Ignore transient errors while server starts.
    }
  }

  async function refreshSession(sessionId, { resetEdits = false, fit = false } = {}) {
    const data = await apiJson(`/api/auto-recon/sessions/${encodeURIComponent(sessionId)}`);
    const hadGeo = Boolean(state.geometry);
    state.sessionId = data.session_id;
    state.session = data;
    state.geometry = data.geometry || null;
    if (resetEdits) state.planDirty = false;
    state.mission = state.planDirty ? null : data.mission || null;
    state.execution = data.execution || null;
    if (state.geometry && (resetEdits || !hadGeo)) {
      syncGeometryInputsFromState(state.geometry, { resetEdits: true });
    }
    if (state.mission && state.hooks && state.hooks.applyMission) {
      state.hooks.applyMission(state.mission);
    }
    renderAll({ fit: fit || (!hadGeo && Boolean(state.geometry)) });
    ensurePolling();
    if (!data.running) refreshSessionList();
    return data;
  }

  async function startRecon() {
    try {
      const payload = {
        robot_ns: ($("arRobotNs")?.value || "/wildboar_sim").trim(),
        ros_domain_id: Number($("arRosDomain")?.value ?? 221),
        use_sim_time: Boolean($("arUseSimTime")?.checked),
        max_views: Number($("arMaxViews")?.value || 44),
        max_travel_m: Number($("arMaxTravel")?.value || 13.0),
        max_elapsed_s: Number($("arMaxElapsed")?.value || 300.0),
      };
      const sess = await apiJson("/api/auto-recon/sessions", {
        method: "POST",
        body: JSON.stringify(payload),
      });
      state.sessionId = sess.session_id;
      state.session = sess;
      state.geometry = sess.geometry || null;
      state.mission = null;
      state.execution = null;
      state.editedPitches = null;
      state.disabledAisles = new Set();
      if (state.geometry) syncGeometryInputsFromState(state.geometry, { resetEdits: true });
      await refreshSessionList();
      renderAll({ fit: true });
      ensurePolling();
    } catch (err) {
      if ($("arReconStatus")) {
        $("arReconStatus").textContent = `Could not start reconnaissance: ${err.message}`;
        $("arReconStatus").className = "job-status err";
      }
    }
  }

  async function cancelRecon() {
    if (!state.sessionId) return;
    try {
      const sess = await apiJson(
        `/api/auto-recon/sessions/${encodeURIComponent(state.sessionId)}/cancel`,
        { method: "POST" }
      );
      state.session = sess;
      renderAll();
      ensurePolling();
      refreshSessionList();
    } catch (err) {
      if ($("arReconStatus")) {
        $("arReconStatus").textContent = `Cancel failed: ${err.message}`;
        $("arReconStatus").className = "job-status err";
      }
    }
  }

  async function generateMission() {
    if (!state.sessionId || !state.geometry) {
      throw new Error("Complete automatic reconnaissance before generating a GPS mission.");
    }
    state.busyPlan = true;
    renderAll();
    try {
      const reqBody = collectPlanRequest();
      delete reqBody._baseRows;
      const mission = await apiJson(
        `/api/auto-recon/sessions/${encodeURIComponent(state.sessionId)}/plan`,
        {
          method: "POST",
          body: JSON.stringify(reqBody),
        }
      );
      const latest = collectPlanRequest();
      delete latest._baseRows;
      if (JSON.stringify(reqBody) !== JSON.stringify(latest)) {
        throw new Error("Planning inputs changed. Generate the mission again.");
      }
      state.planDirty = false;
      state.mission = mission;
      state.geometry = mission.geometry || state.geometry;
      if (state.hooks && state.hooks.applyMission) {
        state.hooks.applyMission(mission);
      }
      renderAll({ fit: true });
      refreshSessionList();
      return mission;
    } catch (err) {
      if (state.hooks && state.hooks.onError) {
        state.hooks.onError(err.message);
      }
      throw err;
    } finally {
      state.busyPlan = false;
      renderAll();
    }
  }

  async function startExecution() {
    if (!state.sessionId || !state.mission) return;
    try {
      const payload = {
        executor: "nav2",
        mission_sha256: state.mission.mission_sha256,
        robot_ns: ($("arRobotNs")?.value || "/wildboar_sim").trim(),
        ros_domain_id: Number($("arRosDomain")?.value ?? 221),
        use_sim_time: Boolean($("arUseSimTime")?.checked),
      };
      const ex = await apiJson(
        `/api/auto-recon/sessions/${encodeURIComponent(state.sessionId)}/execute`,
        {
          method: "POST",
          body: JSON.stringify(payload),
        }
      );
      state.execution = ex;
      renderAll();
      ensurePolling();
    } catch (err) {
      if ($("arExecStatus")) {
        $("arExecStatus").textContent = `Execution failed to start: ${err.message}`;
        $("arExecStatus").className = "job-status err";
      }
    }
  }

  async function cancelExecution() {
    if (!state.sessionId) return;
    try {
      state.execution = await apiJson(
        `/api/auto-recon/sessions/${encodeURIComponent(state.sessionId)}/execution/cancel`,
        { method: "POST" }
      );
      renderAll();
      ensurePolling();
    } catch (err) {
      if ($("arExecStatus")) {
        $("arExecStatus").textContent = `Stop failed: ${err.message}`;
        $("arExecStatus").className = "job-status err";
      }
    }
  }

  function restoreDetectedGeometry() {
    if (!state.geometry || !state.geometry.detected) return;
    const det = state.geometry.detected;
    state.geometry = { ...state.geometry, ...det, edited: false, detected: det };
    syncGeometryInputsFromState(state.geometry, { resetEdits: true });
    renderAll({ fit: true });
  }

  function getPublicState() {
    return {
      active: state.active,
      sessionId: state.sessionId,
      hasGeometry: Boolean(state.geometry),
      hasMission: Boolean(state.mission),
      busy: state.busyPlan,
      reconRunning: Boolean(state.session && state.session.running),
      execRunning: Boolean(state.execution && state.execution.running),
    };
  }

  function invalidateMission() {
    state.planDirty = true;
    state.mission = null;
    renderExportsAndExecution();
  }

  function bindUiEvents() {
    for (const id of ["arDirectionDeg", "arRowLengthM", "arPointSpacingM", "arHeadlandM",
      "arClearanceM", "arExitMarginM", "arRobotKind", "arStartCorner"]) {
      $(id)?.addEventListener("input", invalidateMission);
    }
    $("arRestoreDetectedBtn")?.addEventListener("click", invalidateMission);
    $("arConnectBtn")?.addEventListener("click", () => connectRobot());
    $("arRefreshBtn")?.addEventListener("click", () => {
      connectRobot();
      refreshSessionList();
    });
    $("arStartReconBtn")?.addEventListener("click", () => startRecon());
    $("arCancelReconBtn")?.addEventListener("click", () => cancelRecon());
    $("arSessionSelect")?.addEventListener("change", event => {
      const sid = event.target.value;
      if (sid) refreshSession(sid, { resetEdits: true, fit: true }).catch(() => {});
    });
    $("arRestoreDetectedBtn")?.addEventListener("click", () => restoreDetectedGeometry());
    $("arClearanceM")?.addEventListener("change", () => renderAislesTable());
    $("arGeneratePlanBtn")?.addEventListener("click", () => {
      generateMission().catch(() => {});
    });
    $("arExecuteBtn")?.addEventListener("click", () => startExecution());
    $("arCancelExecBtn")?.addEventListener("click", () => cancelExecution());
  }

  global.GeoZigZagAutoRecon = {
    init(hooks) {
      state.hooks = hooks;
      bindUiEvents();
      renderAll();
    },
    onActivate() {
      state.active = true;
      refreshSessionList();
      if (!state.robot) {
        apiJson("/api/auto-recon/robot/status")
          .then(status => {
            state.robot = status;
            renderAll();
          })
          .catch(() => renderAll());
      } else {
        renderAll({ fit: true });
      }
      if (state.sessionId) ensurePolling();
    },
    onDeactivate() {
      state.active = false;
      stopPolling();
      if (state.hooks && state.hooks.layer) state.hooks.layer.clearLayers();
    },
    generateMission,
    getState: getPublicState,
    refreshSession,
    connectRobot,
  };
})(window);
