/* Local-metric GeoZigZag Phase 2 field survey visualizer and parameter review UI (No GNSS). */
(() => {
  "use strict";

  const $ = id => document.getElementById(id);
  const planning = window.GeoZigZagPlanningState;
  let loadToken = 0;
  let boundaryEditor;
  let editingMetricBoundary = false;
  let pickingAnchor = false;

  function setAnchorPicking(enabled) {
    pickingAnchor = enabled;
    const button = $("surveyPickAnchor");
    if (button) {
      button.setAttribute("aria-pressed", String(enabled));
      button.textContent = enabled ? "Cancel midpoint selection" : "Pick midpoint on map";
    }
    $("map").classList.toggle("survey-anchor-pick", enabled);
    $("metricSvg").classList.toggle("survey-anchor-pick", enabled);
  }

  function fieldBoundary() {
    const points = (state.editedBoundary || state.proposedBoundary || []).slice();
    if (points.length > 3 && points[0].every((value, axis) => value === points.at(-1)[axis])) points.pop();
    return points;
  }

  function syncBoundaryEditor() {
    const container = $("surveyBoundaryCoordinates");
    const available = Boolean(state.currentRunId && state.parameterSummary?.parameters || !state.currentRunId && state.geometryModel?.walls?.length);
    container.classList.toggle("hidden", !available);
    if (!available) return;
    boundaryEditor ??= window.GeoZigZagCoordinates.mount(container, points => window.GeoZigZagSurvey.setFieldBoundary(points), {
      title: "Field boundary vertices",
      collapsible: true,
      onHighlight: index => window.GeoZigZagSurvey.setHighlightedBoundaryVertex(index),
      onReset: () => window.GeoZigZagSurvey.setFieldBoundary(null),
    });
    boundaryEditor.sync(fieldBoundary(), {
      frame: hasGeographicEvidence() ? "WGS84" : state.geometryModel?.coordinate_frame || state.parameterSummary?.coordinate_frame || "odom",
      context: loadToken,
      disabled: window.GeoZigZagPhase2Workflow?.getGenerationState().busy,
      canReset: Boolean(state.editedBoundary),
    });
  }

  function describePlanningIssue(status, reason = "") {
    const text = String(reason || "").trim();
    const wallTurnMatch = text.match(/No checked (differential|skid_steer|ackermann) turn avoids crop wall clearance before row (\d+)/i);
    if (wallTurnMatch) {
      const rowIndex = Number(wallTurnMatch[2]);
      return {
        title: `Turn before lane ${rowIndex} hits crop wall clearance`,
        guidance: `Increase Headland clearance, extend the yellow boundary beyond row ends, or check clearance near lane ${rowIndex}.`,
        rawReason: text,
        highlight: { kind: "turn_wall", rowIndex },
      };
    }
    const fitTurnMatch = text.match(/No checked (differential|skid_steer|ackermann) turn fits before row (\d+)/i);
    if (fitTurnMatch) {
      const rowIndex = Number(fitTurnMatch[2]);
      return {
        title: `Turn before lane ${rowIndex} does not fit inside headland`,
        guidance: "Increase Headland clearance or enlarge the yellow field boundary at the turning ends.",
        rawReason: text,
        highlight: { kind: "boundary", rowIndex },
      };
    }
    if (/Lane count extends beyond the working area/i.test(text)) {
      return {
        title: "Too many lanes for the current field boundary",
        guidance: "Reduce Navigable lanes, check 'Use reviewed dimensions for the whole field', or expand the yellow field boundary.",
        rawReason: text,
        highlight: { kind: "boundary" },
      };
    }
    if (/Half row spacing .* does not exceed robot clearance|clearance/i.test(text) && String(status).startsWith("ABSTAINED_")) {
      return {
        title: "Row spacing is too narrow for robot clearance",
        guidance: "Increase Lane spacing or lower Robot clearance radius in Advanced options.",
        rawReason: text,
        highlight: { kind: "boundary" },
      };
    }
    if (/simple polygon|self-intersect|edges cross|enclose an area/i.test(text)) {
      return {
        title: "Field boundary polygon is invalid",
        guidance: "Reorder or separate crossing corners in Field boundary vertices, or click Restore boundary.",
        rawReason: text,
        highlight: { kind: "boundary" },
      };
    }
    const cleanStatus = String(status || "")
      .replace(/^ABSTAINED_/, "")
      .toLowerCase()
      .replaceAll("_", " ");
    const titleMap = {
      "insufficient field geometry": "Automatic field geometry incomplete",
      "insufficient localization confidence": "Localization confidence too low",
      "spacing inconsistent": "Irregular or uncertain row spacing",
      "clearance unsafe": "Lane spacing unsafe for robot clearance",
      "planner infeasible": "Field boundary cannot accommodate planned lanes",
    };
    return {
      title: titleMap[cleanStatus] || (cleanStatus ? cleanStatus[0].toUpperCase() + cleanStatus.slice(1) : "Planner abstained"),
      guidance: text || "Review parameters and field extent, or check 'Use reviewed dimensions for the whole field'.",
      rawReason: text,
      highlight: String(status) === "ABSTAINED_PLANNER_INFEASIBLE" ? { kind: "boundary" } : null,
    };
  }

  const state = {
    runs: [],
    currentRunId: null,
    runData: null,
    proposedBoundary: null,
    editedBoundary: null,
    highlightedBoundaryVertex: null,
    highlightedAnchor: false,
    problemHighlight: null,
    geometryModel: null,
    config: null,
    experimentalMissionCandidate: null,
    showExperimentalMission: false,
    parameterSummary: null,
    abstentionReport: null,
    parametersByStatus: { detected: {}, inferred: {}, configured: {} },
    observationPoints: [],
    trajectoryPoints: [],
    odometryComparison: null,
    odomReconComparison: null,
    availableAssets: {},
    status: "IDLE",
    pending: false,
    routeStatus: { type: "idle", title: "No survey loaded", detail: "Choose a Phase 2 run or load field_geometry.json." },
    reason: "",
  };

  function escapeHtml(text) {
    return String(text)
      .replaceAll("&", "&amp;")
      .replaceAll("<", "&lt;")
      .replaceAll(">", "&gt;")
      .replaceAll('"', "&quot;");
  }

  function formatValue(val) {
    if (val === null || val === undefined) return "null";
    if (typeof val === "number") return Number.isInteger(val) ? String(val) : val.toFixed(4).replace(/0+$/, "").replace(/\.$/, "");
    if (Array.isArray(val)) return "[" + val.map(formatValue).join(", ") + "]";
    if (typeof val === "object") return JSON.stringify(val);
    return String(val);
  }

  function currentAcceptedMission() {
    return planning.isMissionCurrent("phase2") ? planning.getState().phase2.mission : null;
  }

  function activeMissionCandidate() {
    return state.showExperimentalMission && state.experimentalMissionCandidate
      ? state.experimentalMissionCandidate
      : currentAcceptedMission();
  }

  function hasGeographicEvidence() {
    const data = state.runData;
    const origin = data?.geographic_reference?.origin_wgs84;
    return data?.gnss_used === true && data.geographic_reference?.valid === true &&
      Array.isArray(origin) && origin.length === 2 && origin.every(Number.isFinite) &&
      Math.abs(origin[0]) <= 90 && Math.abs(origin[1]) <= 180 &&
      (!state.geometryModel || state.geometryModel.coordinate_frame === "local_enu");
  }

  function canExportMission() {
    const mission = activeMissionCandidate();
    return Boolean(mission && !state.pending && (state.showExperimentalMission ||
      !(mission.requires_operator_confirmation ?? state.runData?.requires_operator_confirmation)));
  }

  function excludedStructures() {
    return state.geometryModel?.excluded_obstacle_structures || state.runData?.excluded_obstacle_structures || [];
  }

  function displayWalls() {
    const accepted = (state.geometryModel && state.geometryModel.walls) || [];
    if (accepted.length) return accepted;
    return (state.abstentionReport && state.abstentionReport.partial_estimates && state.abstentionReport.partial_estimates.wall_candidates) || [];
  }

  function laneAnchorInfo() {
    const record = planning.getState().phase2.parameters.row_anchor_xy_odom_m;
    if (Array.isArray(record?.value) && record.value.length === 2) {
      const edited = !Array.isArray(record.final_value) || record.value.some((value, i) => value !== record.final_value[i]);
      return { value: record.value, provenance: edited ? "manual" : record.final_provenance || "inferred" };
    }
    const mission = activeMissionCandidate();
    const assumed = (mission && mission.assumed_parameters || []).find(item => item.parameter === "row_anchor_xy_odom_m");
    if (assumed && Array.isArray(assumed.assumed_value) && assumed.assumed_value.length === 2) {
      return { value: assumed.assumed_value, provenance: "assumed" };
    }
    return null;
  }

  function setStatus(statusText, detailText, tone = "idle") {
    state.routeStatus = { type: tone, title: statusText, detail: detailText || "" };
    window.dispatchEvent(new Event("geozigzag:phase2state"));
  }

  function collectBounds() {
    const live = window.GeoZigZagLive?.getVisualState?.();
    const xs = [];
    const ys = [];
    const pushPt = p => {
      if (Array.isArray(p) && p.length >= 2 && Number.isFinite(p[0]) && Number.isFinite(p[1])) {
        xs.push(p[0]);
        ys.push(p[1]);
      }
    };
    if (live) {
      (live.observation_points_xy || []).forEach(pushPt);
      (live.trajectory_xy || []).forEach(pushPt);
      (live.observed_extent_xy || []).forEach(poly => (poly || []).forEach(pushPt));
      for (const wall of live.display_walls || []) (wall.endpoints_xy_odom_m || []).forEach(pushPt);
      if (live.robot_pose_odom) pushPt([live.robot_pose_odom.x_m, live.robot_pose_odom.y_m]);
      if (!xs.length) return { minX: -2, maxX: 8, minY: -3, maxY: 3 };
      const minX = Math.min(...xs), maxX = Math.max(...xs);
      const minY = Math.min(...ys), maxY = Math.max(...ys);
      const padX = Math.max(0.6, Math.max(1.5, maxX - minX) * 0.16);
      const padY = Math.max(0.6, Math.max(1.5, maxY - minY) * 0.16);
      return { minX: minX - padX, maxX: maxX + padX, minY: minY - padY, maxY: maxY + padY };
    }
    if (!hasGeographicEvidence()) fieldBoundary().forEach(pushPt);
    state.observationPoints.forEach(pushPt);
    state.trajectoryPoints.forEach(pushPt);
    const anchorInfo = laneAnchorInfo();
    if (anchorInfo) pushPt(anchorInfo.value);
    for (const wall of [...displayWalls(), ...excludedStructures()]) {
      (wall.endpoints_xy_odom_m || []).forEach(pushPt);
    }
    const mission = activeMissionCandidate();
    if (mission) {
      (mission.polygon_xy_odom_m || []).forEach(pushPt);
      (mission.working_polygon_xy_odom_m || []).forEach(pushPt);
      (mission.row_paths_odom_m || []).forEach(r => r.forEach(pushPt));
      (mission.headland_paths_odom_m || []).forEach(r => r.forEach(pushPt));
      for (const wp of mission.waypoints || []) pushPt([wp.x_m, wp.y_m]);
    }
    if (!xs.length) return { minX: -2, maxX: 8, minY: -3, maxY: 3 };
    let minX = Math.min(...xs);
    let maxX = Math.max(...xs);
    let minY = Math.min(...ys);
    let maxY = Math.max(...ys);
    const spanX = Math.max(1.0, maxX - minX);
    const spanY = Math.max(1.0, maxY - minY);
    const padX = Math.max(0.5, spanX * 0.14);
    const padY = Math.max(0.5, spanY * 0.14);
    return {
      minX: minX - padX,
      maxX: maxX + padX,
      minY: minY - padY,
      maxY: maxY + padY,
    };
  }

  function niceStep(rangeMeters) {
    const raw = rangeMeters / 5;
    const pow = Math.pow(10, Math.floor(Math.log10(Math.max(raw, 1e-4))));
    const norm = raw / pow;
    if (norm < 1.5) return 1 * pow;
    if (norm < 3.5) return 2 * pow;
    if (norm < 7.5) return 5 * pow;
    return 10 * pow;
  }

  function renderSvgCanvas() {
    const svg = $("metricSvg");
    if (!svg) return;
    const live = window.GeoZigZagLive?.getVisualState?.();
    const frame = (state.geometryModel && state.geometryModel.coordinate_frame) || "odom";
    svg.setAttribute("aria-label", `Top-down field geometry and mission in local ${frame} coordinates (metres)`);
    const W = 800;
    const H = 520;
    const pad = 42;
    const bounds = collectBounds();
    const dx = Math.max(0.5, bounds.maxX - bounds.minX);
    const dy = Math.max(0.5, bounds.maxY - bounds.minY);
    const scale = Math.min((W - 2 * pad) / dx, (H - 2 * pad) / dy);
    const cx = (bounds.minX + bounds.maxX) / 2;
    const cy = (bounds.minY + bounds.maxY) / 2;
    const sx = x => W / 2 + (x - cx) * scale;
    const sy = y => H / 2 - (y - cy) * scale;

    if (live) {
      $("surveyEditMetricBoundary")?.classList.add("hidden");
      $("surveyResetMetricBoundary")?.classList.add("hidden");
      const lParts = [`<rect x="0" y="0" width="${W}" height="${H}" fill="#fbfdfc" />`];
      const step = niceStep(Math.max(dx, dy));
      for (let x = Math.floor(bounds.minX / step) * step; x <= Math.ceil(bounds.maxX / step) * step + 1e-9; x += step) {
        const px = sx(x).toFixed(1);
        lParts.push(`<line x1="${px}" y1="${pad}" x2="${px}" y2="${H - pad}" stroke="#e3ece8" stroke-width="1" />`);
        lParts.push(`<text x="${px}" y="${H - pad + 14}" font-size="10" fill="#64748b" text-anchor="middle">${x.toFixed(1)}</text>`);
      }
      for (let y = Math.floor(bounds.minY / step) * step; y <= Math.ceil(bounds.maxY / step) * step + 1e-9; y += step) {
        const py = sy(y).toFixed(1);
        lParts.push(`<line x1="${pad}" y1="${py}" x2="${W - pad}" y2="${py}" stroke="#e3ece8" stroke-width="1" />`);
        lParts.push(`<text x="${pad - 6}" y="${Number(py) + 3}" font-size="10" fill="#64748b" text-anchor="end">${y.toFixed(1)}</text>`);
      }
      const ox = sx(0), oy = sy(0);
      if (ox >= pad && ox <= W - pad && oy >= pad && oy <= H - pad) {
        lParts.push(`<line x1="${ox - 10}" y1="${oy}" x2="${ox + 18}" y2="${oy}" stroke="#475569" stroke-width="1.5" />`);
        lParts.push(`<line x1="${ox}" y1="${oy + 10}" x2="${ox}" y2="${oy - 18}" stroke="#475569" stroke-width="1.5" />`);
        lParts.push(`<text x="${ox + 20}" y="${oy + 3}" font-size="10" font-weight="700" fill="#334155">odom origin</text>`);
      }
      if ((live.observation_points_xy || []).length) {
        const dots = live.observation_points_xy.map(p =>
          `<circle cx="${sx(p[0]).toFixed(1)}" cy="${sy(p[1]).toFixed(1)}" r="1.8" fill="#10b981" fill-opacity="0.4" />`
        ).join("");
        lParts.push(`<g data-layer="live-observations">${dots}</g>`);
      }
      for (const poly of live.observed_extent_xy || []) {
        if (poly.length >= 3) {
          const pts = poly.map(([x, y]) => `${sx(x).toFixed(1)},${sy(y).toFixed(1)}`).join(" ");
          lParts.push(`<polygon data-layer="live-observed-extent" points="${pts}" fill="#38bdf8" fill-opacity="0.14" stroke="#0284c7" stroke-dasharray="4,4" />`);
        }
      }
      if ((live.trajectory_xy || []).length >= 2) {
        const ptsAttr = live.trajectory_xy.map(p => `${sx(p[0]).toFixed(1)},${sy(p[1]).toFixed(1)}`).join(" ");
        lParts.push(`<polyline data-layer="live-trajectory" fill="none" stroke="#334155" stroke-width="2" points="${ptsAttr}" />`);
      }
      const limitingSet = new Set((live.limiting_walls || []).map(Number));
      const accepted = live.display_walls_source === "accepted_geometry_model";
      for (const wall of live.display_walls || []) {
        const ends = wall.endpoints_xy_odom_m || [];
        if (ends.length !== 2) continue;
        const x0 = sx(ends[0][0]), y0 = sy(ends[0][1]), x1 = sx(ends[1][0]), y1 = sy(ends[1][1]);
        const isLimiting = limitingSet.has(Number(wall.wall_index));
        if (isLimiting) {
          lParts.push(`<line x1="${x0.toFixed(1)}" y1="${y0.toFixed(1)}" x2="${x1.toFixed(1)}" y2="${y1.toFixed(1)}" stroke="#f59e0b" stroke-width="7" stroke-opacity="0.35" stroke-linecap="round" />`);
        }
        lParts.push(
          `<line x1="${x0.toFixed(1)}" y1="${y0.toFixed(1)}" x2="${x1.toFixed(1)}" y2="${y1.toFixed(1)}" ` +
          `stroke="${accepted ? "#b91c1c" : "#d97706"}" stroke-width="3" ${accepted ? "" : 'stroke-dasharray="6,4"'} />`
        );
        lParts.push(
          `<text x="${((x0 + x1) / 2).toFixed(1)}" y="${(((y0 + y1) / 2) - 6).toFixed(1)}" font-size="11" font-weight="700" fill="${accepted ? "#7f1d1d" : "#92400e"}" text-anchor="middle">` +
          `W${wall.wall_index}${isLimiting ? " · limit" : ""}</text>`
        );
      }
      if (live.robot_pose_odom) {
        const rp = live.robot_pose_odom;
        const rx = sx(rp.x_m), ry = sy(rp.y_m);
        const yaw = Number(rp.yaw_rad || 0);
        const fov = 0.58;
        const rayLen = 42;
        const xA = rx + rayLen * Math.cos(yaw - fov), yA = ry - rayLen * Math.sin(yaw - fov);
        const xB = rx + rayLen * Math.cos(yaw + fov), yB = ry - rayLen * Math.sin(yaw + fov);
        lParts.push(`<polygon data-layer="live-fov" points="${rx.toFixed(1)},${ry.toFixed(1)} ${xA.toFixed(1)},${yA.toFixed(1)} ${xB.toFixed(1)},${yB.toFixed(1)}" fill="#22c55e" fill-opacity="0.16" />`);
        const tipX = rx + 13 * Math.cos(yaw), tipY = ry - 13 * Math.sin(yaw);
        const leftX = rx + 8 * Math.cos(yaw + 2.4), leftY = ry - 8 * Math.sin(yaw + 2.4);
        const rightX = rx + 8 * Math.cos(yaw - 2.4), rightY = ry - 8 * Math.sin(yaw - 2.4);
        lParts.push(`<polygon data-layer="live-robot" points="${tipX.toFixed(1)},${tipY.toFixed(1)} ${leftX.toFixed(1)},${leftY.toFixed(1)} ${rightX.toFixed(1)},${rightY.toFixed(1)}" fill="#16a34a" stroke="#052e16" stroke-width="1.6"><title>Robot (${rp.x_m.toFixed(2)}, ${rp.y_m.toFixed(2)}) m · ${rp.yaw_deg.toFixed(1)} deg</title></polygon>`);
      } else if (!(live.observation_points_xy || []).length && !(live.trajectory_xy || []).length) {
        lParts.push(`<text x="${W / 2}" y="${H / 2}" font-size="13.5" font-weight="600" fill="#64748b" text-anchor="middle">${String(live.emptyMessage || "")}</text>`);
      }
      svg.innerHTML = lParts.join("");
      return;
    }

    const boundary = hasGeographicEvidence() ? [] : fieldBoundary();
    const plotBoundary = points => points.map(([x, y]) => `${sx(x)},${sy(y)}`).join(" ");
    const edit = $("surveyEditMetricBoundary");
    edit.classList.toggle("hidden", boundary.length < 3);
    edit.textContent = editingMetricBoundary ? "Finish editing" : "Edit field boundary";
    edit.setAttribute("aria-pressed", String(editingMetricBoundary));
    $("surveyResetMetricBoundary").classList.toggle("hidden", !state.editedBoundary);
    const parts = [];
    parts.push(`<rect x="0" y="0" width="${W}" height="${H}" fill="#fbfdfc" />`);

    // Metric grid
    const step = niceStep(Math.max(dx, dy));
    const gx0 = Math.floor(bounds.minX / step) * step;
    const gx1 = Math.ceil(bounds.maxX / step) * step;
    const gy0 = Math.floor(bounds.minY / step) * step;
    const gy1 = Math.ceil(bounds.maxY / step) * step;
    for (let x = gx0; x <= gx1 + 1e-9; x += step) {
      const px = sx(x).toFixed(1);
      parts.push(`<line x1="${px}" y1="${pad}" x2="${px}" y2="${H - pad}" stroke="#e3ece8" stroke-width="1" />`);
      parts.push(`<text x="${px}" y="${H - pad + 14}" font-size="10" fill="#64748b" text-anchor="middle">${x.toFixed(1)}</text>`);
    }
    for (let y = gy0; y <= gy1 + 1e-9; y += step) {
      const py = sy(y).toFixed(1);
      parts.push(`<line x1="${pad}" y1="${py}" x2="${W - pad}" y2="${py}" stroke="#e3ece8" stroke-width="1" />`);
      parts.push(`<text x="${pad - 6}" y="${Number(py) + 3}" font-size="10" fill="#64748b" text-anchor="end">${y.toFixed(1)}</text>`);
    }
    // Odom axes
    const ox = sx(0);
    const oy = sy(0);
    if (ox >= pad && ox <= W - pad && oy >= pad && oy <= H - pad) {
      parts.push(`<line x1="${ox - 10}" y1="${oy}" x2="${ox + 18}" y2="${oy}" stroke="#475569" stroke-width="1.5" />`);
      parts.push(`<line x1="${ox}" y1="${oy + 10}" x2="${ox}" y2="${oy - 18}" stroke="#475569" stroke-width="1.5" />`);
      parts.push(`<text x="${ox + 20}" y="${oy + 3}" font-size="10" font-weight="700" fill="#334155">odom origin</text>`);
    }

    const anchorInfo = laneAnchorInfo();
    if (anchorInfo) {
      const [ax, ay] = anchorInfo.value;
      const markerX = sx(Number(ax));
      const markerY = sy(Number(ay));
      const assumed = anchorInfo.provenance === "assumed";
      if (state.highlightedAnchor) {
        parts.push(`<circle cx="${markerX.toFixed(1)}" cy="${markerY.toFixed(1)}" r="12" fill="none" stroke="#1764aa" stroke-width="2.5" stroke-dasharray="3,2" />`);
      }
      parts.push(`<circle cx="${markerX.toFixed(1)}" cy="${markerY.toFixed(1)}" r="7" fill="${assumed ? "#fbbf24" : "#fff"}" stroke="#b45309" stroke-width="2.5"><title>${assumed ? "Assumed" : "Reviewed"} lane 0 anchor [${Number(ax).toFixed(3)}, ${Number(ay).toFixed(3)}] m in odom</title></circle>`);
      parts.push(`<text x="${(markerX + 10).toFixed(1)}" y="${(markerY - 8).toFixed(1)}" font-size="10" font-weight="700" fill="#92400e">lane 0 anchor${assumed ? " · assumed" : ""}</text>`);
    }

    // Observation points
    if (state.observationPoints.length) {
      const dots = state.observationPoints
        .map(p => `<circle cx="${sx(p[0]).toFixed(1)}" cy="${sy(p[1]).toFixed(1)}" r="1.7" fill="#10b981" fill-opacity="0.35" />`)
        .join("");
      parts.push(`<g data-layer="observations">${dots}</g>`);
    }

    // Trajectory
    if (state.trajectoryPoints.length >= 2) {
      const ptsAttr = state.trajectoryPoints.map(p => `${sx(p[0]).toFixed(1)},${sy(p[1]).toFixed(1)}`).join(" ");
      parts.push(`<polyline fill="none" stroke="#334155" stroke-width="1.8" stroke-opacity="0.85" points="${ptsAttr}" />`);
    }

    for (const polygon of state.runData?.observed_extent_xy || []) {
      const points = polygon.map(([x, y]) => `${sx(x).toFixed(1)},${sy(y).toFixed(1)}`).join(" ");
      parts.push(`<polygon data-layer="observed-extent" points="${points}" fill="#38bdf8" fill-opacity="0.14" stroke="#0284c7" stroke-dasharray="4,4" />`);
    }
    for (const wall of excludedStructures()) {
      const ends = wall.endpoints_xy_odom_m || [];
      if (ends.length !== 2) continue;
      const points = ends.map(([x, y]) => `${sx(x).toFixed(1)},${sy(y).toFixed(1)}`).join(" ");
      parts.push(`<polyline data-layer="excluded-obstacle" points="${points}" fill="none" stroke="#ea580c" stroke-width="3" stroke-dasharray="3,3" />`);
    }
    const mission = activeMissionCandidate();
    if (mission) {
      if (boundary.length < 3 && (mission.polygon_xy_odom_m || []).length >= 3) {
        const pPts = mission.polygon_xy_odom_m.map(p => `${sx(p[0]).toFixed(1)},${sy(p[1]).toFixed(1)}`).join(" ");
        parts.push(`<polygon points="${pPts}" fill="#e8f3ed" fill-opacity="0.25" stroke="#64748b" stroke-width="1.4" stroke-dasharray="6,4" />`);
      }
      if ((mission.working_polygon_xy_odom_m || []).length >= 3) {
        const wPts = mission.working_polygon_xy_odom_m.map(p => `${sx(p[0]).toFixed(1)},${sy(p[1]).toFixed(1)}`).join(" ");
        parts.push(`<polygon points="${wPts}" fill="none" stroke="#94a3b8" stroke-width="1.1" stroke-dasharray="3,3" />`);
      }
      for (const path of mission.row_paths_odom_m || []) {
        if (path.length >= 2) {
          const rPts = path.map(p => `${sx(p[0]).toFixed(1)},${sy(p[1]).toFixed(1)}`).join(" ");
          parts.push(`<polyline fill="none" stroke="#0284c7" stroke-width="1.8" stroke-dasharray="8,4,2,4" points="${rPts}" />`);
        }
      }
      for (const path of mission.headland_paths_odom_m || []) {
        if (path.length >= 2) {
          const hPts = path.map(p => `${sx(p[0]).toFixed(1)},${sy(p[1]).toFixed(1)}`).join(" ");
          parts.push(`<polyline fill="none" stroke="#d97706" stroke-width="2" stroke-dasharray="5,3" points="${hPts}" />`);
        }
      }
    }

    // Reconstructed crop walls
    for (const wall of displayWalls()) {
      const ends = wall.endpoints_xy_odom_m || [];
      if (ends.length !== 2) continue;
      const [p0, p1] = ends;
      const statuses = wall.endpoint_status || ["inferred", "inferred"];
      const uncs = wall.endpoint_uncertainty_1sigma_m || [null, null];
      const allObs = statuses[0] === "observed" && statuses[1] === "observed";
      const x0 = sx(p0[0]), y0 = sy(p0[1]), x1 = sx(p1[0]), y1 = sy(p1[1]);
      parts.push(
        `<line x1="${x0.toFixed(1)}" y1="${y0.toFixed(1)}" x2="${x1.toFixed(1)}" y2="${y1.toFixed(1)}" ` +
        `stroke="#b91c1c" stroke-width="3" ${allObs ? "" : 'stroke-dasharray="7,4"'} />`
      );
      [
        [x0, y0, statuses[0], uncs[0]],
        [x1, y1, statuses[1], uncs[1]],
      ].forEach(([ex, ey, st, sigma]) => {
        if (st === "observed") {
          parts.push(`<circle cx="${ex.toFixed(1)}" cy="${ey.toFixed(1)}" r="4.5" fill="#b91c1c" stroke="#fff" stroke-width="1.2"><title>Observed end (1σ=${sigma !== null && sigma !== undefined ? sigma : "?"}m)</title></circle>`);
        } else {
          const r = 4.5;
          parts.push(
            `<polygon points="${ex.toFixed(1)},${(ey - r).toFixed(1)} ${(ex + r).toFixed(1)},${ey.toFixed(1)} ` +
            `${ex.toFixed(1)},${(ey + r).toFixed(1)} ${(ex - r).toFixed(1)},${ey.toFixed(1)}" fill="#fff" stroke="#b91c1c" stroke-width="1.8"><title>Inferred end</title></polygon>`
          );
        }
      });
      const mx = (x0 + x1) / 2;
      const my = (y0 + y1) / 2;
      parts.push(
        `<text x="${mx.toFixed(1)}" y="${(my - 6).toFixed(1)}" font-size="11" font-weight="700" fill="#7f1d1d" text-anchor="middle">` +
        `W${wall.wall_index} (${Number(wall.offset_m).toFixed(2)}m)</text>`
      );
    }

    // Mission waypoints
    if (mission && (mission.waypoints || []).length >= 2) {
      const wps = mission.waypoints;
      const mPts = wps.map(wp => `${sx(wp.x_m).toFixed(1)},${sy(wp.y_m).toFixed(1)}`).join(" ");
      parts.push(`<polyline fill="none" stroke="#15803d" stroke-width="2.6" points="${mPts}" />`);
      for (const wp of wps) {
        parts.push(`<circle cx="${sx(wp.x_m).toFixed(1)}" cy="${sy(wp.y_m).toFixed(1)}" r="${wp.action === "rotate" ? 3.5 : 2.3}" fill="${wp.action === "rotate" ? "#d97706" : "#15803d"}" />`);
      }
      parts.push(`<circle cx="${sx(wps[0].x_m).toFixed(1)}" cy="${sy(wps[0].y_m).toFixed(1)}" r="6" fill="#22c55e" stroke="#052e16" stroke-width="1.8" />`);
    }

    if (!state.geometryModel && !state.observationPoints.length && !state.trajectoryPoints.length) {
      parts.push(
        `<text x="${W / 2}" y="${H / 2}" font-size="14" font-weight="600" fill="#64748b" text-anchor="middle">` +
        `Select a Phase 2 run or load field_geometry.json to inspect local-metric geometry</text>`
      );
    }

    if (boundary.length >= 3) {
      if (state.problemHighlight) {
        parts.push(`<polygon data-layer="issue-halo" points="${plotBoundary(boundary)}" fill="none" stroke="#ea580c" stroke-width="6" stroke-opacity="0.55" stroke-dasharray="8,5" />`);
      }
      parts.push(`<polygon data-layer="field-boundary" points="${plotBoundary(boundary)}" fill="#fde047" fill-opacity="0.13" stroke="#a16207" stroke-width="2" />`);
      if (editingMetricBoundary && !window.GeoZigZagPhase2Workflow?.getGenerationState().busy) {
        boundary.forEach(([x, y], i) => {
          const isHl = state.highlightedBoundaryVertex === i;
          const px = sx(x);
          const py = sy(y);
          if (isHl) {
            parts.push(`<circle cx="${px}" cy="${py}" r="14" fill="none" stroke="#1764aa" stroke-width="2.5" stroke-dasharray="3,2" />`);
          }
          parts.push(
            `<g class="metric-boundary-handle${isHl ? " highlighted" : ""}" data-index="${i}">` +
            `<circle cx="${px}" cy="${py}" r="10" fill="${isHl ? "#1764aa" : "#fde047"}" stroke="${isHl ? "#fff" : "#713f12"}" stroke-width="2"><title>Move corner ${i + 1}</title></circle>` +
            `<text x="${px}" y="${py + 3.5}" font-size="10" font-weight="800" fill="${isHl ? "#fff" : "#422006"}" text-anchor="middle" pointer-events="none">${i + 1}</text>` +
            `</g>`
          );
        });
      } else if (state.highlightedBoundaryVertex !== null && boundary[state.highlightedBoundaryVertex]) {
        const idx = state.highlightedBoundaryVertex;
        const [hx, hy] = boundary[idx];
        const px = sx(hx);
        const py = sy(hy);
        parts.push(
          `<g class="metric-boundary-highlight" pointer-events="none">` +
          `<circle cx="${px}" cy="${py}" r="12" fill="rgba(23,100,170,.2)" stroke="#1764aa" stroke-width="2.5" />` +
          `<text x="${px}" y="${py + 3.5}" font-size="10" font-weight="800" fill="#0f172a" text-anchor="middle">${idx + 1}</text>` +
          `</g>`
        );
      }
    }
    svg.onclick = event => {
      if (!pickingAnchor || hasGeographicEvidence() || event.target.closest(".metric-boundary-handle")) return;
      const point = new DOMPoint(event.clientX, event.clientY).matrixTransform(svg.getScreenCTM().inverse());
      setAnchorPicking(false);
      window.GeoZigZagPhase2Workflow.setAnchor([cx + (point.x - W / 2) / scale, cy - (point.y - H / 2) / scale]);
    };
    const onHoverMove = event => {
      const handle = event.target.closest(".metric-boundary-handle");
      boundaryEditor?.highlight(handle ? Number(handle.dataset.index) : null);
    };
    svg.onpointermove = onHoverMove;
    svg.onpointerleave = () => {
      if (!svg.onpointerup) boundaryEditor?.highlight(null);
    };
    svg.onpointerdown = event => {
      const handle = event.target.closest(".metric-boundary-handle");
      if (!handle || event.button !== 0) return;
      const index = Number(handle.dataset.index);
      boundaryEditor?.highlight(index);
      const circle = handle.querySelector("circle");
      const label = handle.querySelector("text");
      const outline = svg.querySelector('[data-layer="field-boundary"]');
      const screenToSvg = svg.getScreenCTM().inverse();
      svg.setPointerCapture(event.pointerId);
      svg.onpointermove = move => {
        if (move.pointerId !== event.pointerId) return;
        const point = new DOMPoint(move.clientX, move.clientY).matrixTransform(screenToSvg);
        boundary[index] = [cx + (point.x - W / 2) / scale, cy - (point.y - H / 2) / scale];
        circle?.setAttribute("cx", point.x);
        circle?.setAttribute("cy", point.y);
        if (label) {
          label.setAttribute("x", point.x);
          label.setAttribute("y", point.y + 3.5);
        }
        outline?.setAttribute("points", plotBoundary(boundary));
      };
      svg.onpointerup = up => {
        if (up.pointerId !== event.pointerId) return;
        svg.onpointerup = svg.onpointercancel = null;
        svg.onpointermove = onHoverMove;
        boundaryEditor?.highlight(null);
        window.GeoZigZagSurvey.setFieldBoundary(boundary);
      };
      svg.onpointercancel = () => {
        svg.onpointerup = svg.onpointercancel = null;
        svg.onpointermove = onHoverMove;
        boundaryEditor?.highlight(null);
        renderSvgCanvas();
      };
    };
    svg.innerHTML = parts.join("");
    const scaleBar = $("metricScaleLabel");
    if (scaleBar) {
      scaleBar.textContent = `Grid step: ${step.toFixed(step < 1 ? 2 : 1)} m (${frame})`;
    }
  }

  function renderMetricsAndStatus() {
    const geom = state.geometryModel;
    const mission = activeMissionCandidate();
    const acceptedMission = currentAcceptedMission();
    const partials = state.abstentionReport && state.abstentionReport.partial_estimates || {};
    const laneRecord = state.parameterSummary && state.parameterSummary.parameters && state.parameterSummary.parameters.lane_count;
    const laneCount = geom && geom.lane_count !== undefined
      ? geom.lane_count
      : laneRecord && laneRecord.final_value !== null && laneRecord.final_value !== undefined
        ? laneRecord.final_value
        : mission && Array.isArray(mission.row_paths_odom_m)
          ? mission.row_paths_odom_m.length
          : partials.navigable_lane_count;
    if ($("surveyStatWalls")) $("surveyStatWalls").textContent = String(displayWalls().length || (geom && geom.wall_count) || 0);
    if ($("surveyStatLanes")) $("surveyStatLanes").textContent = laneCount === undefined || laneCount === null ? "—" : String(laneCount);
    if ($("surveyStatWaypoints")) $("surveyStatWaypoints").textContent = mission ? String(mission.waypoint_count) : "0";
    if ($("surveyStatLength")) {
      $("surveyStatLength").textContent = mission ? `${Number(mission.route_length_m).toFixed(2)} m` : "—";
    }
    if ($("surveyStatClearance")) {
      $("surveyStatClearance").textContent =
        mission && mission.minimum_wall_clearance_m !== null && mission.minimum_wall_clearance_m !== undefined
          ? `${Number(mission.minimum_wall_clearance_m).toFixed(3)} m`
          : "—";
    }
    if ($("surveyLegendWalls")) {
      $("surveyLegendWalls").textContent = geom ? "Reconstructed walls" : displayWalls().length ? "Partial wall candidates" : "Crop walls";
    }
    if ($("surveyLegendAnchor")) {
      const anchor = laneAnchorInfo();
      $("surveyLegendAnchor").textContent = anchor && anchor.provenance === "assumed" ? "Lane 0 anchor · assumed" : "Lane 0 anchor";
    }
    const missionBadge = $("metricMissionState");
    if (missionBadge) {
      missionBadge.className = "mission-state-badge";
      if (state.showExperimentalMission && state.experimentalMissionCandidate) {
        const n = (state.experimentalMissionCandidate.assumed_parameters || []).length;
        missionBadge.textContent = `UNVALIDATED EXPERIMENTAL · ${n} assumption${n === 1 ? "" : "s"}`;
        missionBadge.classList.add("experimental");
      } else if (acceptedMission && !canExportMission()) {
        missionBadge.textContent = "PROPOSAL · OPERATOR REVIEW REQUIRED";
        missionBadge.classList.add("partial");
      } else if (acceptedMission) {
        missionBadge.textContent = "ACCEPTED PLANNING RESULT · EXECUTION DISABLED";
        missionBadge.classList.add("accepted");
      } else if (state.abstentionReport && String(state.status).startsWith("ABSTAINED_")) {
        missionBadge.textContent = "PARTIAL GEOMETRY · PLANNER ABSTAINED";
        missionBadge.classList.add("partial");
      } else {
        missionBadge.textContent = "GEOMETRY REVIEW · PLANNING ONLY";
      }
    }

    if (state.pending) {
      setStatus("Pending changes", "Generate a new mission to update the route and exports.", "pending");
    } else if (state.showExperimentalMission && state.experimentalMissionCandidate) {
      const assumptions = (state.experimentalMissionCandidate.assumed_parameters || []).length;
      setStatus("Unvalidated experimental proposal", `${assumptions} assumed parameter(s) · execution disabled`, "warn");
    } else if (acceptedMission && !canExportMission()) {
      setStatus("Review required", "Confirm the field information to generate and export a plan.", "warn");
    } else if (acceptedMission) {
      setStatus(acceptedMission.field_extent_source === "operator" ? "Whole-field plan · reviewed dimensions" : "Mission ready (planning only)", `${hasGeographicEvidence() ? "Georeferenced" : "Local metric"} · execution disabled`, "ok");
    } else if (String(state.status).startsWith("ABSTAINED_")) {
      const issue = describePlanningIssue(state.status, state.reason);
      const detail = issue.rawReason && issue.rawReason !== issue.guidance
        ? `${issue.guidance} (${issue.rawReason})`
        : issue.guidance;
      setStatus(issue.title, detail, "warn");
    } else if (state.status === "IDLE") {
      setStatus("No survey loaded", "Choose a Phase 2 run or load field_geometry.json.", "idle");
    } else if (geom && ["PLANNED", "PLAN_READY_EXECUTION_DISABLED", "GEOMETRY_READY"].includes(state.status)) {
      setStatus("Geometry ready for review", "Review the planning values and generate a mission.", "idle");
    } else {
      setStatus(state.status, state.reason || "", "warn");
    }

    const dl = $("surveyDownloadMission");
    if (dl) {
      if (dl.dataset.blobUrl) {
        URL.revokeObjectURL(dl.dataset.blobUrl);
        delete dl.dataset.blobUrl;
      }
      if (canExportMission()) {
        const geographic = hasGeographicEvidence() && mission.gnss_used === true;
        const exportPayload = {
          ...mission,
          frame_id: mission.frame_id || "odom",
          units: mission.units || { position: "m", yaw: "rad" },
          gnss_used: geographic,
          execution_authorized: false,
        };
        if (!geographic) {
          for (const key of Object.keys(exportPayload)) {
            if (key.endsWith("_wgs84") || key === "geographic_reference") delete exportPayload[key];
          }
        }
        const blob = new Blob([JSON.stringify(exportPayload, null, 2) + "\n"], { type: "application/json" });
        const url = URL.createObjectURL(blob);
        dl.dataset.blobUrl = url;
        dl.href = url;
        dl.download = `geozigzag_${geographic ? "wgs84" : "local"}_mission_${state.currentRunId || "custom"}.json`;
        dl.setAttribute("aria-disabled", "false");
        dl.removeAttribute("tabindex");
        dl.title = "Download GeoZigZag mission JSON";
      } else {
        dl.removeAttribute("href");
        dl.setAttribute("aria-disabled", "true");
        dl.setAttribute("tabindex", "-1");
        dl.title = state.pending
          ? "Generate an updated mission to enable export."
          : "Resolve parameter confirmations and generate a mission before exporting.";
      }
    }
  }

  function renderContractDiagnostics() {
    const box = $("surveyContractDiagnostics");
    const data = state.runData;
    if (!data) { box.textContent = ""; return; }
    const geometry = data.geometry_model || {};
    const arbitration = data.source_arbitration;
    const labels = { primary_odom: "EKF", zed_odom: "ZED", wheel_odom: "Wheel" };
    const source = labels[data.selected_odom_source] || data.selected_odom_source || "None";
    const span = geometry.longest_contiguous_observed_span_m;
    const extent = geometry.inferred_common_longitudinal_extent_m;
    const spacing = geometry.spacing_regularity_status;
    const parts = [
      `Source: ${source}${hasGeographicEvidence() ? " + RTK/GNSS" : ""}`,
      data.source_arbitration_status && `Arbitration: ${data.source_arbitration_status.replaceAll("_", " ")}`,
      Number.isFinite(span) && `Contiguous observed span: ${span.toFixed(2)} m`,
      Array.isArray(extent) && `Inferred extent: ${extent.map(value => Number(value).toFixed(2)).join(" to ")} m`,
      geometry.fragmented_longitudinal_coverage && "Fragmented observed coverage",
      spacing && `Spacing: ${spacing.replaceAll("_", " ")}`,
      geometry.spacing_corroborated_multi_gap === false && "Spacing supported by a single gap",
      excludedStructures().length > 0 && `Excluded obstacles: ${excludedStructures().length}`,
    ].filter(Boolean);
    box.innerHTML = parts.map(part => `<div>${escapeHtml(part)}</div>`).join("") +
      (arbitration ? `<details><summary>Source selection evidence</summary><pre class="job-log">${escapeHtml(JSON.stringify(arbitration, null, 2))}</pre></details>` : "");
  }

  function renderOdometryAndAssets() {
    const odomBox = $("surveyOdomSummary");
    if (odomBox) {
      const reconSources = (state.odomReconComparison && state.odomReconComparison.sources) || {};
      const streamEntries = (state.odometryComparison && state.odometryComparison.streams) || {};
      const keys = ["primary_odom", "wheel_odom", "zed_odom"];
      const rows = keys
        .map(k => {
          const s = streamEntries[k] || {};
          const r = reconSources[k] || {};
          if (!s.available && !r.available) return "";
          const len = s.relative_summary && s.relative_summary.path_length_m !== undefined ? `${Number(s.relative_summary.path_length_m).toFixed(3)} m` : "—";
          const ori = r.row_direction_deg !== undefined ? `${Number(r.row_direction_deg).toFixed(1)}°` : (r.geometry_status || "—");
          const sp = r.row_spacing_m !== undefined ? `${Number(r.row_spacing_m).toFixed(3)} m` : "—";
          const obsN = s.count !== undefined ? s.count : (r.observations !== undefined ? r.observations : 0);
          return `<tr><td>${escapeHtml(k)}</td><td>${obsN}</td><td>${len}</td><td>${escapeHtml(ori)}</td><td>${escapeHtml(sp)}</td></tr>`;
        })
        .filter(Boolean);
      odomBox.innerHTML = rows.length
        ? `<table class="odom-table"><thead><tr><th>Source</th><th>N</th><th>Path</th><th>Dir</th><th>Space</th></tr></thead><tbody>${rows.join("")}</tbody></table>`
        : `<p class="compact-note">No 3-odometry comparison loaded for this run.</p>`;
    }

    const assetBox = $("surveyAssets");
    if (assetBox) {
      const labels = [
        ["topdown_png", "Top-down PNG"],
        ["odometry_png", "Odometry PNG"],
        ["sample_rgbd_png", "RGB-D masks PNG"],
        ["report_md", "Markdown report"],
      ];
      const links = labels
        .filter(([k]) => state.availableAssets[k])
        .map(([k, lbl]) => `<a class="download" href="${escapeHtml(state.availableAssets[k])}" target="_blank" rel="noopener noreferrer">${escapeHtml(lbl)}</a>`);
      assetBox.innerHTML = links.length ? links.join("") : `<span class="compact-note">No PNG/Markdown run assets available.</span>`;
    }
  }

  function populateOverrideInputs() {
    const geom = state.geometryModel || {};
    const cfg = state.config || {};
    const plannerCfg = cfg.planner || {};
    const byStatus = state.parametersByStatus || {};
    const getCfg = (name, fallback) => {
      if (byStatus.configured && byStatus.configured[name] && byStatus.configured[name].value !== undefined) return byStatus.configured[name].value;
      if (byStatus.detected && byStatus.detected[name] && byStatus.detected[name].value !== undefined) return byStatus.detected[name].value;
      if (plannerCfg[name] !== undefined) return plannerCfg[name];
      return fallback;
    };

    if ($("surveyDirInput")) $("surveyDirInput").value = geom.row_direction_deg !== undefined ? Number(geom.row_direction_deg).toFixed(2) : "";
    if ($("surveySpacingInput")) $("surveySpacingInput").value = geom.row_spacing_m !== undefined ? Number(geom.row_spacing_m).toFixed(3) : "";
    if ($("surveyClearanceInput")) $("surveyClearanceInput").value = String(getCfg("clearance_m", 0.3));
    if ($("surveyHeadlandInput")) $("surveyHeadlandInput").value = String(getCfg("headland_m", 0.5));
    if ($("surveyStepInput")) $("surveyStepInput").value = String(getCfg("point_spacing_m", 0.5));
    if ($("surveyRobotKind")) $("surveyRobotKind").value = String(getCfg("robot_kind", "differential"));
    if ($("surveyStartCorner")) $("surveyStartCorner").value = String(getCfg("start_corner", "se"));
  }

  function renderAll({ renderParameters = false } = {}) {
    renderSvgCanvas();
    syncBoundaryEditor();
    renderMetricsAndStatus();
    if (renderParameters) window.GeoZigZagPhase2Workflow?.renderParameters();
    renderContractDiagnostics();
    renderOdometryAndAssets();
    if (window.GeoZigZagPhase2Workflow) window.GeoZigZagPhase2Workflow.renderWorkflowState();
  }

  async function loadRunsList(autoSelectFirst = false) {
    try {
      const resp = await fetch("/api/phase2/runs", { cache: "no-store" });
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const data = await resp.json();
      state.runs = data.runs || [];
      const select = $("surveyRunSelect");
      if (!select) return;
      select.innerHTML = "";
      if (!state.runs.length) {
        select.innerHTML = `<option value="">No Phase 2 runs discovered</option>`;
        renderAll();
        return;
      }
      for (const r of state.runs) {
        const opt = document.createElement("option");
        opt.value = r.run_id;
        opt.textContent = `${r.run_id} [${r.status || "?"}]`;
        select.appendChild(opt);
      }
      if (autoSelectFirst && !state.currentRunId) {
        await loadRunById(state.runs[0].run_id);
      }
    } catch (err) {
      setStatus("Run list unavailable", String(err.message || err), "warn");
    }
  }

  async function loadRunById(runId) {
    const token = ++loadToken;
    if (!runId) return;
    try {
      const resp = await fetch(`/api/phase2/runs/${encodeURIComponent(runId)}`, { cache: "no-store" });
      const data = await resp.json();
      if (token !== loadToken) return;
      if (!resp.ok) throw new Error(data.error || `HTTP ${resp.status}`);
      planning.loadPhase2Run(data);
      state.pending = false;
      state.currentRunId = runId;
      state.runData = data;
      state.geometryModel = data.geometry_model || null;
      state.proposedBoundary = hasGeographicEvidence()
        ? (data.field_boundary_wgs84?.length ? data.field_boundary_wgs84 :
          data.mission_candidate?.polygon_wgs84 || data.experimental_mission_candidate?.polygon_wgs84)
        : data.field_boundary_xy_m || data.experimental_mission_candidate?.polygon_xy_odom_m;
      state.editedBoundary = null;
      state.highlightedBoundaryVertex = null;
      state.highlightedAnchor = false;
      state.problemHighlight = null;
      editingMetricBoundary = false;
      setAnchorPicking(false);
      state.config = data.configuration || {};
      state.experimentalMissionCandidate = data.experimental_mission_candidate || null;
      state.showExperimentalMission = !data.mission_candidate && Boolean(state.experimentalMissionCandidate);
      state.parameterSummary = data.parameter_summary || null;
      state.abstentionReport = data.abstention_report || null;
      state.parametersByStatus = data.parameters_by_status || { detected: {}, inferred: {}, configured: {} };
      state.observationPoints = data.observation_points_xy || [];
      state.trajectoryPoints = data.trajectory_xy || [];
      state.odometryComparison = data.odometry_comparison || null;
      state.odomReconComparison = data.odom_reconstruction_comparison || null;
      state.availableAssets = data.available_assets || {};
      const manifestStatus = (data.manifest && data.manifest.status) || "LOADED";
      state.manifestStatus = manifestStatus;
      state.status = data.mission_candidate ? "PLANNED" : state.showExperimentalMission ? "EXPERIMENTAL_PLANNED" : manifestStatus;
      state.reason = (data.abstention_report && data.abstention_report.reason) || "";
      if ($("surveyRunSelect")) $("surveyRunSelect").value = runId;
      populateOverrideInputs();
      renderAll({ renderParameters: true });
      window.dispatchEvent(new CustomEvent("geozigzag:runloaded", { detail: state }));
    } catch (err) {
      if (token === loadToken) setStatus("Failed to load run", String(err.message || err), "err");
    }
  }

  function gatherOverrides() {
    const geom = state.geometryModel || {};
    const overrides = {};
    const numVal = id => {
      const el = $(id);
      const raw = el && el.value ? el.value.trim() : "";
      if (!raw) return null;
      const v = Number(raw);
      return Number.isFinite(v) ? v : null;
    };
    const dir = numVal("surveyDirInput");
    if (dir !== null && (geom.row_direction_deg === undefined || Math.abs(dir - Number(geom.row_direction_deg)) > 1e-6)) {
      overrides.row_direction_deg = dir;
    }
    const spacing = numVal("surveySpacingInput");
    if (spacing !== null && (geom.row_spacing_m === undefined || Math.abs(spacing - Number(geom.row_spacing_m)) > 1e-6)) {
      overrides.row_spacing_m = spacing;
    }
    for (const [id, key] of [
      ["surveyClearanceInput", "clearance_m"],
      ["surveyHeadlandInput", "headland_m"],
      ["surveyStepInput", "point_spacing_m"],
    ]) {
      const val = numVal(id);
      if (val !== null) overrides[key] = val;
    }
    if ($("surveyRobotKind") && $("surveyRobotKind").value) overrides.robot_kind = $("surveyRobotKind").value;
    if ($("surveyStartCorner") && $("surveyStartCorner").value) overrides.start_corner = $("surveyStartCorner").value;
    return overrides;
  }

  async function replanSurvey(parameterReview = null, localGeometryConfirmed = false, fieldExtentReviewed = false) {
    const token = loadToken;
    const revision = planning.getState().phase2.revision;
    const isStale = () => token !== loadToken || planning.getState().phase2.revision !== revision;
    setStatus("Planning mission…", "Checking crop-wall and turning clearances", "busy");
    try {
      const payload = state.currentRunId && parameterReview
        ? { run_id: state.currentRunId, parameter_review: parameterReview, overrides: gatherOverrides() }
        : { geometry_model: state.geometryModel, config: state.config || {}, overrides: gatherOverrides() };
      if (localGeometryConfirmed) payload.local_geometry_confirmed = true;
      if (fieldExtentReviewed) payload.field_extent_reviewed = true;
      const boundaryKey = hasGeographicEvidence() ? "field_boundary_wgs84" : "field_boundary_xy_m";
      if (state.editedBoundary && (parameterReview || localGeometryConfirmed)) {
        payload[boundaryKey] = state.editedBoundary;
      }
      const resp = await fetch("/api/phase2/plan", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      const data = await resp.json();
      if (isStale()) return { stale: true };
      if (!resp.ok) {
        const error = new Error(data.error || `HTTP ${resp.status}`);
        error.details = data;
        throw error;
      }
      state.status = data.status;
      state.reason = data.reason || "";
      state.problemHighlight = String(data.status || "").startsWith("ABSTAINED_")
        ? (describePlanningIssue(data.status, data.reason).highlight || { kind: "boundary" })
        : null;
      if (!payload[boundaryKey] && data[boundaryKey]) {
        state.proposedBoundary = data[boundaryKey];
      }
      planning.setMission("phase2", data.mission_candidate || null);
      state.pending = false;
      state.showExperimentalMission = false;
      if (data.geometry_model) state.geometryModel = data.geometry_model;
      renderAll();
      window.dispatchEvent(new CustomEvent("geozigzag:planupdated", { detail: { ok: true, data } }));
      return { ok: true, data };
    } catch (err) {
      if (isStale()) return { stale: true };
      setStatus("Re-plan failed", String(err.message || err), "err");
      const result = { ok: false, error: String(err.message || err), details: err.details || {} };
      window.dispatchEvent(new CustomEvent("geozigzag:planupdated", { detail: result }));
      return result;
    }
  }

  function loadJsonFile(file) {
    if (!file) return;
    const token = ++loadToken;
    const reader = new FileReader();
    reader.onload = () => {
      if (token !== loadToken) return;
      try {
        const parsed = JSON.parse(String(reader.result || ""));
        const imported = parsed.geometry_model || (parsed.walls ? parsed : null);
        if (!imported || !Array.isArray(imported.walls)) {
          throw new Error("JSON does not contain reconstructed walls.");
        }
        const { geographic_reference, geographic_alignment, ...geom } = imported;
        planning.loadPhase2Run({ geometry_model: geom });
        state.pending = false;
        state.currentRunId = null;
        state.proposedBoundary = null;
        state.editedBoundary = null;
        state.highlightedBoundaryVertex = null;
        state.highlightedAnchor = false;
        state.problemHighlight = null;
        editingMetricBoundary = false;
        setAnchorPicking(false);
        state.runData = null;
        $("surveyRunSelect").value = "";
        state.geometryModel = geom;
        state.abstentionReport = parsed.abstention_report || null;
        state.config = parsed.configuration || parsed.config || state.config || {};
        state.experimentalMissionCandidate = parsed.experimental_mission_candidate || null;
        state.showExperimentalMission = !parsed.mission_candidate && Boolean(state.experimentalMissionCandidate);
        state.parameterSummary = parsed.parameter_summary || null;
        state.parametersByStatus = parsed.parameters_by_status || geom.parameters_by_status || { detected: {}, inferred: {}, configured: {} };
        state.observationPoints = parsed.observation_points_xy || [];
        state.trajectoryPoints = parsed.trajectory_xy || [];
        state.odometryComparison = parsed.odometry_comparison || null;
        state.odomReconComparison = parsed.odom_reconstruction_comparison || null;
        state.availableAssets = {};
        state.status = parsed.status || geom.status || "GEOMETRY_READY";
        state.manifestStatus = state.status;
        state.reason = parsed.reason || "";
        populateOverrideInputs();
        renderAll({ renderParameters: true });
      } catch (err) {
        setStatus("Invalid JSON file", String(err.message || err), "err");
      }
    };
    reader.readAsText(file);
  }

  function bindSurveyEvents() {
    $("surveyEditMetricBoundary").addEventListener("click", () => {
      editingMetricBoundary = !editingMetricBoundary;
      renderSvgCanvas();
    });
    $("surveyResetMetricBoundary").addEventListener("click", () => window.GeoZigZagSurvey.setFieldBoundary(null));
    if ($("surveyRunSelect")) $("surveyRunSelect").addEventListener("change", event => loadRunById(event.target.value));
    if ($("surveyFileInput")) $("surveyFileInput").addEventListener("change", event => {
      const f = event.target.files && event.target.files[0];
      loadJsonFile(f);
    });
  }

  window.GeoZigZagSurvey = {
    onActivate() {
      if (window.GeoZigZagPhase2Workflow) window.GeoZigZagPhase2Workflow.onActivate();
      else if (!state.runs.length) loadRunsList(false);
    },
    renderAll,
    renderSvgCanvas,
    loadRunsList,
    loadRunById,
    replanSurvey,
    describePlanningIssue,
    getState: () => ({ ...state, missionCandidate: currentAcceptedMission() }),
    getRouteState: () => state.routeStatus,
    hasLocalEvidence: () => Boolean(state.currentRunId || state.geometryModel),
    activeMissionCandidate,
    canExportMission,
    hasGeographicEvidence,
    populateOverrideInputs,
    laneAnchorInfo,
    refreshGeometryEditor() { syncBoundaryEditor(); renderSvgCanvas(); },
    highlightBoundaryRow(index) { boundaryEditor?.highlight(index); },
    setHighlightedBoundaryVertex(index) {
      const next = index === null || index === undefined ? null : Number(index);
      if (state.highlightedBoundaryVertex === next) return;
      state.highlightedBoundaryVertex = next;
      if (!hasGeographicEvidence()) renderSvgCanvas();
      window.dispatchEvent(new CustomEvent("geozigzag:surveyhighlight", {
        detail: { vertex: state.highlightedBoundaryVertex, anchor: state.highlightedAnchor },
      }));
    },
    setHighlightedAnchor(enabled) {
      const next = Boolean(enabled);
      if (state.highlightedAnchor === next) return;
      state.highlightedAnchor = next;
      if (!hasGeographicEvidence()) renderSvgCanvas();
      window.dispatchEvent(new CustomEvent("geozigzag:surveyhighlight", {
        detail: { vertex: state.highlightedBoundaryVertex, anchor: state.highlightedAnchor },
      }));
    },
    isPickingAnchor: () => pickingAnchor,
    toggleAnchorPick() { setAnchorPicking(!pickingAnchor); },
    cancelAnchorPick() { setAnchorPicking(false); },
    pickGeographicAnchor(point) {
      setAnchorPicking(false);
      window.GeoZigZagPhase2Workflow.setAnchor(
        window.GeoZigZagCoordinates.projectWgs84(point, state.runData.geographic_reference.origin_wgs84),
      );
    },
    setFieldBoundary(boundary) {
      state.editedBoundary = boundary;
      state.problemHighlight = null;
      planning.markEdited("phase2");
      this.markMissionPending();
      syncBoundaryEditor();
      window.GeoZigZagPhase2Workflow?.renderWorkflowState();
    },
    markMissionPending() {
      state.pending = true;
      state.problemHighlight = null;
      state.status = state.manifestStatus || "REVIEW_PENDING";
      if (state.runData) state.geometryModel = state.runData.geometry_model || null;
      renderSvgCanvas();
      renderMetricsAndStatus();
    },
    showExperimentalMission(show) {
      state.showExperimentalMission = Boolean(show && state.experimentalMissionCandidate);
      renderAll();
    },
  };

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", bindSurveyEvents);
  } else {
    bindSurveyEvents();
  }
})();
