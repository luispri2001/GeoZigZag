/* Reusable structured vertex coordinate editor shared by map and local planning geometry. */
(() => {
  "use strict";

  const DECIMAL_RE = /^[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?$/i;

  function formatNumber(value, decimals = 6, trim = false) {
    const num = Number(value);
    if (!Number.isFinite(num)) return "";
    const fixed = num.toFixed(decimals);
    return trim ? fixed.replace(/\.?0+$/, "") : fixed;
  }

  function validatePolygon(points) {
    if (points.length < 3 || points.length > 500) {
      throw new Error("Enter 3–500 vertices.");
    }
    if (new Set(points.map(point => `${point[0]},${point[1]}`)).size !== points.length) {
      throw new Error("Each vertex must be distinct. The polygon closes automatically.");
    }
    const cross = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    const separated = (a, b, c, d) => Math.max(a, b) < Math.min(c, d) || Math.max(c, d) < Math.min(a, b);
    const edges = points.map((point, index) => [point, points[(index + 1) % points.length]]);
    for (const [i, [a, b]] of edges.entries()) {
      for (let j = i + 2; j < edges.length; j += 1) {
        if (i === 0 && j === edges.length - 1) continue;
        const [c, d] = edges[j];
        if (separated(a[0], b[0], c[0], d[0]) || separated(a[1], b[1], c[1], d[1])) continue;
        if (cross(a, b, c) * cross(a, b, d) <= 0 && cross(c, d, a) * cross(c, d, b) <= 0) {
          throw new Error("Polygon edges cross or touch. Check the vertex order.");
        }
      }
    }
    if (!points.slice(2).some(point => cross(points[0], points[1], point) !== 0)) {
      throw new Error("The vertices must enclose an area.");
    }
  }

  function parseNumber(rawText, label = "Value") {
    const text = String(rawText ?? "").trim();
    if (!text || !DECIMAL_RE.test(text)) {
      throw new Error(`${label} must be a valid decimal number.`);
    }
    const value = Number(text);
    if (!Number.isFinite(value)) {
      throw new Error(`${label} must be finite.`);
    }
    return value;
  }

  function parsePair(line, geographic) {
    const values = String(line ?? "").trim().split(/\s*,\s*|\s+/);
    const pair = values.map(Number);
    if (values.length !== 2 || !values.every(value => DECIMAL_RE.test(value)) || !pair.every(Number.isFinite)) {
      throw new Error("Enter two numbers separated by a comma or space. Use decimal points.");
    }
    if (geographic && (Math.abs(pair[0]) > 85 || Math.abs(pair[1]) > 180)) {
      throw new Error("Enter latitude within ±85° and longitude within ±180°.");
    }
    return pair;
  }

  function suggestNewVertex(rows, geographic) {
    const valid = rows
      .filter(row => Array.isArray(row.raw) && Number.isFinite(row.raw[0]) && Number.isFinite(row.raw[1]))
      .map(row => row.raw);
    if (valid.length === 0) {
      return geographic ? [42.61442, -5.56352] : [0, 0];
    }
    if (valid.length === 1) {
      const step = geographic ? 0.00005 : 1.0;
      return [valid[0][0] + step, valid[0][1] + step];
    }
    const a = valid[valid.length - 1];
    const b = valid[0];
    const mx = (a[0] + b[0]) / 2;
    const my = (a[1] + b[1]) / 2;
    const dx = b[0] - a[0];
    const dy = b[1] - a[1];
    const len = Math.hypot(dx, dy);
    const bump = geographic ? 0.000015 : 0.25;
    if (len > 1e-9) {
      return [mx + (-dy / len) * bump, my + (dx / len) * bump];
    }
    return [mx + bump, my];
  }

  function mount(container, apply, options = {}) {
    const {
      title = "Vertex coordinates",
      collapsible = true,
      listId = "",
      emptyMessage = "No vertices yet. Click the map or add a vertex.",
      minVertices = 3,
      maxVertices = 500,
      onHighlight = null,
      onReset = null,
      defaultNewVertex = null,
    } = options;

    const uid = container.id || `coordEditor_${Math.random().toString(36).slice(2, 8)}`;
    const bodyHtml = `
      <div class="coord-toolbar">
        <span class="coord-frame-badge" data-role="frameBadge">WGS84 · °</span>
        <span class="coord-count" data-role="count">0 vertices</span>
        <div class="coord-toolbar-actions">
          <button type="button" class="secondary coord-mini-btn" data-role="addBtn">+ Add vertex</button>
          <button type="button" class="secondary coord-mini-btn hidden" data-role="restoreBtn">Restore</button>
        </div>
      </div>
      <div class="coord-head hidden" data-role="head" aria-hidden="true">
        <span>#</span>
        <span data-role="colA">Lat (°)</span>
        <span data-role="colB">Lon (°)</span>
        <span>Order</span>
      </div>
      <div class="coord-list" ${listId ? `id="${listId}"` : ""} data-role="list"></div>
      <div class="coord-actions">
        <button type="button" class="secondary coord-apply" data-role="applyBtn">Apply coordinates</button>
        <button type="button" class="secondary coord-reload" data-role="reloadBtn">Reload</button>
      </div>
      <p class="compact-note coord-status" data-role="status" role="status"></p>
      <details class="coord-bulk">
        <summary>Bulk paste / copy coordinates</summary>
        <div class="coord-bulk-body">
          <label for="${uid}BulkInput" data-role="bulkLabel">Paste pairs (one vertex per line, decimal points)</label>
          <textarea id="${uid}BulkInput" rows="3" spellcheck="false" data-role="bulkInput" aria-label="Bulk vertex coordinates"></textarea>
          <div class="coord-bulk-actions">
            <button type="button" class="secondary coord-mini-btn" data-role="copyBulkBtn">Copy coordinates</button>
            <button type="button" class="secondary coord-mini-btn" data-role="applyBulkBtn">Paste &amp; apply</button>
          </div>
        </div>
      </details>`;

    container.innerHTML = collapsible
      ? `<details class="advanced-panel coordinate-editor"><summary>${title}</summary><div class="advanced-body coord-editor-body">${bodyHtml}</div></details>`
      : `<div class="coordinate-editor coordinate-editor-inline"><div class="coord-editor-body">${bodyHtml}</div></div>`;

    const q = role => container.querySelector(`[data-role="${role}"]`);
    const frameBadge = q("frameBadge");
    const countBadge = q("count");
    const addBtn = q("addBtn");
    const restoreBtn = q("restoreBtn");
    const headRow = q("head");
    const colA = q("colA");
    const colB = q("colB");
    const listEl = q("list");
    const applyBtn = q("applyBtn");
    const reloadBtn = q("reloadBtn");
    const statusEl = q("status");
    const bulkLabel = q("bulkLabel");
    const bulkInput = q("bulkInput");
    const copyBulkBtn = q("copyBulkBtn");
    const applyBulkBtn = q("applyBulkBtn");

    let basis = "";
    let currentFrame = "WGS84";
    let geographic = true;
    let disabledState = false;
    let canResetState = false;
    let latestPoints = [];
    let latestSignature = "[]";
    let draftOriginSignature = "[]";
    let dirty = false;
    let highlightedIndex = null;
    let rows = [];

    const precision = () => (geographic ? 6 : 3);
    const axisLabels = () => (
      geographic
        ? ["Lat (°)", "Lon (°)", "latitude (WGS84 degrees)", "longitude (WGS84 degrees)"]
        : ["X (m)", "Y (m)", `X (${currentFrame} metres)`, `Y (${currentFrame} metres)`]
    );

    function setStatus(message, tone = "") {
      statusEl.textContent = message;
      statusEl.className = `compact-note coord-status ${tone}`.trim();
    }

    function clonePointsAsRows(points) {
      const dec = precision();
      return (points || []).map(pt => {
        const a = Number(pt[0]);
        const b = Number(pt[1]);
        return {
          raw: [a, b],
          textA: formatNumber(a, dec, false),
          textB: formatNumber(b, dec, false),
          dirtyA: false,
          dirtyB: false,
          errA: false,
          errB: false,
        };
      });
    }

    function resolveRowPoints({ strict = true } = {}) {
      const resolved = [];
      let firstError = null;
      for (let i = 0; i < rows.length; i += 1) {
        const row = rows[i];
        row.errA = false;
        row.errB = false;
        let a;
        let b;
        try {
          a = row.dirtyA ? parseNumber(row.textA, `Vertex ${i + 1} ${geographic ? "latitude" : "X"}`) : row.raw[0];
          if (geographic && Math.abs(a) > 85) {
            throw new Error(`Vertex ${i + 1}: Latitude must be within ±85°.`);
          }
        } catch (err) {
          row.errA = true;
          firstError ??= err;
        }
        try {
          b = row.dirtyB ? parseNumber(row.textB, `Vertex ${i + 1} ${geographic ? "longitude" : "Y"}`) : row.raw[1];
          if (geographic && Math.abs(b) > 180) {
            throw new Error(`Vertex ${i + 1}: Longitude must be within ±180°.`);
          }
        } catch (err) {
          row.errB = true;
          firstError ??= err;
        }
        if (!row.errA && !row.errB) resolved.push([a, b]);
      }
      if (firstError) {
        if (strict) throw firstError;
        return { points: null, error: firstError };
      }
      try {
        if (resolved.length < minVertices || resolved.length > maxVertices) {
          throw new Error(`Enter ${minVertices}–${maxVertices} vertices.`);
        }
        if (minVertices >= 3) validatePolygon(resolved);
      } catch (err) {
        if (strict) throw err;
        return { points: resolved, error: err };
      }
      return { points: resolved, error: null };
    }

    function syncBulkBox() {
      const lines = rows.map(row => {
        const a = row.dirtyA ? row.textA.trim() : row.raw[0];
        const b = row.dirtyB ? row.textB.trim() : row.raw[1];
        return `${a}, ${b}`;
      });
      bulkInput.value = lines.join("\n");
    }

    function updateValidationIndicators() {
      const check = rows.length ? resolveRowPoints({ strict: false }) : { points: [], error: null };
      listEl.querySelectorAll(".coord-row").forEach((rowEl, idx) => {
        const row = rows[idx];
        if (!row) return;
        const [inputA, inputB] = rowEl.querySelectorAll("input");
        const invalid = Boolean(row.errA || row.errB);
        rowEl.classList.toggle("coord-row-invalid", invalid);
        inputA.setAttribute("aria-invalid", row.errA ? "true" : "false");
        inputB.setAttribute("aria-invalid", row.errB ? "true" : "false");
      });
      if (check.error && (dirty || rows.length >= minVertices)) {
        setStatus(check.error.message, "err");
      } else if (dirty) {
        setStatus(
          draftOriginSignature !== latestSignature
            ? "The map changed. Reload coordinates before applying."
            : "Unsaved vertex changes. Apply coordinates to update geometry.",
          draftOriginSignature !== latestSignature ? "warn" : "pending"
        );
      }
      applyBtn.disabled = disabledState || rows.length < minVertices || Boolean(check.error);
      applyBtn.classList.toggle("coord-apply-pending", dirty && !applyBtn.disabled);
    }

    function emitHighlight(index) {
      highlightedIndex = index;
      listEl.querySelectorAll(".coord-row").forEach((el, idx) => {
        el.classList.toggle("coord-row-highlighted", idx === index);
      });
      if (typeof onHighlight === "function") onHighlight(index);
    }

    function renderRows({ focusSelector = null } = {}) {
      const [hA, hB, labelA, labelB] = axisLabels();
      frameBadge.textContent = geographic ? "WGS84 · lat, lon (°)" : `${currentFrame} · X, Y (m)`;
      countBadge.textContent = `${rows.length} ${rows.length === 1 ? "vertex" : "vertices"}`;
      colA.textContent = hA;
      colB.textContent = hB;
      headRow.classList.toggle("hidden", rows.length === 0);
      restoreBtn.classList.toggle("hidden", !(onReset && canResetState));
      restoreBtn.disabled = disabledState;
      addBtn.disabled = disabledState || rows.length >= maxVertices;
      reloadBtn.disabled = disabledState || (!dirty && latestPoints.length === rows.length);
      bulkLabel.textContent = geographic
        ? "Latitude, longitude (WGS84 degrees), one vertex per line"
        : `X, Y (${currentFrame} metres), one vertex per line`;
      bulkInput.disabled = disabledState;
      applyBulkBtn.disabled = disabledState;

      if (!rows.length) {
        listEl.innerHTML = `<div class="coord-empty">${emptyMessage}</div>`;
        syncBulkBox();
        updateValidationIndicators();
        return;
      }

      listEl.innerHTML = "";
      rows.forEach((row, index) => {
        const rowEl = document.createElement("div");
        rowEl.className = "vrow coord-row";
        rowEl.dataset.vertexIndex = String(index);
        if (highlightedIndex === index) rowEl.classList.add("coord-row-highlighted");

        const num = document.createElement("span");
        num.className = "vrow-num coord-num";
        num.textContent = String(index + 1);

        const inputA = document.createElement("input");
        inputA.type = "text";
        inputA.inputMode = "decimal";
        inputA.id = `${uid}V${index + 1}A`;
        inputA.value = row.textA;
        inputA.disabled = disabledState;
        inputA.setAttribute("aria-label", `Vertex ${index + 1} ${labelA}`);
        inputA.addEventListener("input", () => {
          row.textA = inputA.value;
          row.dirtyA = true;
          dirty = true;
          syncBulkBox();
          updateValidationIndicators();
        });
        inputA.addEventListener("keydown", event => {
          if (event.key === "Enter") { event.preventDefault(); applyCurrentRows(); }
        });

        const inputB = document.createElement("input");
        inputB.type = "text";
        inputB.inputMode = "decimal";
        inputB.id = `${uid}V${index + 1}B`;
        inputB.value = row.textB;
        inputB.disabled = disabledState;
        inputB.setAttribute("aria-label", `Vertex ${index + 1} ${labelB}`);
        inputB.addEventListener("input", () => {
          row.textB = inputB.value;
          row.dirtyB = true;
          dirty = true;
          syncBulkBox();
          updateValidationIndicators();
        });
        inputB.addEventListener("keydown", event => {
          if (event.key === "Enter") { event.preventDefault(); applyCurrentRows(); }
        });

        const controls = document.createElement("div");
        controls.className = "coord-row-controls";

        const upBtn = document.createElement("button");
        upBtn.type = "button";
        upBtn.className = "icon-btn coord-row-btn";
        upBtn.textContent = "↑";
        upBtn.dataset.action = "up";
        upBtn.disabled = disabledState || index === 0;
        upBtn.setAttribute("aria-label", `Move vertex ${index + 1} up`);
        upBtn.addEventListener("click", () => moveRow(index, -1));

        const downBtn = document.createElement("button");
        downBtn.type = "button";
        downBtn.className = "icon-btn coord-row-btn";
        downBtn.textContent = "↓";
        downBtn.dataset.action = "down";
        downBtn.disabled = disabledState || index === rows.length - 1;
        downBtn.setAttribute("aria-label", `Move vertex ${index + 1} down`);
        downBtn.addEventListener("click", () => moveRow(index, 1));

        const removeBtn = document.createElement("button");
        removeBtn.type = "button";
        removeBtn.className = "icon-btn coord-row-btn danger";
        removeBtn.textContent = "×";
        removeBtn.dataset.action = "remove";
        removeBtn.disabled = disabledState || rows.length <= 1;
        removeBtn.setAttribute("aria-label", `Remove vertex ${index + 1}`);
        removeBtn.addEventListener("click", () => removeRow(index));

        controls.append(upBtn, downBtn, removeBtn);
        rowEl.append(num, inputA, inputB, controls);

        rowEl.addEventListener("mouseenter", () => emitHighlight(index));
        rowEl.addEventListener("mouseleave", event => {
          if (!rowEl.contains(event.relatedTarget) && !rowEl.contains(document.activeElement)) emitHighlight(null);
        });
        rowEl.addEventListener("focusin", () => emitHighlight(index));
        rowEl.addEventListener("focusout", event => {
          if (!rowEl.contains(event.relatedTarget)) emitHighlight(null);
        });
        listEl.append(rowEl);
      });

      syncBulkBox();
      updateValidationIndicators();
      if (focusSelector) {
        container.querySelector(focusSelector)?.focus({ preventScroll: true });
      }
    }

    function reload() {
      rows = clonePointsAsRows(latestPoints);
      draftOriginSignature = latestSignature;
      dirty = false;
      setStatus("");
      renderRows();
    }

    function moveRow(index, delta) {
      const target = index + delta;
      if (target < 0 || target >= rows.length) return;
      [rows[index], rows[target]] = [rows[target], rows[index]];
      dirty = true;
      const action = delta < 0 ? "up" : "down";
      renderRows({ focusSelector: `[data-vertex-index="${target}"] [data-action="${action}"]` });
    }

    function removeRow(index) {
      if (rows.length <= 1) return;
      rows.splice(index, 1);
      dirty = true;
      const nextIdx = Math.min(index, rows.length - 1);
      renderRows({ focusSelector: `[data-vertex-index="${nextIdx}"] input` });
    }

    function addRow() {
      if (rows.length >= maxVertices) return;
      const nextPt = typeof defaultNewVertex === "function"
        ? defaultNewVertex(rows.map(r => r.raw), geographic)
        : suggestNewVertex(rows, geographic);
      const dec = precision();
      rows.push({
        raw: [Number(nextPt[0]), Number(nextPt[1])],
        textA: formatNumber(nextPt[0], dec, false),
        textB: formatNumber(nextPt[1], dec, false),
        dirtyA: true,
        dirtyB: true,
        errA: false,
        errB: false,
      });
      dirty = true;
      const newIndex = rows.length - 1;
      renderRows({ focusSelector: `[data-vertex-index="${newIndex}"] input` });
    }

    function applyCurrentRows() {
      try {
        if (dirty && draftOriginSignature !== latestSignature) {
          throw new Error("The map changed. Reload coordinates before applying.");
        }
        const { points } = resolveRowPoints({ strict: true });
        dirty = false;
        latestPoints = points.map(p => [p[0], p[1]]);
        latestSignature = JSON.stringify(latestPoints);
        draftOriginSignature = latestSignature;
        apply(points);
        reload();
        setStatus("Coordinates applied.", "ok");
      } catch (error) {
        renderRows();
        setStatus(error.message, "err");
      }
    }

    addBtn.addEventListener("click", addRow);
    reloadBtn.addEventListener("click", reload);
    applyBtn.addEventListener("click", applyCurrentRows);
    restoreBtn.addEventListener("click", () => {
      if (typeof onReset === "function") {
        dirty = false;
        setStatus("");
        onReset();
      }
    });

    copyBulkBtn.addEventListener("click", async () => {
      syncBulkBox();
      try {
        if (navigator.clipboard?.writeText) {
          await navigator.clipboard.writeText(bulkInput.value);
        } else {
          bulkInput.select();
          document.execCommand?.("copy");
        }
        setStatus(`Copied ${rows.length} vertex pair(s).`, "ok");
      } catch (_) {
        bulkInput.select();
        setStatus("Selected coordinates for copying.", "ok");
      }
    });

    applyBulkBtn.addEventListener("click", () => {
      try {
        const points = bulkInput.value.split(/\r?\n/).flatMap((line, index) => {
          if (!line.trim()) return [];
          try { return [parsePair(line, geographic)]; }
          catch (error) { throw new Error(`Line ${index + 1}. ${error.message}`); }
        });
        if (minVertices >= 3) validatePolygon(points);
        dirty = false;
        latestPoints = points.map(p => [p[0], p[1]]);
        latestSignature = JSON.stringify(latestPoints);
        draftOriginSignature = latestSignature;
        apply(points);
        reload();
        setStatus(`Applied ${points.length} pasted coordinates.`, "ok");
      } catch (error) {
        setStatus(error.message, "err");
      }
    });

    return {
      sync(points = [], { frame = "WGS84", context = frame, disabled = false, canReset = false } = {}) {
        const clean = Array.isArray(points) ? points.map(p => [Number(p[0]), Number(p[1])]) : [];
        const sig = JSON.stringify(clean);
        const frameChanged = currentFrame !== frame;
        currentFrame = frame;
        geographic = frame === "WGS84";
        disabledState = Boolean(disabled);
        canResetState = Boolean(canReset);
        const prevSignature = latestSignature;
        latestPoints = clean;
        latestSignature = sig;
        if (basis !== context || frameChanged || !dirty) {
          const changedExternally = basis !== context || frameChanged || prevSignature !== sig;
          basis = context;
          rows = clonePointsAsRows(clean);
          draftOriginSignature = sig;
          dirty = false;
          if (changedExternally) setStatus("");
        } else if (draftOriginSignature !== sig) {
          setStatus("The map changed. Reload coordinates before applying.", "warn");
        }
        renderRows();
      },
      highlight(index) {
        highlightedIndex = index === null || index === undefined ? null : index;
        listEl.querySelectorAll(".coord-row").forEach((el, idx) => {
          el.classList.toggle("coord-row-highlighted", idx === highlightedIndex);
        });
      },
    };
  }

  // Same field-scale WGS84 projection as geozigzag.geometry.
  function localProjection(originLatitude) {
    const radians = Math.PI / 180;
    const latitude = originLatitude * radians;
    const eccentricitySquared = 6.6943799901413165e-3;
    const denominator = Math.sqrt(1 - eccentricitySquared * Math.sin(latitude) ** 2);
    return [
      radians * 6378137 * Math.cos(latitude) / denominator,
      radians * 6378137 * (1 - eccentricitySquared) / denominator ** 3,
    ];
  }
  function projectWgs84([lat, lon], [originLat, originLon]) {
    const [east, north] = localProjection(originLat);
    return [(lon - originLon) * east, (lat - originLat) * north];
  }
  function unprojectWgs84([x, y], [originLat, originLon]) {
    const [east, north] = localProjection(originLat);
    return [originLat + y / north, originLon + x / east];
  }

  window.GeoZigZagCoordinates = {
    mount,
    parseNumber,
    parsePair,
    formatNumber,
    validatePolygon,
    projectWgs84,
    unprojectWgs84,
  };
})();
