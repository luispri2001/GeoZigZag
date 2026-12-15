// Offline playback only. Keep trace input outside planner state.
(() => {
  const el = key => document.getElementById("shadow" + key);
  let rows;
  const format = (value, units) => Number.isFinite(value) ? value.toFixed(2) + units : "—";
  function show() {
    const row = rows[Number(el("Stage").value)];
    const advice = row.cases[el("Size").value];
    el("Evidence").textContent = [
      row.rgbd_pairs + " pairs", format(row.actual_distance_m, " m"),
      (row.wall_count ?? "—") + " walls", format(row.row_direction_deg, "°"),
      format(row.row_spacing_m, " m spacing"), row.blocks + " separate blocks"
    ].join(" · ");
    el("Advice").textContent = advice.status + " · " + advice.reason;
  }
  el("Stage").oninput = el("Size").onchange = show;
  el("File").onchange = async event => {
    el("Review").hidden = true;
    el("Health").textContent = "";
    try {
      const file = event.target.files[0];
      if (!file || file.size > 2000000) throw Error();
      const { name, readiness, trace } = JSON.parse(await file.text());
      const sizes = Object.keys(trace[0].cases);
      if (!sizes.length || !trace.every(row => sizes.every(key => row.cases[key]?.shadow === true))) throw Error();
      rows = trace;
      el("Health").textContent = [name, readiness.source, readiness.paired + " calibrated pairs",
        readiness.body_tf_overlap + " in TF span",
        typeof readiness.rtk === "string" ? readiness.rtk : (readiness.rtk.tier_counts?.rtk_fixed ?? "—") + " fixed epochs",
        ...readiness.issues].join(" · ");
      el("Size").replaceChildren(...sizes.map(s => new Option(s.replace("x", " × "), s)));
      el("Stage").max = rows.length - 1;
      el("Stage").value = 0;
      show();
      el("Review").hidden = false;
    } catch {
      el("Health").textContent = "Choose a Phase 2.6 trace file under 2 MB.";
    }
  };
})();
