"""Generate a structured Markdown evaluation report for Wildboar 2 field survey runs."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def generate_field_evaluation_report(
    *,
    run_dir: Path,
    source_bag: Path,
    source_db3_sha256: str | None,
    frame_data: dict[str, Any],
    odom_report: dict[str, Any],
    field_result: dict[str, Any],
    viz_paths: dict[str, Any],
    out_path: Path | None = None,
    odom_recon_comparison: dict[str, Any] | None = None,
    gnss_quality: dict[str, Any] | None = None,
    gnss_localization: dict[str, Any] | None = None,
) -> Path:
    """Write ``FIELD_EVALUATION_REPORT.md`` inside ``run_dir``."""
    target = out_path or (run_dir / "FIELD_EVALUATION_REPORT.md")
    if target.exists():
        raise FileExistsError(f"Refusing to overwrite field evaluation report: {target}")

    def _rel_asset(key: str, default_rel: str) -> str:
        raw = viz_paths.get(key)
        if not raw:
            return default_rel
        p = Path(str(raw))
        try:
            return str(p.relative_to(run_dir))
        except ValueError:
            return str(p)
    counts = frame_data.get("counts", {})
    endpoint_classes = frame_data.get("endpoint_class_counts", {})
    status = field_result.get("status", "UNKNOWN")
    gnss_used = bool((gnss_localization or {}).get("gnss_used", False))
    strategy = str((gnss_localization or {}).get("selected_strategy", "local_odom_only"))

    lines: list[str] = [
        "# GeoZigZag Phase 2 — Informe de Evaluación de Campo (Jabalí 2)",
        "",
        f"- **Estado del pipeline:** `{status}`",
        f"- **Estrategia de localización:** `{strategy}` (`gnss_used={str(gnss_used).lower()}`)",
        f"- **Directorio de ejecución:** `{run_dir}`",
        f"- **Rosbag fuente:** `{source_bag}`",
        f"- **DB3 SHA-256:** `{source_db3_sha256 or 'n/a'}`",
        f"- **Guardas de seguridad:** `physical_robot_accessed=false`, `gnss_used={str(gnss_used).lower()}`, `ground_truth_used_as_reconstruction_or_planner_input=false`",
        "",
    ]
    if gnss_quality or gnss_localization:
        gq = gnss_quality or {}
        gl = gnss_localization or {}
        tc = gq.get("tier_counts", {})
        geo_ref = gl.get("geographic_reference") or {}
        lines.extend([
            "## 0. GNSS/RTK, calidad y georreferenciación WGS84/ENU",
            "",
            f"- **Disponibilidad GNSS:** `{gq.get('counts', {}).get('accepted_epochs', 0)}/{gq.get('counts', {}).get('total_epochs', 0)}` épocas aceptadas "
            f"(`disponibilidad={gq.get('availability_fraction', 0.0):.1%}`, tier dominante=`{gq.get('dominant_usable_tier', 'n/a')}`)",
            f"- **Desglose por calidad:** `rtk_fixed={tc.get('rtk_fixed', 0)}`, `rtk_float={tc.get('rtk_float', 0)}`, "
            f"`standard_gnss={tc.get('standard_gnss', 0)}`, `invalid={tc.get('invalid', 0)}`, `unknown={tc.get('unknown', 0)}`, "
            f"cortes (`outages`)={gq.get('counts', {}).get('outage_intervals', 0)} (`{gq.get('total_outage_s', 0.0):.2f} s`)",
            f"- **Rechazos registrados:** `{gq.get('rejection_reasons', {})}`",
        ])
        if gl.get("fallback_reason"):
            lines.append(f"- **Motivo de fallback local:** `{gl['fallback_reason']}`")
        if geo_ref.get("valid"):
            lines.extend([
                f"- **Origen local ENU (WGS84):** `{geo_ref.get('origin_wgs84')}` (fuente odometría: `{gl.get('selected_odom_source')}`)",
                f"- **Incertidumbre de alineación:** `Δψ = {geo_ref.get('yaw_offset_deg'):.3f}° ± {geo_ref.get('yaw_uncertainty_deg'):.3f}°`, "
                f"`RMSE = {geo_ref.get('alignment_rmse_m'):.4f} m`, `σ_trans = {geo_ref.get('translation_uncertainty_m'):.4f} m`",
                f"- **Lever arm antena (`base_link -> ublox`):** `{geo_ref.get('lever_arm_applied_xyz_m')}` (fuente: `{geo_ref.get('lever_arm_source')}`)",
            ])
        gnss_png_rel = _rel_asset("gnss_trajectory_png", "")
        if gnss_png_rel:
            lines.extend(["", f"![Alineación GNSS/RTK en ENU]({gnss_png_rel})"])
        arb = gl.get("source_arbitration") or {}
        arb_cands = arb.get("candidates") or {}
        if arb_cands:
            lines.extend([
                "",
                f"### 0.1 Arbitraje de fuentes de localización (`{arb.get('policy', 'evidence_based')}` -> `{arb.get('status')}`)",
                "",
                f"- **Motivo de selección/abstención:** {arb.get('selection_reason')}",
                "",
                "| Fuente | Creíble | Score | RMSE (m) | Cob. odom | Cob. GNSS | Tilt fail | Outage coast (m) | Geometría | Rechazos |",
                "|---|---|---:|---:|---:|---:|---:|---:|---|---|",
            ])
            for c_key in arb.get("ranking", list(arb_cands.keys())):
                c = arb_cands.get(c_key, {})
                m = c.get("metrics", {})
                rmse_txt = f"{m['final_rmse_m']:.4f}" if isinstance(m.get("final_rmse_m"), (int, float)) else "-"
                oa_txt = f"{m['odom_availability_fraction']:.2f}" if isinstance(m.get("odom_availability_fraction"), (int, float)) else "-"
                gc_txt = f"{m['gnss_epoch_coverage_fraction']:.2f}" if isinstance(m.get("gnss_epoch_coverage_fraction"), (int, float)) else "-"
                tf_txt = f"{m['attitude_failure_fraction']:.2f}" if isinstance(m.get("attitude_failure_fraction"), (int, float)) else "-"
                uc_txt = f"{m['unbridged_outage_coast_m']:.2f}" if isinstance(m.get("unbridged_outage_coast_m"), (int, float)) else "-"
                rej = ", ".join(c.get("rejection_reasons") or []) or "-"
                lines.append(
                    f"| `{c_key}` | {c.get('credible')} | {c.get('total_score', 0.0):.3f} | "
                    f"{rmse_txt} | {oa_txt} | {gc_txt} | {tf_txt} | {uc_txt} | `{c.get('geometry_status')}` | `{rej}` |"
                )
        lines.append("")

    lines.extend([
        "## 1. Trayectoria de las tres fuentes de odometría (base_link equivalente alineada en t0)",
        "",
        "| Fuente | Topic | Frame → Child nativo | Muestras | Frecuencia (Hz) | Longitud (m) | Desplazamiento neto (m) | ΔYaw final (°) |",
        "|---|---|---|---:|---:|---:|---:|---:|",
    ])

    for key, label in (
        ("primary_odom", "Principal (EKF)"),
        ("wheel_odom", "Ruedas"),
        ("zed_odom", "Visual ZED (VIO)"),
    ):
        s = odom_report.get("streams", {}).get(key, {})
        if not s.get("available"):
            lines.append(f"| {label} | `{s.get('topic', 'n/a')}` | no disponible | 0 | - | - | - | - |")
            continue
        f_id = ", ".join(s.get("frame_ids", {}).keys()) or "?"
        c_id = ", ".join(s.get("child_frame_ids", {}).keys()) or "?"
        rel = s.get("relative_summary", {})
        hz = f"{s['rate_hz']:.2f}" if s.get("rate_hz") is not None else "n/a"
        lines.append(
            f"| {label} | `{s['topic']}` | `{f_id} → {c_id}` | {s['count']} | {hz} | "
            f"{rel.get('path_length_m', 0.0):.4f} | {rel.get('net_displacement_m', 0.0):.4f} | "
            f"{rel.get('final_yaw_deg', 0.0):.2f} |"
        )

    tf_cons = odom_report.get("primary_odom_vs_tf_consistency", {})
    lines.extend([
        "",
        f"- Consistencia `/wildboar2/odom` vs `/tf` (`odom → base_footprint`): "
        f"{tf_cons.get('shared_stamps', 0)}/{tf_cons.get('primary_count', 0)} timestamps compartidos, "
        f"residuo máximo `{tf_cons.get('max_abs_pose_residual')}`.",
    ])
    for comp_key, label in (
        ("wheel_odom_vs_primary_odom", "Ruedas vs Principal (alineada en `base_link`)"),
        ("zed_odom_vs_primary_odom", "ZED vs Principal (convertida `zed_camera_link → base_link` y alineada en `t0`)"),
        ("wheel_odom_vs_zed_odom", "Ruedas vs ZED (alineadas en `base_link` en `t0`)"),
    ):
        c = odom_report.get("relative_base_comparisons", {}).get(comp_key, {})
        if c.get("matched_samples", 0) > 0:
            xy = c["xy_error_m"]
            yaw = c["abs_yaw_error_deg"]
            z_err = c.get("z_error_m")
            z_txt = f", Z RMSE `{z_err['rmse']:.4f} m`" if isinstance(z_err, dict) else ""
            ratio = c.get("path_length_ratio")
            ratio_txt = f", razón longitud `{ratio:.4f}`" if isinstance(ratio, (int, float)) else ""
            lines.append(
                f"- **{label}:** {c['matched_samples']} muestras, "
                f"XY RMSE `{xy['rmse']:.4f} m` (máx `{xy['max']:.4f} m`){z_txt}, "
                f"Yaw RMSE `{yaw['rmse']:.3f}°` (máx `{yaw['max']:.3f}°`){ratio_txt}."
            )
    odom_png_rel = _rel_asset("odometry_png", "odometry/odometry_comparison.png")
    topdown_png_rel = _rel_asset("topdown_png", "visualizations/topdown_reconstruction.png")
    topdown_svg_rel = _rel_asset("topdown_svg", "visualizations/topdown_reconstruction.svg")
    sample_rgbd_rel = _rel_asset("sample_rgbd_panels", "visualizations/sample_rgbd_panels.png")
    lines.extend([
        "",
        f"![Comparación de odometrías]({odom_png_rel})",
        "",
        "### 1.2 Comparación de reconstrucción geométrica por fuente de odometría",
        "",
    ])
    recon_sources = (odom_recon_comparison or {}).get("sources", {})
    if recon_sources:
        lines.extend([
            "| Fuente | Topic | Modo | Estado geometría | Obs. | Paredes | Orientación (°) | Separación (m) | RMSE medio (m) | Extremos obs/inf | Δ Orientación (°) | Δ Separación (m) |",
            "|---|---|---|---|---:|---:|---:|---:|---:|---|---:|---:|",
        ])
        for key, label in (
            ("primary_odom", "Principal (EKF)"),
            ("wheel_odom", "Ruedas"),
            ("zed_odom", "Visual ZED"),
            ("gnss_assisted", "Asistida por GNSS/RTK (ENU)"),
        ):
            s = recon_sources.get(key)
            if not s:
                continue
            deltas = s.get("deltas_vs_primary", {})
            ori_txt = f"{s['row_direction_deg']:.2f}" if "row_direction_deg" in s else "-"
            sp_txt = f"{s['row_spacing_m']:.4f}" if "row_spacing_m" in s else "-"
            rmse_txt = f"{s['mean_line_rmse_m']:.4f}" if s.get("mean_line_rmse_m") is not None else "-"
            ep_txt = (
                f"{s.get('observed_endpoints', 0)}/{s.get('inferred_endpoints', 0)}"
                if "observed_endpoints" in s
                else "-"
            )
            d_ori = f"{deltas['orientation_delta_deg']:.2f}" if "orientation_delta_deg" in deltas else "0.00" if key == "primary_odom" and "row_direction_deg" in s else "-"
            d_sp = f"{deltas['row_spacing_delta_m']:+.4f}" if "row_spacing_delta_m" in deltas else "0.0000" if key == "primary_odom" and "row_spacing_m" in s else "-"
            lines.append(
                f"| {label} | `{s.get('topic', 'n/a')}` | `{s.get('odom_source', 'n/a')}` | "
                f"`{s.get('geometry_status', 'n/a')}` | {s.get('observations', 0)} | "
                f"{s.get('wall_count', '-')} | {ori_txt} | {sp_txt} | {rmse_txt} | "
                f"{ep_txt} | {d_ori} | {d_sp} |"
            )
    else:
        lines.append("- Comparación multi-odometría omitida o deshabilitada.")
    lines.extend([
        "",
        "## 2. Observaciones RGB-D proyectadas",
        "",
        f"- **Pares RGB-D sincronizados:** {counts.get('paired_frames', 0)} "
        f"(CameraInfo exactos: {counts.get('exact_camera_info_frame_pairs', 0)}, "
        f"TF resueltos en `{frame_data.get('odom_frame', 'odom')}`: {counts.get('tf_resolved_frames', 0)})",
        f"- **Encodings observados:** RGB `{frame_data.get('rgb_encodings', {})}`, Depth `{frame_data.get('depth_encodings', {})}`",
        f"- **Modo de segmentación:** `{frame_data.get('segmentation_mode', 'hsv')}`",
        f"- **Segmentos de línea extraídos:** {counts.get('observations', 0)} "
        f"(puntos proyectados: {counts.get('observed_line_points', 0)})",
        "",
        f"![Muestras RGB-D y máscara]({sample_rgbd_rel})",
        "",
        "## 3. Reconstrucción cenital del campo",
        "",
        f"![Reconstrucción cenital del campo]({topdown_png_rel})",
        "",
        f"- Archivo vectorial: `{topdown_svg_rel}`",
        "",
        "## 4. Orientación, separación, número y longitud estimada de las paredes",
        "",
    ])

    geom = field_result.get("geometry_model")
    if geom:
        lines.extend([
            f"- **Orientación (`{geom.get('row_direction_status')}`):** `{geom['row_direction_deg']:.2f}°`",
            f"- **Número de paredes detectadas:** `{geom['wall_count']}` (carriles inferidos: `{geom['lane_count']}`)",
            f"- **Separación media entre paredes:** `{geom['row_spacing_m']:.4f} m` (RMS `{geom['spacing_residual_rms_m']:.4f} m`)",
            f"- **Solapamiento longitudinal común:** `[{geom['common_longitudinal_extent_m'][0]:.2f}, {geom['common_longitudinal_extent_m'][1]:.2f}] m` "
            f"(longitud `{geom['common_longitudinal_extent_m'][1] - geom['common_longitudinal_extent_m'][0]:.2f} m`)",
            "",
            "| Pared | Offset normal (m) | Intervalo s (m) | Longitud estimada (m) | Observaciones | RMSE línea (m) |",
            "|---:|---:|---|---:|---:|---:|",
        ])
        for w in geom.get("walls", []):
            s0, s1 = w["s_interval_m"]
            lines.append(
                f"| W{w['wall_index']} | {w['offset_m']:.3f} | [{s0:.2f}, {s1:.2f}] | "
                f"{s1 - s0:.2f} | {w['observation_count']} | {w['line_rmse_m']:.4f} |"
            )
    else:
        lines.append(f"- **Sin reconstrucción geométrica aceptada (`{status}`):** {field_result.get('reason', 'sin detalles')}")
        families = field_result.get("diagnostics", {}).get("orientation_families", [])
        if families:
            lines.append("- Familias de orientación candidatas:")
            for fam in families[:5]:
                lines.append(
                    f"  - `{fam['angle_deg']:.1f}°`: {fam['wall_count']} paredes, "
                    f"{fam['observation_count']} observaciones, span total `{fam['total_wall_span_m']:.2f} m`"
                )

    lines.extend([
        "",
        "## 5. Incertidumbre y evidencias de los extremos físicos",
        "",
        f"- **Conteo global de terminales en observaciones RGB-D:** `{endpoint_classes}`",
        "",
    ])
    if geom:
        lines.extend([
            f"- **Todos los extremos observados directamente:** `{geom.get('endpoints_all_observed')}`",
            "",
            "| Pared | Inicio (estado / σ 1σ m) | Fin (estado / σ 1σ m) |",
            "|---:|---|---|",
        ])
        for w in geom.get("walls", []):
            st = w.get("endpoint_status", ["inferred", "inferred"])
            unc = w.get("endpoint_uncertainty_1sigma_m", [None, None])
            s_unc_txt = f"`{unc[0]:.3f}` m" if unc[0] is not None else "`n/a (inferred)`"
            e_unc_txt = f"`{unc[1]:.3f}` m" if unc[1] is not None else "`n/a (inferred)`"
            lines.append(
                f"| W{w['wall_index']} | `{st[0]}` (σ={s_unc_txt}) | `{st[1]}` (σ={e_unc_txt}) |"
            )
    else:
        lines.append("- No hay paredes aceptadas sobre las que evaluar extremos físicos.")

    lines.extend([
        "",
        "## 6. Parámetros enviados al planner (detectados, inferidos y configurados)",
        "",
    ])
    params = (geom or field_result).get("parameters_by_status", {})
    for group_key, title in (("detected", "Detectados"), ("inferred", "Inferidos"), ("configured", "Configurados")):
        group = params.get(group_key, {})
        lines.append(f"### {title}")
        if not group:
            lines.append("- Ninguno.")
        else:
            for name, entry in group.items():
                val = entry.get("value")
                unc = entry.get("uncertainty")
                unc_txt = f" (σ/RMS={unc})" if unc is not None else ""
                lines.append(f"- `{name}` = `{val}`{unc_txt} — fuente: {entry.get('source')}")
        lines.append("")

    planner_req = field_result.get("planner_request")
    if planner_req:
        lines.extend([
            "```json",
            json.dumps({
                "frame_id": planner_req.get("frame_id"),
                "row_spacing_m": planner_req.get("row_spacing_m"),
                "row_direction_deg": planner_req.get("row_direction_deg"),
                "lane_count": planner_req.get("lane_count"),
                "point_spacing_m": planner_req.get("point_spacing_m"),
                "start_corner": planner_req.get("start_corner"),
                "crop_wall_count": len(planner_req.get("crop_walls_xy") or planner_req.get("crop_walls") or []),
                "robot": planner_req.get("robot"),
            }, indent=2),
            "```",
            "",
        ])

    lines.extend([
        "## 7. Visualización de la misión generada",
        "",
    ])
    mission = field_result.get("mission_candidate")
    if status == "PLANNED" and mission:
        lines.extend([
            f"- **Estado de misión:** `{mission['status']}` (`execution_authorized={mission['execution_authorized']}`)",
            f"- **Carriles planificados:** `{mission['row_count']}`, **Waypoints:** `{mission['waypoint_count']}`, "
            f"**Longitud de ruta:** `{mission['route_length_m']:.2f} m`",
            f"- **Holgura mínima a paredes reconstruidas:** `{mission['minimum_wall_clearance_m']:.3f} m`",
            "- **Artefacto de misión:** `planning/mission_candidate.json`",
            "- La ruta completa sobre las paredes reconstruidas se muestra en `visualizations/topdown_reconstruction.png`.",
        ])
    else:
        lines.append(
            f"- **Misión no generada:** la geometría no superó los criterios de aceptación (`{status}`). "
            f"Detalle en `planning/abstention_report.json`."
        )

    target.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return target
