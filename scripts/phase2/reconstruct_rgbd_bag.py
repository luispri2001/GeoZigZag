#!/usr/bin/env python3
"""Offline RGB-D adapter and call into the preserved field-survey estimator."""

import bisect
import json
import math
import os
import sys
from collections import Counter
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import rosbag2_py
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp
from tf2_ros import Buffer

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT))
BAG = Path(os.environ.get(
    "GEOZIGZAG_SOURCE_BAG",
    "/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-NOM-SIM-001/rosbag/baseline_seed7_complete_headland_attempt_005",
)).expanduser().resolve()
OUT = Path(os.environ.get(
    "GEOZIGZAG_RECONSTRUCTION_OUT",
    "/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-P2-RECON-001/nominal_selected/replay",
)).expanduser().resolve()
BAG_GATE_ENV = os.environ.get("GEOZIGZAG_BAG_GATE")
BAG_GATE = Path(BAG_GATE_ENV).expanduser().resolve() if BAG_GATE_ENV else None
RGB_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_RGB", "/wildboar_sim/camera/rgb/image_rect_color")
DEPTH_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_DEPTH", "/wildboar_sim/camera/depth/depth_registered")
RGB_INFO_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_RGB_INFO", "/wildboar_sim/camera/rgb/camera_info")
DEPTH_INFO_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_DEPTH_INFO", "/wildboar_sim/camera/depth/camera_info")
ODOM_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_ODOM", "/wildboar_sim/odom")
IMU_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_IMU", "/wildboar2/imu")
ODOM_SOURCE = os.environ.get("GEOZIGZAG_ODOM_SOURCE", "tf").strip().lower()
ODOM_INTERP_MAX_GAP_NS = int(os.environ.get("GEOZIGZAG_ODOM_INTERP_MAX_GAP_NS", "100000000"))
ODOM_ALIGN_TO_TF = os.environ.get("GEOZIGZAG_ODOM_ALIGN_TO_TF", "1").strip().lower() not in {"0", "false", "no"}
MAX_ATTITUDE_TILT_DEG = float(os.environ.get("GEOZIGZAG_MAX_ATTITUDE_TILT_DEG", "35.0"))
RUN_PRELIMINARY_ESTIMATOR = os.environ.get("GEOZIGZAG_RUN_PRELIMINARY_ESTIMATOR", "1").strip().lower() not in {"0", "false", "no"}


def _quat_valid_and_normalized(q_xyzw) -> tuple[float, float, float, float] | None:
    try:
        vals = [float(v) for v in q_xyzw]
    except (TypeError, ValueError):
        return None
    if len(vals) != 4 or not all(math.isfinite(v) for v in vals):
        return None
    norm = math.sqrt(sum(v * v for v in vals))
    if not (0.5 <= norm <= 1.5):
        return None
    return tuple(v / norm for v in vals)


def _compute_planar_se2_z_align(
    mat_tf_child: np.ndarray,
    mat_odom_child: np.ndarray,
) -> tuple[np.ndarray, float]:
    """Compute planar SE(2)+Z transform aligning native odom to TF without introducing roll/pitch."""
    yaw_tf = float(Rotation.from_matrix(mat_tf_child[:3, :3]).as_euler("xyz")[2])
    yaw_odom = float(Rotation.from_matrix(mat_odom_child[:3, :3]).as_euler("xyz")[2])
    dpsi = float(np.arctan2(np.sin(yaw_tf - yaw_odom), np.cos(yaw_tf - yaw_odom)))
    c = float(np.cos(dpsi))
    s = float(np.sin(dpsi))
    ox, oy, oz = float(mat_odom_child[0, 3]), float(mat_odom_child[1, 3]), float(mat_odom_child[2, 3])
    tx_tf, ty_tf, tz_tf = float(mat_tf_child[0, 3]), float(mat_tf_child[1, 3]), float(mat_tf_child[2, 3])
    tx = tx_tf - (c * ox - s * oy)
    ty = ty_tf - (s * ox + c * oy)
    tz = tz_tf - oz
    mat_align = np.array(
        [
            [c, -s, 0.0, tx],
            [s, c, 0.0, ty],
            [0.0, 0.0, 1.0, tz],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return mat_align, dpsi
TF_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_TF", "/tf")
TF_STATIC_TOPIC = os.environ.get("GEOZIGZAG_TOPIC_TF_STATIC", "/tf_static")
ODOM_FRAME = os.environ.get("GEOZIGZAG_ODOM_FRAME", "odom")
TF_CACHE_SECONDS = float(os.environ.get("GEOZIGZAG_TF_CACHE_SECONDS", "3600.0"))
RGBD_SYNC_TOLERANCE_NS = int(os.environ.get("GEOZIGZAG_RGBD_SYNC_TOLERANCE_NS", "0"))
CAMERA_INFO_TOLERANCE_NS = int(os.environ.get("GEOZIGZAG_CAMERA_INFO_TOLERANCE_NS", "0"))
# Optional independent reconstruction interval "start_ns,end_ns" (header stamps, start inclusive,
# end exclusive). Frames outside are skipped and counted; TF/odometry remain loaded unmodified.
_TIME_WINDOW_RAW = os.environ.get("GEOZIGZAG_TIME_WINDOW_NS", "").strip()
TIME_WINDOW_NS = tuple(int(v) for v in _TIME_WINDOW_RAW.split(",")) if _TIME_WINDOW_RAW else None
if TIME_WINDOW_NS is not None and (len(TIME_WINDOW_NS) != 2 or TIME_WINDOW_NS[0] >= TIME_WINDOW_NS[1]):
    raise SystemExit("GEOZIGZAG_TIME_WINDOW_NS must be 'start_ns,end_ns' with start < end.")
SEGMENTATION_MODE = os.environ.get("GEOZIGZAG_SEGMENTATION_MODE", "hsv").strip().lower()
INTERNAL_ANCHOR_WGS84 = (0.0, 0.0)  # API compatibility only; this is not a geographic origin.
MAX_LINE_MODELS_PER_FRAME = 8
RANSAC_THRESHOLD_M = 0.08
MIN_LINE_SPAN_M = 0.25
MAX_POINTS_PER_OBSERVATION = 32
HSV_H_LOW = int(os.environ.get("GEOZIGZAG_HSV_H_LOW", "5"))
HSV_H_HIGH = int(os.environ.get("GEOZIGZAG_HSV_H_HIGH", "35"))
HSV_S_MIN = int(os.environ.get("GEOZIGZAG_HSV_S_MIN", "80"))
HSV_V_MIN = int(os.environ.get("GEOZIGZAG_HSV_V_MIN", "40"))
HEIGHT_BAND_Z_MIN_M = float(os.environ.get("GEOZIGZAG_HEIGHT_BAND_Z_MIN_M", "0.15"))
HEIGHT_BAND_Z_MAX_M = float(os.environ.get("GEOZIGZAG_HEIGHT_BAND_Z_MAX_M", "1.80"))
DEPTH_RANGE_MIN_M = float(os.environ.get("GEOZIGZAG_DEPTH_RANGE_MIN_M", "0.25"))
DEPTH_RANGE_MAX_M = float(os.environ.get("GEOZIGZAG_DEPTH_RANGE_MAX_M", "6.0"))
MAX_SEGMENTATION_POINTS = int(os.environ.get("GEOZIGZAG_MAX_SEGMENTATION_POINTS", "0"))
SOURCE_LABEL = os.environ.get("GEOZIGZAG_SOURCE_LABEL", "recorded_simulation_rgbd")
SOURCE_CLASSIFICATION = os.environ.get(
    "GEOZIGZAG_SOURCE_CLASSIFICATION", "recorded simulation RGB-D; not field measurement"
)
SUPPORTED_SEGMENTATION_MODES = {"hsv", "height_band", "hsv_and_height", "hsv_or_height"}
if SEGMENTATION_MODE not in SUPPORTED_SEGMENTATION_MODES:
    raise SystemExit(f"Unsupported segmentation mode: {SEGMENTATION_MODE}")
if ODOM_SOURCE not in {"tf", "odom_topic"}:
    raise SystemExit(f"Unsupported GEOZIGZAG_ODOM_SOURCE: {ODOM_SOURCE}")

PROTECTED_OUTPUT_DIRS = (
    Path("/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-NOM-PER-001"),
    Path("/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-NOM-PER-ENDPOINT-001/reprocessed"),
    Path("/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-NOM-PER-ENDPOINT-001/reprocessed_hardened"),
    Path("/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-NOM-PER-ENDPOINT-001/verification"),
    Path("/home/robotica/.local/share/geozigzag/phase2/rosbags/wildboar2"),
    Path("/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-P2-WILDBOAR2-TEST-001/pipeline_run_with_report"),
)

from geozigzag.field_survey import SurveyDataset, TimedRobotPose, WallSegmentObservation
from geozigzag.phase2_bag_integrity import (
    assert_file_identity,
    assert_sqlite_reader_file,
    sha256_file_verified,
    validate_sha256,
)
from geozigzag.field_survey.estimator import estimate_field
from geozigzag.field_survey.endpoints import (
    adjacent_outside_pixel,
    build_endpoint_evidence,
    classify_terminal,
    normalize_mask_decision,
)
from geozigzag.field_survey.models import EstimatorConfig, InsufficientObservationsError, PlannerSettings
from geozigzag.field_survey.payload import build_survey_output, estimate_diagnostics



def _resolve_bag_and_output():
    out = Path(os.environ.get(
        "GEOZIGZAG_RECONSTRUCTION_OUT",
        "/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-P2-RECON-001/nominal_selected/replay",
    )).expanduser().resolve()
    for protected in PROTECTED_OUTPUT_DIRS:
        if out == protected or protected in out.parents or out in protected.parents:
            raise SystemExit(f"Refusing to write into or over preserved artifact directory: {protected}")
    bag = Path(os.environ.get(
        "GEOZIGZAG_SOURCE_BAG",
        "/home/robotica/.local/share/geozigzag/phase2/artifacts/GZP2-NOM-SIM-001/rosbag/baseline_seed7_complete_headland_attempt_005",
    )).expanduser().resolve()
    bag_db3 = bag if bag.is_file() else None
    if bag_db3 is None:
        db3_files = sorted(bag.glob("*.db3"))
        if len(db3_files) != 1:
            raise SystemExit(f"Expected exactly one SQLite rosbag in {bag}, found {len(db3_files)}.")
        bag_db3 = db3_files[0]
    bag_db3 = bag_db3.resolve(strict=True)
    bag_storage_uri = bag.parent if bag.is_file() else bag
    assert_sqlite_reader_file(bag_storage_uri, bag_db3)
    expected_sha = os.environ.get("GEOZIGZAG_EXPECTED_BAG_SHA256")
    if expected_sha:
        try:
            expected_sha = validate_sha256(expected_sha, name="expected rosbag SHA-256")
        except ValueError as exc:
            raise SystemExit(str(exc)) from exc
    inherited_sha = os.environ.get("GEOZIGZAG_VERIFIED_BAG_SHA256")
    inherited_identity = os.environ.get("GEOZIGZAG_VERIFIED_BAG_IDENTITY")
    if bool(inherited_sha) != bool(inherited_identity):
        raise SystemExit("Incomplete verified rosbag identity handoff.")
    if inherited_sha and inherited_identity:
        try:
            inherited_sha = validate_sha256(inherited_sha, name="inherited rosbag SHA-256")
            input_bag_identity = json.loads(inherited_identity)
            assert_file_identity(bag_db3, input_bag_identity, stage="before reconstruction")
        except (ValueError, KeyError, TypeError, RuntimeError) as exc:
            raise SystemExit(f"Invalid verified rosbag identity handoff: {exc}") from exc
        input_sha = inherited_sha
    else:
        try:
            input_sha, input_bag_identity = sha256_file_verified(bag_db3)
        except RuntimeError as exc:
            raise SystemExit(str(exc)) from exc
    if expected_sha and input_sha != expected_sha:
        raise SystemExit(f"Selected DB3 hash mismatch: expected {expected_sha}, got {input_sha}")
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f"Refusing to overwrite nonempty output directory: {out}")
    out.mkdir(parents=True, exist_ok=True)
    (out / "visualizations").mkdir(parents=True, exist_ok=True)
    return bag, bag_db3, bag_storage_uri, input_sha, out, input_bag_identity


def make_reader(bag_storage_uri):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_storage_uri), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    return reader


def filter_reader_topics(reader, topic_types, topics):
    """Restrict an opened rosbag reader to topics present in its metadata."""
    selected = sorted({topic for topic in topics if topic in topic_types})
    if selected:
        reader.set_filter(rosbag2_py.StorageFilter(topics=selected))

def header_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)

def tls_direction(xy):
    center = xy.mean(axis=0)
    _, _, vectors = np.linalg.svd(xy - center, full_matrices=False)
    return center, vectors[0]

def distance_to_line(xy, anchor, direction):
    return np.abs((xy[:, 0] - anchor[0]) * direction[1] - (xy[:, 1] - anchor[1]) * direction[0])

def ransac_line(sample, rng):
    if len(sample) < 8:
        return None
    pair_idx = rng.integers(0, len(sample), size=(512, 2))
    candidates_a = sample[pair_idx[:, 0], :2]
    candidates_b = sample[pair_idx[:, 1], :2]
    vectors = candidates_b - candidates_a
    lengths = np.linalg.norm(vectors, axis=1)
    viable = lengths >= MIN_LINE_SPAN_M
    if not viable.any():
        return None
    candidates_a = candidates_a[viable]
    directions = vectors[viable] / lengths[viable, None]
    xy = sample[:, :2]
    best = None
    # Keep temporary arrays bounded and use the same anchored arithmetic as
    # distance_to_line. Inlier count dominates the other two score terms.
    batch_size = 64
    for start in range(0, len(directions), batch_size):
        anchors = candidates_a[start:start + batch_size]
        batch_directions = directions[start:start + batch_size]
        distances = np.abs(
            (xy[:, 0] - anchors[:, 0, None]) * batch_directions[:, 1, None]
            - (xy[:, 1] - anchors[:, 1, None]) * batch_directions[:, 0, None]
        )
        masks = distances <= RANSAC_THRESHOLD_M
        counts = np.count_nonzero(masks, axis=1)
        count = int(counts.max())
        if count < (8 if best is None else best[0][0]):
            continue
        # Preserve sampled order, the scalar secondary scores, and first-wins ties.
        for index in np.flatnonzero(counts == count):
            inliers = masks[index]
            along = xy[inliers] @ batch_directions[index]
            span = float(along.max() - along.min())
            score = (count, span, -float(np.square(distances[index, inliers]).sum()))
            if best is None or score > best[0]:
                best = (score, inliers)
    if best is None:
        return None
    inliers = best[1]
    for _ in range(4):
        anchor, direction = tls_direction(sample[inliers, :2])
        updated = distance_to_line(sample[:, :2], anchor, direction) <= RANSAC_THRESHOLD_M
        if updated.sum() < 8 or np.array_equal(updated, inliers):
            break
        inliers = updated
    anchor, direction = tls_direction(sample[inliers, :2])
    if len(inliers.nonzero()[0]) < 8:
        return None
    return anchor, direction

def line_clusters(points, pixel_uv, frame_index):
    remaining = np.arange(len(points))
    rng = np.random.default_rng(20261204 + frame_index * 31)
    clusters = []
    for line_index in range(MAX_LINE_MODELS_PER_FRAME):
        if len(remaining) < 20:
            break
        subset_positions = np.linspace(0, len(remaining) - 1, min(len(remaining), 600), dtype=int)
        sample = points[remaining[subset_positions]]
        fit = ransac_line(sample, rng)
        if fit is None:
            break
        anchor, direction = fit
        residuals = distance_to_line(points[remaining, :2], anchor, direction)
        selected = residuals <= RANSAC_THRESHOLD_M
        if int(selected.sum()) < 20:
            break
        point_indices = remaining[selected]
        selected_points = points[point_indices]
        for _ in range(4):
            anchor, direction = tls_direction(selected_points[:, :2])
            residuals = distance_to_line(points[remaining, :2], anchor, direction)
            selected = residuals <= RANSAC_THRESHOLD_M
            if int(selected.sum()) < 20:
                break
            point_indices = remaining[selected]
            selected_points = points[point_indices]
        anchor, direction = tls_direction(selected_points[:, :2])
        along = selected_points[:, :2] @ direction
        span = float(along.max() - along.min())
        if len(selected_points) >= 20 and span >= MIN_LINE_SPAN_M:
            normal_offset = float(np.median(selected_points[:, 0] * direction[1] - selected_points[:, 1] * direction[0]))
            direction_deg = float(np.degrees(np.arctan2(direction[0], direction[1])) % 180.0)
            residuals_final = distance_to_line(selected_points[:, :2], anchor, direction)
            xy_min_index = int(np.argmin(along))
            xy_max_index = int(np.argmax(along))
            cluster = {
                "points": selected_points,
                "pixels": pixel_uv[point_indices],
                "direction_deg": direction_deg,
                "normal_offset_local": normal_offset,
                "span_m": span,
                "rmse_m": float(np.sqrt(np.mean(residuals_final ** 2))),
                "point_count_full": int(len(selected_points)),
                "endpoint_observations": [
                    {"which": "local_start", "point_odom_xy": selected_points[xy_min_index, :2].tolist(), "pixel_uv": pixel_uv[point_indices[xy_min_index]].tolist()},
                    {"which": "local_end", "point_odom_xy": selected_points[xy_max_index, :2].tolist(), "pixel_uv": pixel_uv[point_indices[xy_max_index]].tolist()},
                ],
            }
            clusters.append(cluster)
        mask_in_remaining = np.zeros(len(remaining), dtype=bool)
        mask_in_remaining[selected] = True
        remaining = remaining[~mask_in_remaining]
    clusters.sort(key=lambda c: -c["point_count_full"])
    return clusters

def representative_points(points, max_points=MAX_POINTS_PER_OBSERVATION):
    center, direction = tls_direction(points[:, :2])
    along = points[:, :2] @ direction
    order = np.argsort(along)
    if len(order) <= max_points:
        return tuple(tuple(float(v) for v in point) for point in points[order])
    edges = np.linspace(0, len(order), max_points + 1, dtype=int)
    reps = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        if hi <= lo:
            continue
        block = points[order[lo:hi]]
        reps.append(tuple(float(v) for v in np.median(block, axis=0)))
    return tuple(reps)

def decode_rgb(msg):
    """Decode ROS Image encodings (rgb8, bgr8, bgra8, rgba8) into uint8 RGB."""
    enc = str(msg.encoding).lower()
    if enc in ("rgb8", "bgr8"):
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        arr = raw[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return arr if enc == "rgb8" else cv2.cvtColor(arr, cv2.COLOR_BGR2RGB)
    if enc in ("bgra8", "rgba8"):
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        arr = raw[:, :msg.width * 4].reshape(msg.height, msg.width, 4)
        code = cv2.COLOR_BGRA2RGB if enc == "bgra8" else cv2.COLOR_RGBA2RGB
        return cv2.cvtColor(arr, code)
    raise ValueError(f"Unsupported recorded RGB encoding: {msg.encoding}")


def decode_depth(msg):
    """Decode ROS depth image (32FC1 metres or 16UC1 millimetres) into float64 metres."""
    enc = str(msg.encoding)
    if enc == "32FC1":
        dtype = np.dtype(">f4" if msg.is_bigendian else "<f4")
        raw = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // 4)
        return np.asarray(raw[:, :msg.width], dtype=np.float64)
    if enc == "16UC1":
        dtype = np.dtype(">u2" if msg.is_bigendian else "<u2")
        raw = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // 2)
        return np.asarray(raw[:, :msg.width], dtype=np.float64) * 0.001
    raise ValueError(f"Unsupported recorded depth encoding: {msg.encoding}")

def camera_info_record(msg):
    return {
        "header_ns": header_ns(msg.header),
        "frame_id": str(msg.header.frame_id),
        "width": int(msg.width),
        "height": int(msg.height),
        "distortion_model": str(msg.distortion_model),
        "D": [float(value) for value in msg.d],
        "K": [float(value) for value in msg.k],
        "R": [float(value) for value in msg.r],
        "P": [float(value) for value in msg.p],
    }


# --- Variable CameraInfo support -------------------------------------------------
# Structural fields must never change inside a bag. Numeric intrinsics may change
# slightly (e.g. ZED auto-recalibration) but only within per-parameter-class limits:
#   * focal lengths (K[0], K[4], P[0], P[5]): relative change, dimensionless;
#   * principal point (K[2], K[5], P[2], P[6]): absolute change in pixels;
#   * distortion coefficients D: absolute change, dimensionless;
#   * all remaining K/P entries (skew, Tx/Ty, homogeneous row): must stay equal.
CAMERA_INFO_MAX_FOCAL_REL_CHANGE = float(os.environ.get("GEOZIGZAG_CAMERA_INFO_MAX_FOCAL_REL_CHANGE", "0.005"))
CAMERA_INFO_MAX_PRINCIPAL_POINT_SHIFT_PX = float(os.environ.get("GEOZIGZAG_CAMERA_INFO_MAX_PRINCIPAL_POINT_SHIFT_PX", "2.0"))
CAMERA_INFO_MAX_D_ABS_CHANGE = float(os.environ.get("GEOZIGZAG_CAMERA_INFO_MAX_D_ABS_CHANGE", "0.01"))
CAMERA_INFO_STRUCTURAL_KEYS = ("frame_id", "width", "height", "distortion_model", "R")
_K_FOCAL, _K_PP = (0, 4), (2, 5)
_P_FOCAL, _P_PP = (0, 5), (2, 6)
_K_OTHER = (1, 3, 6, 7, 8)
_P_OTHER = (1, 3, 4, 7, 8, 9, 10, 11)


def camera_info_limits():
    return {
        "max_focal_relative_change": CAMERA_INFO_MAX_FOCAL_REL_CHANGE,
        "max_principal_point_shift_px": CAMERA_INFO_MAX_PRINCIPAL_POINT_SHIFT_PX,
        "max_distortion_abs_change": CAMERA_INFO_MAX_D_ABS_CHANGE,
        "other_k_p_entries": "must be equal",
        "structural_fields": list(CAMERA_INFO_STRUCTURAL_KEYS) + ["len(D)"],
    }


def camera_info_numeric_key(record):
    return json.dumps({"D": record["D"], "K": record["K"], "P": record["P"]}, sort_keys=True)


def camera_info_structural_problem(a, b):
    for key in CAMERA_INFO_STRUCTURAL_KEYS:
        if a[key] != b[key]:
            return f"{key} differs ({a[key]!r} vs {b[key]!r})"
    if len(a["D"]) != len(b["D"]) or len(a["K"]) != 9 or len(b["K"]) != 9 or len(a["P"]) != 12 or len(b["P"]) != 12:
        return "D/K/P array lengths differ or are malformed"
    return None


def camera_info_delta(a, b):
    """Parameter-class deltas between two CameraInfo records (structure assumed equal)."""
    def rel(x, y, idx):
        return max(abs(x[i] - y[i]) / abs(x[i]) if x[i] else math.inf for i in idx)

    def ab(x, y, idx):
        return max(abs(x[i] - y[i]) for i in idx)

    return {
        "K_focal_relative": rel(a["K"], b["K"], _K_FOCAL),
        "P_focal_relative": rel(a["P"], b["P"], _P_FOCAL),
        "K_principal_point_px": ab(a["K"], b["K"], _K_PP),
        "P_principal_point_px": ab(a["P"], b["P"], _P_PP),
        "D_abs": max((abs(x - y) for x, y in zip(a["D"], b["D"])), default=0.0),
        "other_entries_abs": max(ab(a["K"], b["K"], _K_OTHER), ab(a["P"], b["P"], _P_OTHER)),
    }


def camera_info_delta_violations(delta):
    out = []
    for key in ("K_focal_relative", "P_focal_relative"):
        if not delta[key] <= CAMERA_INFO_MAX_FOCAL_REL_CHANGE:
            out.append(f"{key}={delta[key]:.6g} > {CAMERA_INFO_MAX_FOCAL_REL_CHANGE}")
    for key in ("K_principal_point_px", "P_principal_point_px"):
        if not delta[key] <= CAMERA_INFO_MAX_PRINCIPAL_POINT_SHIFT_PX:
            out.append(f"{key}={delta[key]:.6g} > {CAMERA_INFO_MAX_PRINCIPAL_POINT_SHIFT_PX}")
    if not delta["D_abs"] <= CAMERA_INFO_MAX_D_ABS_CHANGE:
        out.append(f"D_abs={delta['D_abs']:.6g} > {CAMERA_INFO_MAX_D_ABS_CHANGE}")
    if not delta["other_entries_abs"] <= 1e-9:
        out.append(f"other_entries_abs={delta['other_entries_abs']:.6g} must be 0")
    return out


def camera_info_pair_difference(rgb_info, depth_info):
    """None when RGB/depth calibrations are numerically identical; delta dict otherwise.

    Structural disagreement or a difference beyond the configured limits raises.
    """
    problem = camera_info_structural_problem(rgb_info, depth_info)
    if problem:
        raise RuntimeError(f"RGB and registered-depth CameraInfo structure disagrees: {problem}.")
    if camera_info_numeric_key(rgb_info) == camera_info_numeric_key(depth_info):
        return None
    delta = camera_info_delta(rgb_info, depth_info)
    violations = camera_info_delta_violations(delta)
    if violations:
        raise RuntimeError("RGB and registered-depth CameraInfo differ beyond limits: " + "; ".join(violations))
    return delta


def validate_camera_info_series(records_by_stamp, topic):
    """Validate every CameraInfo of a topic and describe its calibration history.

    Raises on missing/invalid samples, structural changes, or numeric changes beyond limits
    relative to the first sample. Returns a JSON-serializable report.
    """
    ordered = [records_by_stamp[stamp] for stamp in sorted(records_by_stamp)]
    if not ordered:
        raise RuntimeError(f"No CameraInfo samples on {topic}.")
    first = ordered[0]
    calibrations = {}
    transitions = []
    previous_key = None
    max_delta = {}
    for record in ordered:
        values = record["K"] + record["P"] + record["D"] + record["R"]
        if not all(math.isfinite(v) for v in values) or len(record["K"]) != 9 or len(record["P"]) != 12:
            raise RuntimeError(f"CameraInfo failed calibration validation on {topic} at {record['header_ns']}.")
        if record["K"][0] <= 0 or record["K"][4] <= 0 or record["width"] <= 0 or record["height"] <= 0:
            raise RuntimeError(f"CameraInfo has non-positive focal length or size on {topic} at {record['header_ns']}.")
        problem = camera_info_structural_problem(first, record)
        if problem:
            raise RuntimeError(f"CameraInfo structure changed during the bag on {topic} at {record['header_ns']}: {problem}.")
        key = camera_info_numeric_key(record)
        delta = camera_info_delta(first, record)
        violations = camera_info_delta_violations(delta)
        if violations:
            raise RuntimeError(
                f"CameraInfo calibration changed anomalously during the bag on {topic} at {record['header_ns']}: "
                + "; ".join(violations)
            )
        for name, value in delta.items():
            max_delta[name] = max(max_delta.get(name, 0.0), value)
        entry = calibrations.get(key)
        if entry is None:
            entry = calibrations[key] = {
                "index": len(calibrations),
                "first_header_ns": record["header_ns"],
                "last_header_ns": record["header_ns"],
                "message_count": 0,
                "fx": record["K"][0], "fy": record["K"][4], "cx": record["K"][2], "cy": record["K"][5],
                "D": record["D"],
                "delta_vs_first": delta,
            }
        entry["last_header_ns"] = record["header_ns"]
        entry["message_count"] += 1
        if previous_key is not None and key != previous_key:
            transitions.append({
                "header_ns": record["header_ns"],
                "from_calibration": calibrations[previous_key]["index"],
                "to_calibration": entry["index"],
                "delta": camera_info_delta(
                    next(r for r in ordered if camera_info_numeric_key(r) == previous_key), record
                ),
            })
        previous_key = key
    return {
        "topic": topic,
        "message_count": len(ordered),
        "structure": {k: first[k] for k in CAMERA_INFO_STRUCTURAL_KEYS},
        "calibration_count": len(calibrations),
        "calibrations": list(calibrations.values()),
        "transitions": transitions,
        "max_delta_vs_first": max_delta,
        "_key_to_index": {k: v["index"] for k, v in calibrations.items()},
    }


# --- TF static/dynamic conflict policy -------------------------------------------
# The ZED wrapper publishes zed_camera_center -> zed_{left,right}_camera_frame both on
# /tf (continuous, header stamps) and on /tf_static (latched, republished on node restart).
# Loading the static copy into a tf2 buffer after the dynamic history erases that history,
# so for these known duplicated edges the dynamic source is authoritative. Any *other*
# edge published on both topics is an unexplained conflict and fails closed.
TF_DYNAMIC_PREFERRED_EDGES = frozenset({
    ("zed_camera_center", "zed_left_camera_frame"),
    ("zed_camera_center", "zed_right_camera_frame"),
})


def _transform_pose(transform):
    t = transform.transform.translation
    q = transform.transform.rotation
    return (float(t.x), float(t.y), float(t.z)), (float(q.x), float(q.y), float(q.z), float(q.w))


def tf_transform_difference(a, b):
    (ta, qa), (tb, qb) = _transform_pose(a), _transform_pose(b)
    dot = abs(sum(x * y for x, y in zip(qa, qb)))
    dot = min(1.0, dot / max(math.sqrt(sum(x * x for x in qa)) * math.sqrt(sum(y * y for y in qb)), 1e-12))
    return {
        "translation_delta_xyz_m": [tb[i] - ta[i] for i in range(3)],
        "translation_delta_norm_m": math.sqrt(sum((tb[i] - ta[i]) ** 2 for i in range(3))),
        "rotation_delta_deg": math.degrees(2.0 * math.acos(dot)),
    }


def resolve_tf_static_dynamic_conflicts(static_transforms, dynamic_edges, preferred_edges=TF_DYNAMIC_PREFERRED_EDGES):
    """Split deferred static transforms into those to load and those superseded by dynamic data.

    dynamic_edges maps (parent, child) -> {"first": TransformStamped, "count": int}.
    Returns (static_to_apply, conflict_records). Unknown static/dynamic conflicts raise.
    """
    to_apply, grouped = [], {}
    for transform in static_transforms:
        edge = (transform.header.frame_id, transform.child_frame_id)
        if edge not in dynamic_edges:
            to_apply.append(transform)
        else:
            grouped.setdefault(edge, []).append(transform)
    unexpected = sorted(edge for edge in grouped if edge not in preferred_edges)
    if unexpected:
        raise RuntimeError(
            "Unresolved /tf vs /tf_static conflict on edges not covered by the explicit policy: "
            + ", ".join(f"{p}->{c}" for p, c in unexpected)
        )
    records = []
    for edge, statics in sorted(grouped.items()):
        dynamic = dynamic_edges[edge]
        records.append({
            "parent": edge[0],
            "child": edge[1],
            "policy": "dynamic_preferred_known_zed_duplicate_edge",
            "selected_source": "/tf",
            "discarded_source": "/tf_static",
            "dynamic_message_count": int(dynamic["count"]),
            "static_message_count_discarded": len(statics),
            "static_header_ns": [header_ns(item.header) for item in statics],
            "static_translation_xyz_m": list(_transform_pose(statics[0])[0]),
            "dynamic_first_translation_xyz_m": list(_transform_pose(dynamic["first"])[0]),
            "difference_static_to_dynamic": tf_transform_difference(statics[0], dynamic["first"]),
        })
    return to_apply, records


def project_pixel_to_odom(pixel_uv, depth_m, camera_info, rotation, translation):
    u, v = (int(value) for value in pixel_uv)
    fx, fy = float(camera_info["K"][0]), float(camera_info["K"][4])
    cx, cy = float(camera_info["K"][2]), float(camera_info["K"][5])
    point_camera = np.array(
        [(u - cx) * depth_m / fx, (v - cy) * depth_m / fy, depth_m],
        dtype=np.float64,
    )
    return tuple(float(value) for value in (rotation @ point_camera + translation))

def classify_cluster_endpoints(
    cluster,
    frame_result,
    transform,
    camera_info,
    observation_id,
    timestamp_ns,
    camera_info_stamp_ns,
):
    """Classify both observed cluster terminals using their raw RGB-D pixels."""
    points = np.asarray(cluster["points"], dtype=np.float64)
    pixels = np.asarray(cluster["pixels"], dtype=np.int64)
    _, direction = tls_direction(points[:, :2])
    along = points[:, :2] @ direction
    low, high = float(along.min()), float(along.max())
    span = high - low
    if len(points) < 3 or span <= 0.0:
        return (), [{"which": "local_start", "endpoint_class": "unknown", "reasons": ["insufficient_line_support"]},
                    {"which": "local_end", "endpoint_class": "unknown", "reasons": ["insufficient_line_support"]}]

    q = transform.transform.rotation
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    translation = np.array([
        transform.transform.translation.x,
        transform.transform.translation.y,
        transform.transform.translation.z,
    ], dtype=np.float64)
    rgb = frame_result["rgb"]
    depth = frame_result["depth"]
    height, width = depth.shape
    evidence = []
    records = []

    for which, terminal_s, interior_sign in (
        ("local_start", low, 1.0),
        ("local_end", high, -1.0),
    ):
        terminal_index = int(np.argmin(along) if which == "local_start" else np.argmax(along))
        inside_uv = tuple(int(value) for value in pixels[terminal_index])
        interior_target_s = terminal_s + interior_sign * min(0.25, max(0.08, span * 0.25))
        pixel_delta = pixels - pixels[terminal_index]
        pixel_distance_squared = pixel_delta[:, 0] ** 2 + pixel_delta[:, 1] ** 2
        candidate_indices = np.flatnonzero(
            (interior_sign * (along - terminal_s) >= 0.04)
            & (pixel_distance_squared >= 3 ** 2)
        )
        if not candidate_indices.size:
            records.append({
                "which": which,
                "endpoint_class": "unknown",
                "status": "ambiguous",
                "reasons": ["no_separated_interior_reference_pixel"],
                "pixel_uv": list(inside_uv),
            })
            continue
        distances = np.abs(along[candidate_indices] - interior_target_s)
        reference_index = candidate_indices[np.argmin(distances)]
        reference_uv = tuple(int(value) for value in pixels[reference_index])
        inside_depth = float(depth[inside_uv[1], inside_uv[0]])
        outside_uv = adjacent_outside_pixel(inside_uv, reference_uv, width, height)
        if outside_uv is None:
            outside_rgb = None
            outside_depth = None
            outside_xyz = None
        else:
            outside_u, outside_v = outside_uv
            outside_rgb = tuple(int(value) for value in rgb[outside_v, outside_u])
            raw_outside_depth = float(depth[outside_v, outside_u])
            outside_depth = raw_outside_depth if math.isfinite(raw_outside_depth) and raw_outside_depth > 0 else None
            outside_xyz = (
                project_pixel_to_odom(outside_uv, outside_depth, camera_info, rotation, translation)
                if outside_depth is not None
                else None
            )
        inside_rgb = tuple(int(value) for value in rgb[inside_uv[1], inside_uv[0]])
        inside_xyz = project_pixel_to_odom(inside_uv, inside_depth, camera_info, rotation, translation)
        # Use the authoritative OpenCV mask decision computed for this frame.
        # The pure-Python approximation can disagree with OpenCV exactly on a
        # hue threshold, so the recorded mask is the decision of record.
        color_mask = frame_result["color_mask"]
        inside_is_target = normalize_mask_decision(
            color_mask[inside_uv[1], inside_uv[0]], "inside mask decision"
        )
        outside_is_target = (
            normalize_mask_decision(
                color_mask[outside_uv[1], outside_uv[0]], "outside mask decision"
            )
            if outside_uv is not None
            else None
        )
        classification = classify_terminal(
            inside_uv=inside_uv,
            reference_uv=reference_uv,
            inside_rgb=inside_rgb,
            inside_depth_m=inside_depth,
            outside_rgb=outside_rgb,
            outside_depth_m=outside_depth,
            width=width,
            height=height,
            inside_is_target=inside_is_target,
            outside_is_target=outside_is_target,
        )
        item = build_endpoint_evidence(
            classification,
            observation_id=observation_id,
            timestamp_ns=timestamp_ns,
            which=which,
            pixel_uv=inside_uv,
            depth_m=inside_depth,
            odom_xyz_m=inside_xyz,
            tf_lookup_stamp_ns=timestamp_ns,
            camera_info_stamp_ns=camera_info_stamp_ns,
            line_rmse_m=float(cluster["rmse_m"]),
            camera_odom_xyz_m=tuple(float(value) for value in translation),
            outside_odom_xyz_m=outside_xyz,
        )
        evidence.append(item)
        records.append({
            "which": which,
            "endpoint_class": classification["endpoint_class"],
            "status": classification["status"],
            "visibility": classification["visibility"],
            "reasons": classification["reasons"],
            "pixel_uv": list(inside_uv),
            "reference_pixel_uv": list(reference_uv),
            "boundary_pair": classification["boundary_pair"],
            "depth_m": inside_depth,
            "odom_xyz_m": list(inside_xyz),
            "outside_odom_xyz_m": list(outside_xyz) if outside_xyz is not None else None,
            "camera_odom_xyz_m": [float(value) for value in translation],
            "uncertainty_1sigma_m": item.uncertainty_1sigma_m,
            "tf_lookup_stamp_ns": item.tf_lookup_stamp_ns,
            "camera_info_stamp_ns": item.camera_info_stamp_ns,
            "mask_source": item.mask_source,
            "inside_is_target": item.inside_is_target,
            "outside_is_target": item.outside_is_target,
        })
    return tuple(evidence), records

def save_endpoint_visualization(frame_result, frame_index, line_index, endpoint_records, out_dir=OUT):
    """Write a bounded RGB-mask/depth review image for a representative class."""
    rgb = frame_result["rgb"].copy()
    mask = frame_result["color_mask"]
    rgb[mask] = (0.65 * rgb[mask] + 0.35 * np.array([20, 230, 20])).astype(np.uint8)
    for record in endpoint_records:
        uv = record.get("pixel_uv")
        if not isinstance(uv, list):
            continue
        u, v = (int(value) for value in uv)
        cv2.circle(rgb, (u, v), 6, (255, 0, 0), 2)
        outside = record.get("boundary_pair", {}).get("outside_pixel_uv")
        if isinstance(outside, list) and len(outside) == 2:
            cv2.circle(rgb, tuple(int(value) for value in outside), 5, (0, 255, 255), 2)
        label = f"{record.get('which')} {record.get('endpoint_class')}"
        cv2.putText(rgb, label, (max(4, u - 150), max(18, v - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    depth = frame_result["depth"]
    valid = np.isfinite(depth) & (depth > 0.0)
    depth_display = np.zeros(depth.shape, dtype=np.uint8)
    depth_display[valid] = np.clip((depth[valid] - 0.25) / 8.0 * 255.0, 0, 255).astype(np.uint8)
    depth_rgb = cv2.cvtColor(cv2.applyColorMap(depth_display, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
    panel = np.concatenate((rgb, depth_rgb), axis=1)
    path = out_dir / "visualizations" / f"frame_{frame_index:04d}_line_{line_index:02d}_endpoints.png"
    cv2.imwrite(str(path), cv2.cvtColor(panel, cv2.COLOR_RGB2BGR))
    return str(path)

def process_pair(frame_index, rgb_msg, depth_msg, transform, camera_info):
    if (rgb_msg.width, rgb_msg.height) != (depth_msg.width, depth_msg.height):
        raise ValueError("RGB/depth dimensions differ.")
    if rgb_msg.header.frame_id != depth_msg.header.frame_id:
        raise ValueError("RGB/depth frame IDs differ.")
    if camera_info["frame_id"] != rgb_msg.header.frame_id:
        raise ValueError("RGB CameraInfo optical frame does not match the RGB image.")
    if abs(header_ns(rgb_msg.header) - header_ns(depth_msg.header)) > RGBD_SYNC_TOLERANCE_NS:
        raise ValueError("RGB/depth header stamps differ beyond sync tolerance.")
    rgb = decode_rgb(rgb_msg)
    depth = decode_depth(depth_msg)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    hsv_mask = (hsv[:, :, 0] >= HSV_H_LOW) & (hsv[:, :, 0] <= HSV_H_HIGH) & (hsv[:, :, 1] >= HSV_S_MIN) & (hsv[:, :, 2] >= HSV_V_MIN)
    fx = float(camera_info["K"][0])
    fy = float(camera_info["K"][4])
    cx = float(camera_info["K"][2])
    cy = float(camera_info["K"][5])
    q = transform.transform.rotation
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    translation = np.array([transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z])

    if SEGMENTATION_MODE == "hsv":
        color_mask = hsv_mask
        valid = np.isfinite(depth) & (depth > 0.0)
        target = color_mask & valid
        v, u = np.where(target)
        z = depth[v, u]
        camera_points = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))
        odom_points = camera_points @ rotation.T + translation
        pixel_uv = np.column_stack((u, v))
    else:
        valid = np.isfinite(depth) & (depth > DEPTH_RANGE_MIN_M) & (depth < DEPTH_RANGE_MAX_M)
        v_all, u_all = np.where(valid)
        z_all = depth[v_all, u_all]
        cam_all = np.column_stack(((u_all - cx) * z_all / fx, (v_all - cy) * z_all / fy, z_all))
        odom_all = cam_all @ rotation.T + translation
        height_valid = (odom_all[:, 2] >= HEIGHT_BAND_Z_MIN_M) & (odom_all[:, 2] <= HEIGHT_BAND_Z_MAX_M)
        height_mask = np.zeros(depth.shape, dtype=bool)
        height_mask[v_all[height_valid], u_all[height_valid]] = True
        if SEGMENTATION_MODE == "height_band":
            color_mask = height_mask
            selected = height_valid
        elif SEGMENTATION_MODE == "hsv_and_height":
            color_mask = hsv_mask & height_mask
            selected = hsv_mask[v_all, u_all] & height_valid
        else:
            color_mask = hsv_mask | height_mask
            selected = hsv_mask[v_all, u_all] | height_valid
        target = color_mask & valid
        v = v_all[selected]
        u = u_all[selected]
        odom_points = odom_all[selected]
        pixel_uv = np.column_stack((u, v))

    cluster_points = odom_points
    cluster_pixels = pixel_uv
    if MAX_SEGMENTATION_POINTS > 0 and len(cluster_points) > MAX_SEGMENTATION_POINTS:
        step_indices = np.linspace(0, len(cluster_points) - 1, MAX_SEGMENTATION_POINTS, dtype=int)
        cluster_points = cluster_points[step_indices]
        cluster_pixels = cluster_pixels[step_indices]
    clusters = line_clusters(cluster_points, cluster_pixels, frame_index)
    return {
        "rgb": rgb,
        "color_mask": color_mask,
        "depth": depth,
        "valid_depth": valid,
        "odom_points": odom_points,
        "pixel_uv": pixel_uv,
        "clusters": clusters,
        "stats": {
            "frame_index": frame_index,
            "stamp_ns": header_ns(rgb_msg.header),
            "mask_pixels": int(color_mask.sum()),
            "valid_depth_pixels": int(valid.sum()),
            "target_color_pixels": int(color_mask.sum()),
            "valid_orange_pixels": int(target.sum()),
            "orange_depth_valid_fraction": float(target.sum() / max(int(color_mask.sum()), 1)),
            "depth_invalid_zero": int(np.count_nonzero(depth == 0.0)),
            "depth_invalid_nonfinite": int(np.count_nonzero(~np.isfinite(depth))),
            "depth_valid_min_m": float(depth[valid].min()) if valid.any() else None,
            "depth_valid_max_m": float(depth[valid].max()) if valid.any() else None,
            "depth_valid_median_m": float(np.median(depth[valid])) if valid.any() else None,
            "frame_id": rgb_msg.header.frame_id,
            "rgb_encoding": str(rgb_msg.encoding),
            "depth_encoding": str(depth_msg.encoding),
            "transform_translation_odom": translation.tolist(),
            "component_count_2d": int(cv2.connectedComponents(color_mask.astype(np.uint8), 8)[0] - 1),
        },
    }

def _lookup_camera_info(info_by_stamp, sorted_stamps, target_ns, tolerance_ns):
    """CameraInfo in force at target_ns: exact stamp, else the latest earlier one within tolerance.

    Never returns a CameraInfo stamped after the image (no future calibrations).
    """
    exact = info_by_stamp.get(target_ns)
    if exact is not None or tolerance_ns <= 0 or not sorted_stamps:
        return exact
    pos = bisect.bisect_right(sorted_stamps, target_ns)
    if pos == 0:
        return None
    best_stamp = sorted_stamps[pos - 1]
    if target_ns - best_stamp <= tolerance_ns:
        return info_by_stamp[best_stamp]
    return None


def _transform_stamped_to_matrix(transform_msg):
    mat = np.eye(4, dtype=np.float64)
    q = transform_msg.transform.rotation
    t = transform_msg.transform.translation
    mat[:3, :3] = Rotation.from_quat([float(q.x), float(q.y), float(q.z), float(q.w)]).as_matrix()
    mat[:3, 3] = [float(t.x), float(t.y), float(t.z)]
    return mat


def _make_transform_ns(translation_xyz, quat_xyzw):
    return SimpleNamespace(
        transform=SimpleNamespace(
            translation=SimpleNamespace(
                x=float(translation_xyz[0]),
                y=float(translation_xyz[1]),
                z=float(translation_xyz[2]),
            ),
            rotation=SimpleNamespace(
                x=float(quat_xyzw[0]),
                y=float(quat_xyzw[1]),
                z=float(quat_xyzw[2]),
                w=float(quat_xyzw[3]),
            ),
        )
    )


def main():
    bag, bag_db3, bag_storage_uri, input_bag_sha256, out_dir, input_bag_identity = _resolve_bag_and_output()

    # First offline pass: load only recorded TF and odometry into a local buffer.
    reader = make_reader(bag_storage_uri)
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    from geozigzag.survey_images import raw_rgb, select_rgb
    rgb_topic = select_rgb(topic_types, RGB_TOPIC)
    required = [TF_STATIC_TOPIC, ODOM_TOPIC, RGB_INFO_TOPIC, DEPTH_INFO_TOPIC, rgb_topic, DEPTH_TOPIC]
    if ODOM_SOURCE == "tf":
        required.insert(0, TF_TOPIC)
    for required_topic in required:
        if required_topic not in topic_types:
            raise RuntimeError(f"Required topic missing from rosbag: {required_topic}")
    # Keep TF/calibration/pose inputs in pass one; images are only needed in pass two.
    pass_one_topics = [TF_STATIC_TOPIC, ODOM_TOPIC, RGB_INFO_TOPIC, DEPTH_INFO_TOPIC]
    if TF_TOPIC in topic_types:
        pass_one_topics.append(TF_TOPIC)
    if IMU_TOPIC in topic_types:
        pass_one_topics.append(IMU_TOPIC)
    filter_reader_topics(reader, topic_types, pass_one_topics)
    tf_cls = get_message(topic_types[TF_TOPIC]) if TF_TOPIC in topic_types else None
    tf_static_cls = get_message(topic_types[TF_STATIC_TOPIC])
    odom_cls = get_message(topic_types[ODOM_TOPIC])
    imu_cls = get_message(topic_types[IMU_TOPIC]) if IMU_TOPIC in topic_types else None
    rgb_info_cls = get_message(topic_types[RGB_INFO_TOPIC])
    depth_info_cls = get_message(topic_types[DEPTH_INFO_TOPIC])
    tf_buffer = Buffer(cache_time=Duration(seconds=TF_CACHE_SECONDS))
    poses = []
    odom_samples = []
    imu_samples = []
    odom_child_counts = Counter()
    tf_counts = Counter()
    dynamic_tf_edges = {}
    static_tf_deferred = []
    odom_frame_pairs = Counter()
    invalid_odom_samples = 0
    invalid_imu_samples = 0
    camera_info_by_topic = {RGB_INFO_TOPIC: {}, DEPTH_INFO_TOPIC: {}}
    camera_info_counts = Counter()
    while reader.has_next():
        topic, raw, _bag_time = reader.read_next()
        if topic == TF_TOPIC and tf_cls is not None:
            msg = deserialize_message(raw, tf_cls)
            for transform in msg.transforms:
                tf_buffer.set_transform(transform, "offline_recorded_bag")
                edge = (transform.header.frame_id, transform.child_frame_id)
                dynamic_tf_edges[edge] = dynamic_tf_edges.get(edge) or {"first": transform, "count": 0}
                dynamic_tf_edges[edge]["count"] += 1
                tf_counts[(transform.header.frame_id, transform.child_frame_id, "dynamic")] += 1
        elif topic == TF_STATIC_TOPIC:
            msg = deserialize_message(raw, tf_static_cls)
            for transform in msg.transforms:
                # Deferred: a static republication of an edge that is also dynamic would
                # otherwise wipe that edge's dynamic history inside the tf2 buffer.
                static_tf_deferred.append(transform)
                tf_counts[(transform.header.frame_id, transform.child_frame_id, "static")] += 1
        elif topic == ODOM_TOPIC:
            msg = deserialize_message(raw, odom_cls)
            f_id = str(msg.header.frame_id)
            c_id = str(msg.child_frame_id)
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            px, py, pz = float(p.x), float(p.y), float(p.z)
            q_normed = _quat_valid_and_normalized((q.x, q.y, q.z, q.w))
            if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(pz)) or q_normed is None:
                invalid_odom_samples += 1
                continue
            odom_frame_pairs[(f_id, c_id)] += 1
            odom_child_counts[c_id] += 1
            stamp_ns = header_ns(msg.header)
            qx, qy, qz, qw = q_normed
            yaw = math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy * qy + qz * qz),
            )
            poses.append(TimedRobotPose(
                timestamp_ns=stamp_ns,
                position_enu_m=(px, py),
                heading_rad=yaw,
            ))
            odom_samples.append((
                stamp_ns,
                (px, py, pz),
                q_normed,
                c_id,
            ))
        elif topic == IMU_TOPIC and imu_cls is not None:
            msg = deserialize_message(raw, imu_cls)
            cov0 = float(msg.orientation_covariance[0]) if len(msg.orientation_covariance) > 0 else 0.0
            if cov0 == -1.0:
                continue
            q = msg.orientation
            q_normed = _quat_valid_and_normalized((q.x, q.y, q.z, q.w))
            if q_normed is None:
                invalid_imu_samples += 1
                continue
            imu_samples.append((header_ns(msg.header), q_normed, str(msg.header.frame_id)))
        elif topic == RGB_INFO_TOPIC:
            record = camera_info_record(deserialize_message(raw, rgb_info_cls))
            camera_info_by_topic[RGB_INFO_TOPIC][record["header_ns"]] = record
            camera_info_counts[RGB_INFO_TOPIC] += 1
        elif topic == DEPTH_INFO_TOPIC:
            record = camera_info_record(deserialize_message(raw, depth_info_cls))
            camera_info_by_topic[DEPTH_INFO_TOPIC][record["header_ns"]] = record
            camera_info_counts[DEPTH_INFO_TOPIC] += 1

    if ODOM_SOURCE != "tf" and len(odom_frame_pairs) > 1:
        raise RuntimeError(
            f"{ODOM_TOPIC} contains heterogeneous (frame_id, child_frame_id) pairs "
            f"{[(f, c) for (f, c) in sorted(odom_frame_pairs)]}; refusing ambiguous stream interpolation."
        )

    assert_file_identity(bag_db3, input_bag_identity, stage="after metadata pass")
    assert_sqlite_reader_file(bag_storage_uri, bag_db3)
    static_to_apply, tf_conflicts = resolve_tf_static_dynamic_conflicts(static_tf_deferred, dynamic_tf_edges)
    for transform in static_to_apply:
        tf_buffer.set_transform_static(transform, "offline_recorded_bag")

    # Validate calibration from this rosbag. An optional bag-gate report can add an
    # independent acceptance record, but is not required for replaying a new bag.
    if BAG_GATE is not None:
        gate = json.loads(BAG_GATE.read_text(encoding="utf-8"))
        rgb_info = gate["camera_info"][RGB_INFO_TOPIC]["sample"]
        depth_info = gate["camera_info"][DEPTH_INFO_TOPIC]["sample"]
    else:
        rgb_info = next(iter(camera_info_by_topic[RGB_INFO_TOPIC].values()), None)
        depth_info = next(iter(camera_info_by_topic[DEPTH_INFO_TOPIC].values()), None)
    if not rgb_info or not depth_info:
        raise RuntimeError("The bag has no RGB and registered-depth CameraInfo samples.")
    if rgb_info["frame_id"] != depth_info["frame_id"]:
        raise RuntimeError("RGB and registered-depth calibrations/frames do not agree.")
    if (rgb_info["width"], rgb_info["height"]) != (depth_info["width"], depth_info["height"]):
        raise RuntimeError("RGB and registered-depth image dimensions do not agree.")
    camera_info_pair_difference(rgb_info, depth_info)  # structure + limits of reference samples
    if not all(math.isfinite(v) for v in rgb_info["K"] + rgb_info["P"] + rgb_info["D"]) or rgb_info["K"][0] <= 0 or rgb_info["K"][4] <= 0:
        raise RuntimeError("CameraInfo failed calibration validation.")
    camera_info_reports = {
        topic: validate_camera_info_series(camera_info_by_topic[topic], topic)
        for topic in (RGB_INFO_TOPIC, DEPTH_INFO_TOPIC)
    }
    camera_info_key_index = {
        topic: report.pop("_key_to_index") for topic, report in camera_info_reports.items()
    }
    camera_info_transition_drops = []
    frames_by_rgb_calibration = Counter()
    observations_by_rgb_calibration = Counter()

    rgb_info_stamps = sorted(camera_info_by_topic[RGB_INFO_TOPIC])
    depth_info_stamps = sorted(camera_info_by_topic[DEPTH_INFO_TOPIC])
    odom_samples.sort(key=lambda item: item[0])
    odom_stamps = [item[0] for item in odom_samples]
    imu_samples.sort(key=lambda item: item[0])
    imu_stamps = [item[0] for item in imu_samples]
    dominant_odom_parent_frame = (
        max(odom_frame_pairs.items(), key=lambda kv: kv[1])[0][0]
        if odom_frame_pairs
        else ""
    )
    dominant_odom_child_frame = odom_child_counts.most_common(1)[0][0] if odom_child_counts else ""
    static_extrinsic_cache = {}
    base_rot_cache = {}
    _rep103_optical_rot = Rotation.from_euler("xyz", [-90.0, 0.0, -90.0], degrees=True).as_matrix()

    def _rot_base_to_sensor(sensor_frame: str, default_rot: np.ndarray) -> np.ndarray:
        if not sensor_frame:
            return default_rot
        cached = base_rot_cache.get(sensor_frame)
        if cached is not None:
            return cached
        resolved = default_rot
        for base_cand in ("base_link", "base_footprint", dominant_odom_child_frame):
            if not base_cand:
                continue
            try:
                tr = tf_buffer.lookup_transform(base_cand, sensor_frame, Time(seconds=0))
                resolved = _transform_stamped_to_matrix(tr)[:3, :3]
                break
            except Exception:
                continue
        base_rot_cache[sensor_frame] = resolved
        return resolved

    def _imu_tilt_at_deg(target_ns: int, max_dt_ns: int = 250_000_000) -> float | None:
        if not imu_stamps:
            return None
        pos = bisect.bisect_left(imu_stamps, target_ns)
        best = None
        best_dt = max_dt_ns + 1
        for k in (pos - 1, pos):
            if 0 <= k < len(imu_stamps):
                dt = abs(imu_stamps[k] - target_ns)
                if dt < best_dt:
                    best_dt = dt
                    best = imu_samples[k]
        if best is None:
            return None
        _, q_imu, imu_frame = best
        r_world_imu = Rotation.from_quat(list(q_imu)).as_matrix()
        r_base_imu = _rot_base_to_sensor(imu_frame, np.eye(3, dtype=np.float64))
        r_world_base = r_world_imu @ r_base_imu.T
        cos_tilt = max(-1.0, min(1.0, float(r_world_base[2, 2])))
        return float(math.degrees(math.acos(cos_tilt)))

    odom_align_state = {
        "matrix": None,
        "aligned_to_tf": False,
        "stamp_ns": None,
        "translation_m": None,
        "yaw_rad": None,
    }
    if ODOM_SOURCE != "tf" and ODOM_ALIGN_TO_TF and odom_samples and dominant_odom_child_frame:
        for sample_ts, sample_xyz, sample_q, sample_child in odom_samples:
            align_child = sample_child or dominant_odom_child_frame
            if not align_child:
                continue
            try:
                tf_ref = tf_buffer.lookup_transform(
                    ODOM_FRAME,
                    align_child,
                    Time(nanoseconds=int(sample_ts)),
                    timeout=Duration(nanoseconds=0),
                )
            except Exception:
                continue
            mat_tf_child = _transform_stamped_to_matrix(tf_ref)
            mat_odom_child = np.eye(4, dtype=np.float64)
            mat_odom_child[:3, :3] = Rotation.from_quat(list(sample_q)).as_matrix()
            mat_odom_child[:3, 3] = list(sample_xyz)
            mat_align, align_yaw = _compute_planar_se2_z_align(mat_tf_child, mat_odom_child)
            odom_align_state["matrix"] = mat_align
            odom_align_state["aligned_to_tf"] = True
            odom_align_state["stamp_ns"] = int(sample_ts)
            odom_align_state["translation_m"] = [float(v) for v in mat_align[:3, 3]]
            odom_align_state["yaw_rad"] = float(align_yaw)
            break

    def _lookup_camera_transform(stamp_ns, rgb_frame_id):
        if ODOM_SOURCE == "tf":
            return tf_buffer.lookup_transform(
                ODOM_FRAME, rgb_frame_id,
                Time(nanoseconds=stamp_ns), timeout=Duration(nanoseconds=0),
            )
        if not odom_stamps:
            raise RuntimeError(f"No odometry samples available on {ODOM_TOPIC}.")
        if stamp_ns < odom_stamps[0] or stamp_ns > odom_stamps[-1]:
            raise RuntimeError(
                f"RGB timestamp {stamp_ns} outside {ODOM_TOPIC} span [{odom_stamps[0]}, {odom_stamps[-1]}]."
            )
        pos = bisect.bisect_left(odom_stamps, stamp_ns)
        if pos < len(odom_stamps) and odom_stamps[pos] == stamp_ns:
            xyz, q_xyzw, child_frame = odom_samples[pos][1], odom_samples[pos][2], odom_samples[pos][3]
            r_interp = Rotation.from_quat(list(q_xyzw))
        else:
            t0, xyz0, q0, child0 = odom_samples[pos - 1]
            t1, xyz1, q1, child1 = odom_samples[pos]
            gap_ns = t1 - t0
            if gap_ns > ODOM_INTERP_MAX_GAP_NS:
                raise RuntimeError(
                    f"Odometry gap {gap_ns} ns exceeds GEOZIGZAG_ODOM_INTERP_MAX_GAP_NS={ODOM_INTERP_MAX_GAP_NS}."
                )
            r0 = Rotation.from_quat(list(q0))
            if gap_ns == 0:
                xyz = xyz0
                r_interp = r0
            else:
                alpha = (stamp_ns - t0) / float(gap_ns)
                xyz = tuple(xyz0[i] + alpha * (xyz1[i] - xyz0[i]) for i in range(3))
                r1 = Rotation.from_quat(list(q1))
                r_interp = Slerp([0.0, 1.0], Rotation.concatenate([r0, r1]))([alpha])[0]
            child_frame = child0 or child1 or dominant_odom_child_frame
        child_frame = child_frame or dominant_odom_child_frame
        if not child_frame:
            raise RuntimeError(f"{ODOM_TOPIC} has empty child_frame_id; cannot resolve static TF to {rgb_frame_id}.")
        cache_key = (child_frame, rgb_frame_id)
        mat_child_opt = static_extrinsic_cache.get(cache_key)
        if mat_child_opt is None:
            static_tr = tf_buffer.lookup_transform(child_frame, rgb_frame_id, Time(seconds=0))
            mat_child_opt = _transform_stamped_to_matrix(static_tr)
            static_extrinsic_cache[cache_key] = mat_child_opt
        mat_odom_child = np.eye(4, dtype=np.float64)
        mat_odom_child[:3, :3] = r_interp.as_matrix()
        mat_odom_child[:3, 3] = list(xyz)
        align_mat = odom_align_state["matrix"] if odom_align_state["matrix"] is not None else np.eye(4, dtype=np.float64)
        mat_odom_opt = align_mat @ mat_odom_child @ mat_child_opt
        q_opt = Rotation.from_matrix(mat_odom_opt[:3, :3]).as_quat()
        return _make_transform_ns(mat_odom_opt[:3, 3], q_opt)

    # Second offline pass: pair only RGB/depth messages and process their recorded pixels.
    reader = make_reader(bag_storage_uri)
    filter_reader_topics(reader, topic_types, [rgb_topic, DEPTH_TOPIC])
    rgb_type = get_message(topic_types[rgb_topic])
    depth_type = get_message(topic_types[DEPTH_TOPIC])
    pending = {}
    rgb_buffer = []
    depth_buffer = []
    rgb_index = depth_index = 0
    observations = []
    frame_records = []
    endpoint_records = []
    counts = Counter()
    if invalid_odom_samples:
        counts["dropped_invalid_odom_samples"] = invalid_odom_samples
    if invalid_imu_samples:
        counts["dropped_invalid_imu_samples"] = invalid_imu_samples
    endpoint_class_counts = Counter()
    visualization_class_counts = Counter()
    rgb_encodings = Counter()
    depth_encodings = Counter()
    color_timestamps = []
    pair_stamp_deltas = []

    def _consume_pair(frame_index, rgb_msg, depth_msg, bag_skew_ns):
        t = header_ns(rgb_msg.header)
        t_depth = header_ns(depth_msg.header)
        pair_stamp_deltas.append(t - t_depth)
        rgb_encodings[str(rgb_msg.encoding)] += 1
        depth_encodings[str(depth_msg.encoding)] += 1
        counts["paired_frames"] += 1
        if TIME_WINDOW_NS is not None and not (TIME_WINDOW_NS[0] <= t < TIME_WINDOW_NS[1]):
            counts["excluded_outside_time_window"] += 1
            return
        rgb_info_frame = _lookup_camera_info(
            camera_info_by_topic[RGB_INFO_TOPIC], rgb_info_stamps, t, CAMERA_INFO_TOLERANCE_NS
        )
        depth_info_frame = _lookup_camera_info(
            camera_info_by_topic[DEPTH_INFO_TOPIC], depth_info_stamps, t_depth, CAMERA_INFO_TOLERANCE_NS
        )
        if rgb_info_frame is None or depth_info_frame is None:
            counts["dropped_no_exact_camera_info"] += 1
            frame_records.append({
                "frame_index": frame_index,
                "stamp_ns": t,
                "status": "dropped_no_exact_camera_info",
                "bag_receive_skew_ns": bag_skew_ns,
            })
            return
        pair_delta = camera_info_pair_difference(rgb_info_frame, depth_info_frame)
        if pair_delta is not None:
            counts["dropped_camera_info_rgb_depth_transition"] += 1
            drop = {
                "frame_index": frame_index,
                "stamp_ns": t,
                "status": "dropped_camera_info_rgb_depth_transition",
                "rgb_camera_info_header_ns": int(rgb_info_frame["header_ns"]),
                "depth_camera_info_header_ns": int(depth_info_frame["header_ns"]),
                "delta": pair_delta,
                "bag_receive_skew_ns": bag_skew_ns,
            }
            camera_info_transition_drops.append(drop)
            frame_records.append(drop)
            return
        counts["exact_camera_info_frame_pairs"] += 1
        rgb_cal_index = camera_info_key_index[RGB_INFO_TOPIC].get(camera_info_numeric_key(rgb_info_frame))
        frames_by_rgb_calibration[rgb_cal_index] += 1
        try:
            transform = _lookup_camera_transform(t, rgb_msg.header.frame_id)
        except Exception as exc:
            counts["tf_unavailable_frames"] += 1
            frame_records.append({
                "frame_index": frame_index, "stamp_ns": t, "status": "dropped_no_exact_tf",
                "reason": str(exc).splitlines()[0], "bag_receive_skew_ns": bag_skew_ns,
            })
            return

        tq = transform.transform.rotation
        r_odom_opt = Rotation.from_quat([float(tq.x), float(tq.y), float(tq.z), float(tq.w)]).as_matrix()
        r_base_opt = _rot_base_to_sensor(str(rgb_msg.header.frame_id), _rep103_optical_rot)
        r_body = r_odom_opt @ r_base_opt.T
        cam_tilt_deg = float(math.degrees(math.acos(max(-1.0, min(1.0, float(r_body[2, 2]))))))
        imu_tilt_deg = _imu_tilt_at_deg(t)
        if MAX_ATTITUDE_TILT_DEG > 0.0 and (
            cam_tilt_deg > MAX_ATTITUDE_TILT_DEG
            or (imu_tilt_deg is not None and imu_tilt_deg > MAX_ATTITUDE_TILT_DEG)
        ):
            counts["dropped_extreme_attitude_tilt"] += 1
            frame_records.append({
                "frame_index": frame_index,
                "stamp_ns": t,
                "status": "dropped_extreme_attitude_tilt",
                "camera_tilt_deg": cam_tilt_deg,
                "imu_tilt_deg": imu_tilt_deg,
                "max_attitude_tilt_deg": MAX_ATTITUDE_TILT_DEG,
                "bag_receive_skew_ns": bag_skew_ns,
            })
            return

        result = process_pair(frame_index, rgb_msg, depth_msg, transform, rgb_info_frame)
        stats = result["stats"]
        stats["bag_receive_skew_ns_rgb_minus_depth"] = bag_skew_ns
        stats["line_count"] = len(result["clusters"])
        stats["camera_tilt_deg"] = cam_tilt_deg
        if imu_tilt_deg is not None:
            stats["imu_tilt_deg"] = imu_tilt_deg
        frame_records.append(stats)
        counts["tf_resolved_frames"] += 1
        counts["frames_with_orange"] += int(stats["mask_pixels"] > 0)
        counts["frames_without_orange"] += int(stats["mask_pixels"] == 0)
        counts["orange_pixels"] += stats["mask_pixels"]
        counts["valid_orange_pixels"] += stats["valid_orange_pixels"]
        counts["depth_valid_pixels"] += stats["valid_depth_pixels"]
        for rank, cluster in enumerate(result["clusters"]):
            points = representative_points(cluster["points"])
            if len(points) < 5:
                counts["segments_below_min_points"] += 1
                continue
            observation_id = "rgbd_{:04d}_line_{:02d}".format(frame_index, rank)
            endpoint_evidence, endpoint_diagnostics = classify_cluster_endpoints(
                cluster,
                result,
                transform,
                rgb_info_frame,
                observation_id,
                t,
                int(rgb_info_frame["header_ns"]),
            )
            counts["endpoint_evidence_samples"] += len(endpoint_evidence)
            for diagnostic in endpoint_diagnostics:
                diagnostic["source_observation_id"] = observation_id
                diagnostic["timestamp_ns"] = t
                endpoint_class = diagnostic.get("endpoint_class", "unknown")
                endpoint_class_counts[endpoint_class] += 1
                if visualization_class_counts[endpoint_class] < 2:
                    diagnostic["visualization_path"] = save_endpoint_visualization(
                        result, frame_index, rank, endpoint_diagnostics, out_dir=out_dir
                    )
                    visualization_class_counts[endpoint_class] += 1
            obs = WallSegmentObservation(
                observation_id=observation_id,
                timestamp_ns=t,
                points_enu_m=points,
                endpoint_candidates_enu_m=(),
                endpoint_evidence=endpoint_evidence,
            )
            observations.append(obs)
            counts["observations"] += 1
            observations_by_rgb_calibration[rgb_cal_index] += 1
            counts["observed_line_points"] += int(cluster["point_count_full"])
            cluster_record = {
                "observation_id": observation_id,
                "frame_index": frame_index,
                "timestamp_ns": t,
                "source": SOURCE_LABEL,
                "coordinate_frame": ODOM_FRAME,
                "point_count_full": int(cluster["point_count_full"]),
                "point_count_serialized": len(points),
                "direction_deg_local_odom": cluster["direction_deg"],
                "normal_offset_local_odom_m": cluster["normal_offset_local"],
                "span_m": cluster["span_m"],
                "rmse_m_preliminary": cluster["rmse_m"],
                "endpoint_extrema": cluster["endpoint_observations"],
                "endpoint_classifications": endpoint_diagnostics,
            }
            endpoint_records.append(cluster_record)

    def _flush_tolerance_buffers(*, drain_all: bool) -> None:
        if not rgb_buffer:
            return
        depth_buffer.sort(key=lambda item: item[0])
        rgb_buffer.sort(key=lambda item: item[0])
        cutoff = None if drain_all else (min(rgb_buffer[-1][0], depth_buffer[-1][0]) - max(RGBD_SYNC_TOLERANCE_NS * 2, 100_000_000)) if depth_buffer else None
        used_depth_indices: set[int] = set()
        depth_stamps_sorted = [item[0] for item in depth_buffer]
        remaining_rgb = []
        for t_rgb, idx, rgb_bag_ns, rgb_msg in rgb_buffer:
            if cutoff is not None and t_rgb > cutoff:
                remaining_rgb.append((t_rgb, idx, rgb_bag_ns, rgb_msg))
                continue
            pos = bisect.bisect_left(depth_stamps_sorted, t_rgb)
            candidates = []
            for probe in (pos - 1, pos, pos + 1):
                if 0 <= probe < len(depth_buffer) and probe not in used_depth_indices:
                    delta = abs(t_rgb - depth_buffer[probe][0])
                    if delta <= RGBD_SYNC_TOLERANCE_NS:
                        candidates.append((delta, probe))
            if not candidates:
                counts["unpaired_pending_frames"] += 1
                continue
            _, chosen = min(candidates)
            used_depth_indices.add(chosen)
            _, depth_bag_ns, depth_msg = depth_buffer[chosen]
            _consume_pair(idx, rgb_msg, depth_msg, rgb_bag_ns - depth_bag_ns)
        rgb_buffer[:] = remaining_rgb
        if drain_all:
            counts["unpaired_depth_frames"] += len(depth_buffer) - len(used_depth_indices)
            depth_buffer.clear()
        else:
            remaining_depth = []
            for probe, item in enumerate(depth_buffer):
                if probe in used_depth_indices:
                    continue
                if cutoff is not None and item[0] <= cutoff:
                    counts["unpaired_depth_frames"] += 1
                else:
                    remaining_depth.append(item)
            depth_buffer[:] = remaining_depth

    while reader.has_next():
        topic, raw, bag_time = reader.read_next()
        if topic == rgb_topic:
            msg = raw_rgb(deserialize_message(raw, rgb_type))
            idx = rgb_index
            rgb_index += 1
            t = header_ns(msg.header)
            color_timestamps.append(t)
            if RGBD_SYNC_TOLERANCE_NS > 0:
                rgb_buffer.append((t, idx, int(bag_time), msg))
                if len(rgb_buffer) >= 48 and len(depth_buffer) >= 48:
                    _flush_tolerance_buffers(drain_all=False)
                continue
            entry = pending.setdefault(t, {})
            entry["rgb"] = msg
            entry["rgb_index"] = idx
            entry["rgb_bag_time_ns"] = int(bag_time)
        elif topic == DEPTH_TOPIC:
            msg = deserialize_message(raw, depth_type)
            depth_index += 1
            t = header_ns(msg.header)
            if RGBD_SYNC_TOLERANCE_NS > 0:
                depth_buffer.append((t, int(bag_time), msg))
                if len(rgb_buffer) >= 48 and len(depth_buffer) >= 48:
                    _flush_tolerance_buffers(drain_all=False)
                continue
            entry = pending.setdefault(t, {})
            entry["depth"] = msg
            entry["depth_bag_time_ns"] = int(bag_time)
        else:
            continue
        entry = pending[t]
        if "rgb" not in entry or "depth" not in entry:
            if len(pending) > 64:
                oldest_t = min(pending)
                pending.pop(oldest_t)
                counts["unpaired_pending_frames"] += 1
            continue
        rgb_msg, depth_msg = entry["rgb"], entry["depth"]
        frame_index = int(entry["rgb_index"])
        bag_skew_ns = int(entry["rgb_bag_time_ns"] - entry["depth_bag_time_ns"])
        pending.pop(t)
        _consume_pair(frame_index, rgb_msg, depth_msg, bag_skew_ns)

    if RGBD_SYNC_TOLERANCE_NS > 0:
        _flush_tolerance_buffers(drain_all=True)

    if pending:
        counts["unpaired_pending_frames"] += len(pending)
    if rgb_index != depth_index:
        counts["unexpected_rgb_message_count"] = rgb_index
        counts["unexpected_depth_message_count"] = depth_index

    assert_file_identity(bag_db3, input_bag_identity, stage="after RGB-D pass")
    assert_sqlite_reader_file(bag_storage_uri, bag_db3)

    # Freeze bag-derived observations before running the estimator.
    obs_path = out_dir / "observations.jsonl"
    with obs_path.open("w") as stream:
        for obs in observations:
            stream.write(json.dumps({
                "observation_id": obs.observation_id,
                "timestamp_ns": obs.timestamp_ns,
                "coordinate_frame": ODOM_FRAME,
                "units": "m",
                "points_odom_xyz_m": obs.points_enu_m,
                "endpoint_candidates_odom_xy_m": obs.endpoint_candidates_enu_m,
                "endpoint_evidence": [asdict(item) for item in obs.endpoint_evidence],
                "source": SOURCE_LABEL,
            }, allow_nan=False) + "\n")
    (out_dir / "frame_processing.json").write_text(json.dumps({
        "source_bag": str(bag),
        "source_db3": str(bag_db3),
        "source_db3_sha256": input_bag_sha256,
        "source_label": SOURCE_LABEL,
        "odom_frame": ODOM_FRAME,
        "odom_source": ODOM_SOURCE,
        "odom_topic": ODOM_TOPIC,
        "odom_parent_frame_id": dominant_odom_parent_frame or None,
        "odom_child_frame_id": dominant_odom_child_frame or None,
        "odom_interp_max_gap_ns": ODOM_INTERP_MAX_GAP_NS,
        "max_attitude_tilt_deg": MAX_ATTITUDE_TILT_DEG,
        "odom_origin_aligned_to_tf": odom_align_state["aligned_to_tf"],
        "odom_align_stamp_ns": odom_align_state["stamp_ns"],
        "odom_align_translation_m": odom_align_state["translation_m"],
        "odom_align_yaw_rad": odom_align_state["yaw_rad"],
        "odom_align_yaw_deg": float(np.degrees(odom_align_state["yaw_rad"])) if odom_align_state["yaw_rad"] is not None else None,
        "odom_align_matrix_4x4": (
            [[float(v) for v in row] for row in odom_align_state["matrix"]]
            if odom_align_state["matrix"] is not None
            else None
        ),
        "native_to_observation_se2": (
            {
                "dpsi_rad": float(odom_align_state["yaw_rad"]),
                "tx_m": float(odom_align_state["translation_m"][0]),
                "ty_m": float(odom_align_state["translation_m"][1]),
                "tz_m": float(odom_align_state["translation_m"][2]),
            }
            if odom_align_state["aligned_to_tf"]
            and odom_align_state["yaw_rad"] is not None
            and odom_align_state["translation_m"] is not None
            else None
        ),
        "observation_frame_provenance": {
            "frame_kind": (
                "tf_aligned_local_odom"
                if odom_align_state["aligned_to_tf"]
                else ("tf_local_odom" if ODOM_SOURCE == "tf" else "native_odom")
            ),
            "odom_source": ODOM_SOURCE,
            "odom_topic": ODOM_TOPIC,
            "odom_parent_frame_id": dominant_odom_parent_frame or None,
            "odom_child_frame_id": dominant_odom_child_frame or None,
            "aligned_to_tf_at_first_pose": bool(odom_align_state["aligned_to_tf"]),
            "align_mode": "planar_se2_z" if odom_align_state["aligned_to_tf"] else "identity",
            "transform_applied_count": 0,
        },
        "segmentation_mode": SEGMENTATION_MODE,
        "rgb_encodings": dict(rgb_encodings),
        "depth_encodings": dict(depth_encodings),
        "odom_frame_pairs": [{"frame_id": f, "child_frame_id": c, "count": n} for (f, c), n in sorted(odom_frame_pairs.items())],
        "counts": dict(counts),
        "pair_header_stamp_delta_ns": {
            "min": min(pair_stamp_deltas, default=None),
            "max_abs": max((abs(x) for x in pair_stamp_deltas), default=None),
        },
        "frame_records": frame_records,
        "observation_records": endpoint_records,
        "endpoint_class_counts": dict(endpoint_class_counts),
        "endpoint_visualization_counts": dict(visualization_class_counts),
        "orange_hsv_threshold": {"H_min_inclusive": HSV_H_LOW, "H_max_inclusive": HSV_H_HIGH, "S_min_inclusive": HSV_S_MIN, "V_min_inclusive": HSV_V_MIN},
        "height_band_m": {"z_min_m": HEIGHT_BAND_Z_MIN_M, "z_max_m": HEIGHT_BAND_Z_MAX_M, "depth_min_m": DEPTH_RANGE_MIN_M, "depth_max_m": DEPTH_RANGE_MAX_M},
        "depth_policy": f"{sorted(depth_encodings) or ['32FC1']}; metres; retain finite positive values; zero/nonfinite are rejected",
        "camera_model": {"frame_id": rgb_info["frame_id"], "width": rgb_info["width"], "height": rgb_info["height"], "fx": rgb_info["K"][0], "fy": rgb_info["K"][4], "cx": rgb_info["K"][2], "cy": rgb_info["K"][5], "distortion_model": rgb_info["distortion_model"], "D": rgb_info["D"], "R": rgb_info["R"], "P": rgb_info["P"]},
        "coordinate_bridge": {"coordinate_frame": ODOM_FRAME, "position_order": "x,y,z", "units": "m", "internal_origin_wgs84": [0.0, 0.0], "origin_semantics": "neutral API compatibility anchor only; not geographic"},
        "tf_edge_counts": [{"parent": p, "child": c, "kind": kind, "count": n} for (p, c, kind), n in sorted(tf_counts.items())],
        "rgb_depth_header_pairing": "exact-stamp dictionary pairing" if RGBD_SYNC_TOLERANCE_NS == 0 else f"nearest-stamp 1-to-1 pairing within {RGBD_SYNC_TOLERANCE_NS} ns",
        "camera_info_header_pairing": "exact timestamp match per paired RGB-D frame" if CAMERA_INFO_TOLERANCE_NS == 0 else f"latest CameraInfo not later than the image, within {CAMERA_INFO_TOLERANCE_NS} ns",
        "tf_static_dynamic_conflicts": tf_conflicts,
        "time_window_ns": list(TIME_WINDOW_NS) if TIME_WINDOW_NS is not None else None,
        "camera_info_calibration": {
            "policy": "each RGB-D frame is projected with the CameraInfo in force at its own header stamp (never a future one); frames whose RGB and depth CameraInfo differ are dropped and counted",
            "limits": camera_info_limits(),
            "topics": camera_info_reports,
            "rgb_depth_transition_drops": camera_info_transition_drops,
            "rgb_depth_transition_drop_count": len(camera_info_transition_drops),
            "frames_by_rgb_calibration_index": {str(k): v for k, v in sorted(frames_by_rgb_calibration.items(), key=lambda kv: (kv[0] is None, kv[0]))},
            "observations_by_rgb_calibration_index": {str(k): v for k, v in sorted(observations_by_rgb_calibration.items(), key=lambda kv: (kv[0] is None, kv[0]))},
        },
    }, indent=2, allow_nan=False) + "\n")

    if not observations:
        result = {"status": "failed_no_observations", "counts": dict(counts)}
    elif not RUN_PRELIMINARY_ESTIMATOR:
        result = {
            "status": "skipped_by_env",
            "odom_source": ODOM_SOURCE,
            "odom_topic": ODOM_TOPIC,
            "observation_count": len(observations),
            "counts": dict(counts),
        }
    else:
        dataset = SurveyDataset(
            origin_wgs84=INTERNAL_ANCHOR_WGS84,
            segments=tuple(observations),
            robot_poses=tuple(poses),
        )
        try:
            estimate = estimate_field(dataset, EstimatorConfig())
            summary = build_survey_output(estimate, PlannerSettings())
            result = {
                "status": "estimated",
                "source_classification": SOURCE_CLASSIFICATION,
                "coordinate_frame": f"local {ODOM_FRAME} XY; points retain Z in metres",
                "internal_origin_wgs84": [0.0, 0.0],
                "internal_origin_note": "neutral API compatibility anchor only; do not treat output WGS84 fields as georeferenced",
                "geometry_local_odom": {
                    "row_direction_deg_local_odom": estimate.row_direction_deg,
                    "row_spacing_m": estimate.row_spacing_m,
                    "wall_offsets_m_local": list(estimate.wall_offsets_m),
                    "lane_offsets_m_local": list(estimate.lane_offsets_m),
                    "row_anchor_xy_odom_m": list(estimate.row_anchor_enu_m),
                    "common_longitudinal_extent_m": list(estimate.common_longitudinal_extent_m),
                    "walls": [
                        {"normal_offset_m": w.normal_offset_m, "endpoints_xy_odom_m": [list(p) for p in w.endpoints_enu_m], "endpoint_status": list(w.endpoint_status), "endpoint_provenance": [dict(record) for record in w.endpoint_provenance], "observation_count": w.observation_count, "observed_coverage_intervals_m": [list(v) for v in w.observed_coverage_intervals_m]}
                        for w in estimate.walls
                    ],
                },
                "diagnostics": estimate_diagnostics(estimate),
                "payload": summary,
            }
        except InsufficientObservationsError as exc:
            result = {
                "status": "estimator_insufficient_observations",
                "error": str(exc),
                "observation_count": len(observations),
                "counts": dict(counts),
                "coordinate_frame": f"local {ODOM_FRAME} XY; no georeferencing",
                "internal_origin_wgs84": [0.0, 0.0],
                "model_selection_candidates": list(exc.model_selection_candidates),
            }
        except Exception as exc:
            result = {
                "status": "estimator_error",
                "error_type": type(exc).__name__,
                "error": str(exc),
                "observation_count": len(observations),
            }
    (out_dir / "reconstruction_preliminary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({
        "counts": dict(counts),
        "observation_file": str(obs_path),
        "frame_processing_file": str(out_dir / "frame_processing.json"),
        "preliminary_reconstruction": result,
        "endpoint_class_counts": dict(endpoint_class_counts),
        "endpoint_visualization_counts": dict(visualization_class_counts),
    }, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

