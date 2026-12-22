import json
import pytest
from experiments.phase3a.runtime import check_storage, verify_axes, load_cornfield_opts


def test_storage():
    with pytest.raises(RuntimeError):
        check_storage(16 * 1024**3, 60)
    check_storage(24 * 1024**3, 60)


def test_axes():
    assert verify_axes([(42.6, -5.57), (42.6, -5.56998781657069), (42.6000090009319, -5.57)]) < .003
    with pytest.raises(ValueError):
        verify_axes([(42.6, -5.57), (42.6, -5.570012), (42.599991, -5.57)])


def test_load_cornfield_opts(tmp_path):
    assert load_cornfield_opts(None) == {}
    p = tmp_path / "opts.json"
    p.write_text(json.dumps({
        "plant_spacing_m": 0.28,
        "plant_jitter_m": 0.04,
        "scale_range": [0.22, 0.28],
        "canopy_collision_enabled": False,
    }))
    opts = load_cornfield_opts(str(p))
    assert opts["plant_spacing_m"] == 0.28
    assert opts["scale_range"] == (0.22, 0.28)
    p.write_text(json.dumps({"bad_key": 1}))
    with pytest.raises(ValueError):
        load_cornfield_opts(str(p))


def test_sync_recon_runtime_overrides_preimported_globals(monkeypatch):
    import types
    from experiments.phase3a.survey.run import _sync_recon_runtime

    fake_recon = types.SimpleNamespace(
        SUPPORTED_SEGMENTATION_MODES={"hsv", "height_band", "hsv_and_height", "hsv_or_height"},
        SEGMENTATION_MODE="hsv",
        MAX_SEGMENTATION_POINTS=0,
        HEIGHT_BAND_Z_MIN_M=0.0,
        HEIGHT_BAND_Z_MAX_M=1.0,
        DEPTH_RANGE_MIN_M=0.1,
        DEPTH_RANGE_MAX_M=2.0,
        RGBD_SYNC_TOLERANCE_NS=5,
        CAMERA_INFO_TOLERANCE_NS=5,
        SOURCE_LABEL="stale",
        SOURCE_CLASSIFICATION="stale",
    )
    monkeypatch.setenv("GEOZIGZAG_SOURCE_LABEL", "phase3a_blind_simulated_sensor_bag")
    monkeypatch.setenv("GEOZIGZAG_SOURCE_CLASSIFICATION", "simulated RGB-D sensor replay")
    cfg = {
        "reconstruction": {
            "rgbd_sync_tolerance_ns": 0,
            "camera_info_tolerance_ns": 0,
            "segmentation": {
                "mode": "height_band",
                "max_points_per_frame": 4000,
                "height_z_min_m": 0.15,
                "height_z_max_m": 1.8,
                "depth_min_m": 0.25,
                "depth_max_m": 6.0,
            },
        }
    }
    _sync_recon_runtime(fake_recon, cfg)
    assert fake_recon.SEGMENTATION_MODE == "height_band"
    assert fake_recon.MAX_SEGMENTATION_POINTS == 4000
    assert fake_recon.HEIGHT_BAND_Z_MIN_M == pytest.approx(0.15)
    assert fake_recon.HEIGHT_BAND_Z_MAX_M == pytest.approx(1.8)
    assert fake_recon.DEPTH_RANGE_MIN_M == pytest.approx(0.25)
    assert fake_recon.DEPTH_RANGE_MAX_M == pytest.approx(6.0)
    assert fake_recon.RGBD_SYNC_TOLERANCE_NS == 0
    assert fake_recon.CAMERA_INFO_TOLERANCE_NS == 0
    assert fake_recon.SOURCE_LABEL == "phase3a_blind_simulated_sensor_bag"
    assert fake_recon.SOURCE_CLASSIFICATION == "simulated RGB-D sensor replay"

    cfg["reconstruction"]["segmentation"]["mode"] = "invalid_mode"
    with pytest.raises(ValueError):
        _sync_recon_runtime(fake_recon, cfg)


def test_pty_rejects_arbitrary_commands_before_spawn(tmp_path):
    from experiments.phase3a.execute import run_controller_with_pty
    with pytest.raises(ValueError, match="isolated"):
        run_controller_with_pty(["/bin/true"], env={}, log_path=tmp_path/"log")
    assert not (tmp_path/"log").exists()


def test_hash_launched_world_after_plugins(tmp_path):
    import hashlib
    from experiments.phase3a.runtime import seal_world
    truth, world = tmp_path/"truth.json", tmp_path/"field.world"
    truth.write_text(json.dumps({"world_sha256": "generator"}))
    world.write_text("<sdf><world><plugin/></world></sdf>")
    seal_world(world, truth)
    final = json.loads(truth.read_text())
    assert final["generator_world_sha256"] == "generator"
    assert final["world_sha256"] == hashlib.sha256(world.read_bytes()).hexdigest()


def test_recover_campaign_without_reacquiring(tmp_path):
    from experiments.phase3a.campaign import main
    path = tmp_path/"campaign"/"S05"
    path.mkdir(parents=True)
    (path/"result.json").write_text(json.dumps({"scenario_id":"S05","stages":{"perimeter":"PASS"}}))
    assert main([str(tmp_path),"--scenarios","S05"]) == 0
    saved = json.loads((path.parent/"summary.json").read_text())["scenarios"][0]
    assert saved["status"] == "INCOMPLETE_PRESERVED"
    assert "status" not in json.loads((path/"result.json").read_text())


def test_snapshot_needs_causal_imu_and_recent_navigation():
    from experiments.phase3a.live_pose import matched_indices
    times = [100_000_000,300_000_000,500_000_000]
    assert matched_indices(times, times, 505_000_000) == [0,1,2]
    assert matched_indices(times, times[1:], 505_000_000) is None
    assert matched_indices(times, times, 800_000_000) is None
    assert matched_indices(times, times[:2], 505_000_000) is None
