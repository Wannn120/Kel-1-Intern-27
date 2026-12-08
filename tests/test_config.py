from usv.config import apply_sitl_profile, load_config


def test_sitl_profile_selects_reference_tcp_port_without_persisting_default():
    config = load_config()
    assert config["mavlink"]["mapping_confirmed"] is False
    apply_sitl_profile(config)
    assert config["mavlink"]["connection"] == "tcp:127.0.0.1:5762"
    assert config["mavlink"]["mapping_confirmed"] is True
    assert load_config()["mavlink"]["mapping_confirmed"] is False


def test_default_config_probes_local_sitl_tcp_endpoints():
    endpoints = load_config()["mavlink"]["tcp_endpoints"]
    assert "tcp:127.0.0.1:5762" in endpoints

def test_default_config_loads_split_hsv_and_failsafe_files():
    config = load_config()
    assert "be" in config["hsv"]["ranges"]
    assert config["safety"]["coast_s"] == 0.5
    assert config["safety"]["obstacle_avoid_s"] == 2.0


def test_default_config_includes_distance_sync_and_reverse_options():
    config = load_config()
    assert config["model"]["confidence"] == 0.75
    assert config["model"]["nms_iou"] == 0.40
    assert config["camera"]["horizontal_fov_deg"] > 0
    assert config["mavlink"]["telemetry_sync_tolerance_s"] >= 0
    assert config["mission"]["use_metric_distance"] is False
    assert config["control"]["reverse_enabled"] is False
    assert config["mission"]["buoy_real_height_m"]["be"] > 0
    assert config["mission"]["gate_near_confirm_frames"] == 3


def test_overlay_files_override_base_config(tmp_path):
    import yaml

    base = load_config()
    (tmp_path / "default.yaml").write_text(yaml.safe_dump(base), encoding="utf-8")
    (tmp_path / "hsv_ranges.yaml").write_text(
        yaml.safe_dump({"ranges": {"be": [{"lower": [100, 100, 100], "upper": [110, 200, 200]}]}}),
        encoding="utf-8",
    )
    (tmp_path / "failsafe.yaml").write_text(yaml.safe_dump({"coast_s": 0.4}), encoding="utf-8")
    config = load_config(tmp_path / "default.yaml")
    assert config["hsv"]["ranges"]["be"][0]["lower"] == [100, 100, 100]
    assert config["safety"]["coast_s"] == 0.4
    assert config["safety"]["hold_s"] == 2.0
