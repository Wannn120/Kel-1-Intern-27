from usv.core.config import apply_sitl_profile, load_config


def test_sitl_profile_selects_reference_tcp_port_without_persisting_default():
    config = load_config()
    apply_sitl_profile(config)
    assert config["mavlink"]["connection"] == "tcp:127.0.0.1:5762"
    assert "mapping_confirmed" not in config["mavlink"]
    assert "mapping_confirmed" not in load_config()["mavlink"]


def test_default_config_probes_local_sitl_tcp_endpoints():
    """Defaults include local SITL and a finite total discovery budget."""
    endpoints = load_config()["mavlink"]["tcp_endpoints"]
    assert "tcp:127.0.0.1:5762" in endpoints
    assert load_config()["mavlink"]["discovery_timeout_s"] == 5.0


def test_mavlink_probe_and_discovery_timeouts_must_be_positive(tmp_path):
    """Timeout settings must not disable deadline enforcement."""
    import pytest
    import yaml

    config = load_config()
    config["mavlink"]["discovery_timeout_s"] = 0
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="discovery_timeout_s must be positive"):
        load_config(config_path)

def test_default_config_loads_split_hsv_and_failsafe_files():
    config = load_config()
    assert "be" in config["hsv"]["ranges"]
    assert config["safety"]["coast_s"] == 0.5
    assert config["safety"]["finish_neutral_hold_s"] == 1.0
    assert config["safety"]["obstacle_avoid_s"] == 2.0
    assert config["safety"]["no_buoy_timeout_s"] == 10.0


def test_finish_neutral_hold_must_be_positive(tmp_path):
    import pytest
    import yaml

    config = load_config()
    config["safety"]["finish_neutral_hold_s"] = 0
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="finish_neutral_hold_s must be positive"):
        load_config(config_path)


def test_default_config_includes_distance_sync_and_reverse_options():
    config = load_config()
    assert config["perception"]["backend"] == "openvino"
    assert config["perception"]["control_rate_hz"] == 15
    assert config["camera"]["width"] == config["camera"]["height"] == 511
    assert config["control"]["frame_width"] == config["control"]["frame_height"] == 511
    assert 0 <= config["perception"]["hsv_refinement_iou"] <= 1
    assert config["model"]["confidence"] == 0.10
    assert config["model"]["nms_iou"] == 0.70
    assert config["camera"]["horizontal_fov_deg"] > 0
    assert config["mavlink"]["telemetry_sync_tolerance_s"] >= 0
    assert config["mission"]["use_metric_distance"] is False
    assert config["control"]["reverse_enabled"] is False
    assert config["mission"]["buoy_real_height_m"]["be"] > 0
    assert config["mission"]["gate_near_confirm_frames"] == 3
    assert config["mission"]["gate_single_green_x"] == 236
    assert config["mission"]["gate_single_red_x"] == 276
    assert config["mission"]["gate_route_offset_fraction"] == 0.08
    assert config["mission"]["black_near_confirm_frames"] == 3
    assert config["mission"]["black_exit_confirm_frames"] == 3


def test_control_rate_hz_must_be_positive(tmp_path):
    """Reject configurations that would make the control-period division unsafe."""
    import pytest
    import yaml

    config = load_config()
    config["perception"]["control_rate_hz"] = 0
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="perception.control_rate_hz must be positive"):
        load_config(config_path)


def test_black_confirmation_frame_settings_must_be_positive_integers(tmp_path):
    import pytest
    import yaml

    config = load_config()
    config["mission"]["black_exit_confirm_frames"] = 0
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="black_exit_confirm_frames"):
        load_config(config_path)


def test_forward_pwm_envelope_cannot_cross_throttle_neutral(tmp_path):
    import pytest
    import yaml

    config = load_config()
    config["control"]["throttle_pwm_min"] = 1400
    # Uji validasi PWM mentah: tanpa max_speed_mps, loader tidak menaikkan
    # minimum_pwm otomatis sehingga batas netral diverifikasi apa adanya.
    config["speed"].pop("max_speed_mps", None)
    config["speed"].pop("min_speed_mps", None)
    config["speed"]["minimum_pwm"] = 1490
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="at or above throttle neutral"):
        load_config(config_path)


def test_adaptive_distance_thresholds_must_be_ordered(tmp_path):
    import pytest
    import yaml

    config = load_config()
    config["control"]["adaptive_near_distance_m"] = 4.0
    config["control"]["adaptive_far_distance_m"] = 4.0
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="adaptive distance thresholds"):
        load_config(config_path)


def test_near_object_steering_gain_must_be_stronger_than_far_gain(tmp_path):
    import pytest
    import yaml

    config = load_config()
    config["control"]["near_object_steering_gain"] = 0.5
    config["control"]["far_object_steering_gain"] = 0.75
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="near_object_steering_gain must exceed"):
        load_config(config_path)


def test_steering_error_threshold_must_be_positive(tmp_path):
    import pytest
    import yaml

    config = load_config()
    config["control"]["max_steer_error_for_cruise"] = 0
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="max_steer_error_for_cruise must be positive"):
        load_config(config_path)


def test_turn_slowdown_must_be_a_fraction(tmp_path):
    import pytest
    import yaml

    config = load_config()
    config["speed"]["turn_slowdown"] = 1.1
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="speed.turn_slowdown must be between 0 and 1"):
        load_config(config_path)


def test_single_gate_targets_must_straddle_frame_center(tmp_path):
    import pytest
    import yaml

    config = load_config()
    config["mission"]["gate_single_green_x"] = 280
    config_path = tmp_path / "default.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")

    with pytest.raises(ValueError, match="single-buoy gate targets must straddle"):
        load_config(config_path)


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
