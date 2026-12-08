# 21. Referensi konfigurasi lengkap

> Bagian 21 dari 23 · [Daftar isi](README.md)

### `camera`
`index`, `width`, `height`, `fps`, `reconnect_attempts`, `reconnect_delay_s`,
`exposure`, `horizontal_fov_deg`, `focal_length_px`, `focal_reference_width`.

### `model`
`xml`, `confidence`, `nms_iou`, `input_size`.

### `perception`
`backend` (`openvino`/`hsv`).

### `hsv`
`roi_top_ratio`, `blur_kernel`, `morphology_kernel`, `minimum_area`,
`maximum_area_ratio`, `bright_v`, `max_mean_v`, `max_bright_fraction`,
`max_rejected_s`, `clahe.{enabled,clip_limit,tile_grid_size}`,
`buoy.{minimum_circularity,aspect_min,aspect_max}`,
`square.{epsilon,maximum_aspect_error,minimum_solidity}`, `ranges.<label>[].{lower,upper}`.

### `mavlink`
`connection`, `mapping_confirmed`, `baud_rates`, `tcp_endpoints`, `udp_endpoints`,
`heartbeat_timeout_s`, `probe_timeout_s`, `command_rate_hz`,
`telemetry_history_size`, `telemetry_sync_tolerance_s`, `steering_channel`,
`throttle_channel`, `operator_override_channel`, `operator_override_pwm`.

### `control`
`frame_width`, `frame_height`, `center_x`, `zone_left_x`, `zone_center_x`,
`zone_right_x`, `kp`, `kd`, `steering_pwm_center/min/max`, `steering_inverted`,
`throttle_pwm_stop/min/max`, `max_pwm_change_per_s`, `max_steer_error_for_cruise`,
`close_object_area_ratio`, `metric_slowdown_start_m`,
`reverse_enabled`, `reverse_pwm`, `reverse_pulse_s`, `reverse_attempts`.

### `mission`
`gates_required`, `gate_near_height_ratio`, `gate_missing_frames`,
`gate_lockout_s`, `gate_min_distance_m`, `use_metric_distance`,
`gate_near_distance_m`, `black_near_distance_m`, `finish_contact_distance_m`,
`buoy_real_height_m.<label>`, `buoy_default_height_m`, `gate_single_green_x`,
`gate_single_red_x`, `gate_pair_straddle_center`, `black_buoy_target_x`,
`black_near_height_ratio`, `black_pass_s`, `black_pass_distance_m`,
`black_exit_x_ratio`, `black_arc_steer_bias`, `black_heading_hold_gain`,
`blue_confirm_frames`, `arc_search_heading_deg`, `search_timeout_s`,
`search_sweep_period_s`, `search_sweep_fraction`, `finish_push_s`,
`finish_area_ratio`, `finish_bottom_margin_ratio`, `finish_lost_frames`,
`square_margin_px`, `square_min_area_ratio`, `square_max_aspect_error`,
`square_min_sharpness`, `photo_burst_frames`, `photo_overlay`, `photo_directory`,
`obstacle_area_ratio`, `obstacle_center_fraction`, `obstacle_min_confidence`,
`obstacle_avoid_s`, `obstacle_avoid_fraction`.

### `speed`
`minimum_pwm`, `cruise_pwm`, `maximum_pwm`, `turn_slowdown`,
`near_object_slowdown`, `low_confidence_slowdown`, `metric_near_slowdown`,
`black_pass_pwm`, `arc_pwm`, `finish_approach_pwm`, `finish_push_pwm`.

### `safety` (`config/failsafe.yaml`)
`max_mission_s`, `command_timeout_s`, `preflight_timeout_s`,
`require_operator_start`, `require_gps_fix`, `require_battery_telemetry`,
`minimum_battery_pct`, `telemetry_stale_s`, `max_hdop`, `gps_loss_timeout_s`,
`stall_throttle_pwm`, `stall_speed_mps`, `stall_timeout_s`, `frame_timeout_s`,
`geofence_radius_m`, `coast_s`, `hold_s`, `search_s`, `return_s`,
`search_sweep_period_s`, `search_sweep_fraction`, `obstacle_avoid_s`,
`obstacle_avoid_fraction`, `save_video`, `log_directory`.

---


← [Pemetaan perencanaan → implementasi](20-pemetaan-perencanaan-implementasi.md) · [Penyimpangan sadar dari rencana dan batasan](22-penyimpangan-sadar-dari-rencana-dan-batasan.md) →
