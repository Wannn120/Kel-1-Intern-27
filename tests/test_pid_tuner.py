import csv

from usv.tools.pid_tuner import analyze_log


def test_log_analysis_reports_completion_and_error(tmp_path):
    log_path = tmp_path / "run.csv"
    with log_path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=[
            "elapsed_s", "state", "gates", "target_x", "steering_pwm", "throttle_pwm",
            "kp", "kd", "recovery_level",
        ])
        writer.writeheader()
        writer.writerow({"elapsed_s": 1.0, "state": "S1_GATES", "gates": 3,
                         "target_x": 255.5, "steering_pwm": 1500, "throttle_pwm": 1560,
                         "kp": 0.65, "kd": 0.08, "recovery_level": 0})
        writer.writerow({"elapsed_s": 12.5, "state": "DONE", "gates": 3,
                         "target_x": 260.5, "steering_pwm": 1510, "throttle_pwm": 1500,
                         "kp": 0.65, "kd": 0.08, "recovery_level": 0})

    report = analyze_log(log_path, 255.5, 1300, 1700, 3)
    assert report["completed"] is True
    assert report["finish_time_s"] == 12.5
    assert report["mean_abs_steering_error_pct_half_frame"] == 0.98
    assert report["kp"] == 0.65 and report["kd"] == 0.08
