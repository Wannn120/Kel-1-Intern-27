import csv

from usv.main import _record_preflight_abort


def test_preflight_abort_writes_transition_log(tmp_path):
    path = _record_preflight_abort(tmp_path, "GPS fix unavailable")
    with path.open(newline="", encoding="utf-8") as log_file:
        rows = list(csv.reader(log_file))

    assert rows[0] == ["elapsed_s", "from_state", "to_state", "reason"]
    assert rows[1] == ["0.0", "PREFLIGHT", "ABORT", "GPS fix unavailable"]
