# Bandingkan metrik performa satu atau beberapa file log CSV (default output\replay-hsv\replay.csv).
if ($args.Count -eq 0) {
    & "$PSScriptRoot\_run_py.ps1" -m tools.pid_tuner --logs output\replay-hsv\replay.csv
} elseif ($args[0] -like "-*") {
    & "$PSScriptRoot\_run_py.ps1" -m tools.pid_tuner @args
} else {
    & "$PSScriptRoot\_run_py.ps1" -m tools.pid_tuner --logs @args
}
exit $LASTEXITCODE
