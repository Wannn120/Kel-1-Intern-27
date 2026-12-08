# Putar ulang hasil replay.csv (default output\replay-hsv\replay.csv) ke Mission Planner SITL.
& "$PSScriptRoot\_run_py.ps1" -m tools.sitl_video_driver --from-csv output\replay-hsv\replay.csv --output output\sitl-csv @args
exit $LASTEXITCODE
