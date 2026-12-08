# Cek koneksi baca-saja ke Mission Planner SITL (tcp:127.0.0.1:5762).
& "$PSScriptRoot\_run_py.ps1" -m usv.main --sitl --check-connection @args
exit $LASTEXITCODE
