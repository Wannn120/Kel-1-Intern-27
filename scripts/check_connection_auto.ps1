# Auto-scan port serial COM, TCP SITL, dan UDP untuk cek heartbeat MAVLink (baca-saja).
& "$PSScriptRoot\_run_py.ps1" -m usv.main --check-connection @args
exit $LASTEXITCODE
