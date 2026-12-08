# Jalankan misi dengan kamera live dan kirim kontrol aktuator ke Mission Planner SITL.
& "$PSScriptRoot\_run_py.ps1" -m usv.main --sitl --enable-actuators @args
exit $LASTEXITCODE
