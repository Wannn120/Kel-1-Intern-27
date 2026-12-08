# Jalankan misi kapal fisik dengan Pixhawk (wajib mavlink.mapping_confirmed: true setelah uji bench).
& "$PSScriptRoot\_run_py.ps1" -m usv.main --enable-actuators --connection auto @args
exit $LASTEXITCODE
