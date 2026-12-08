# Jalankan misi headless tanpa aktuator (dry-run).
& "$PSScriptRoot\_run_py.ps1" -m usv.main --dry-run @args
exit $LASTEXITCODE
