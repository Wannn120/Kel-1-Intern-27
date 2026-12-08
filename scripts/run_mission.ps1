# Jalankan misi dari PowerShell tanpa mengubah direktori aktif.
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
if (-not $env:PYTHONPATH) { $env:PYTHONPATH = "src" }
python -m usv.main @args
exit $LASTEXITCODE
