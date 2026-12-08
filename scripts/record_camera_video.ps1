# Rekam video dari kamera (auto-scan -1, default 60 detik) ke output\captures\capture.mp4.
& "$PSScriptRoot\_run_py.ps1" -m tools.record_video --camera -1 --output output\captures\capture.mp4 --seconds 60 @args
exit $LASTEXITCODE
