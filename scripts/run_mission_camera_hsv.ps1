# Uji kamera live (index 0) dengan detektor HSV tanpa aktuator.
& "$PSScriptRoot\_run_py.ps1" -m usv.main --camera 0 --backend hsv @args
exit $LASTEXITCODE
