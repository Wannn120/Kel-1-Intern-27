# Uji kamera live (index 0) dengan model OpenVINO tanpa aktuator.
& "$PSScriptRoot\_run_py.ps1" -m usv.main --camera 0 --backend openvino @args
exit $LASTEXITCODE
