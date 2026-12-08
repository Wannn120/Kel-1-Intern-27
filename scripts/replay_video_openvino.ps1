# Replay offline video lintasan.mp4 memakai model OpenVINO (tanpa aktuator) dan simpan video beranotasi.
& "$PSScriptRoot\_run_py.ps1" -m tools.replay_sim --video video\lintasan.mp4 --backend openvino --output output\replay-openvino --save-video @args
exit $LASTEXITCODE
