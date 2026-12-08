# Replay offline video lintasan.mp4 memakai detektor HSV (tanpa aktuator) dan simpan video beranotasi.
& "$PSScriptRoot\_run_py.ps1" -m tools.replay_sim --video video\lintasan.mp4 --backend hsv --output output\replay-hsv --save-video @args
exit $LASTEXITCODE
