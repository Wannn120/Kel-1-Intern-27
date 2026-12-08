# Hitung video lintasan.mp4 (OpenVINO) dan kirim steering/throttle PWM ke Mission Planner SITL.
& "$PSScriptRoot\_run_py.ps1" -m tools.sitl_video_driver --video video\lintasan.mp4 --backend openvino --output output\sitl-video-openvino --display --save-video @args
exit $LASTEXITCODE
