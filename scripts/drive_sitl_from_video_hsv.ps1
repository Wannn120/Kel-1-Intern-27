# Hitung video lintasan.mp4 (HSV) dan kirim steering/throttle PWM ke Mission Planner SITL.
& "$PSScriptRoot\_run_py.ps1" -m tools.sitl_video_driver --video video\lintasan.mp4 --backend hsv --output output\sitl-video-hsv --display --save-video @args
exit $LASTEXITCODE
