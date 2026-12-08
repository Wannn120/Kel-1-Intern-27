# Kalibrasi rentang HSV pada video lintasan.mp4 (bisa isi argumen label: be, bg, bk, br, sy).
if ($args.Count -eq 1 -and $args[0] -in @("be", "bg", "bk", "br", "sy")) {
    & "$PSScriptRoot\_run_py.ps1" -m tools.hsv_calibrator --video video\lintasan.mp4 --label $args[0]
} else {
    & "$PSScriptRoot\_run_py.ps1" -m tools.hsv_calibrator --video video\lintasan.mp4 --label br @args
}
exit $LASTEXITCODE
