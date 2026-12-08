# Helper internal untuk menjalankan modul Python dengan .venv dan PYTHONPATH=src.
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

$srcPath = Join-Path $root "src"
$sep = [IO.Path]::PathSeparator
$parts = if ($env:PYTHONPATH) { $env:PYTHONPATH -split [regex]::Escape($sep) } else { @() }
if ($parts -notcontains "src" -and $parts -notcontains $srcPath) {
    $env:PYTHONPATH = if ($env:PYTHONPATH) { "$srcPath$sep$($env:PYTHONPATH)" } else { $srcPath }
}

$venvPython = Join-Path $root ".venv\Scripts\python.exe"
$pythonExe = if (Test-Path $venvPython) { $venvPython } else { "python" }
& $pythonExe @args
exit $LASTEXITCODE
