# Menjalankan seluruh unit test pytest.
& "$PSScriptRoot\_run_py.ps1" -m pytest -q @args
exit $LASTEXITCODE
