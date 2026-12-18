# Run all unit tests (C# + Python). From the repo root:
#   .\run-tests.ps1
param(
    [ValidateSet("Debug", "Release")]
    [string]$Configuration = "Release"
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $root

function Find-Python {
    if ($env:PYTHON) { return $env:PYTHON }
    foreach ($candidate in @(
            (Join-Path $root ".venv\Scripts\python.exe"),
            (Join-Path $root "Geo.Python\.venv\Scripts\python.exe")
        )) {
        if (Test-Path $candidate) { return $candidate }
    }
    $cmd = Get-Command python -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    $py = Get-Command py -ErrorAction SilentlyContinue
    if ($py) { return @($py.Source, "-3") }
    throw "Python 3.10+ not found. Put it on PATH, set PYTHON, or create .venv at the repo root."
}

Write-Host "== C# (dotnet test) ==" -ForegroundColor Cyan
dotnet test (Join-Path $root "camber.sln") --configuration $Configuration --nologo
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host ""
Write-Host "== Python (unittest) ==" -ForegroundColor Cyan
$python = Find-Python
$pythonDir = Join-Path $root "Geo.Python\python"
$pythonTestsDir = Join-Path $pythonDir "tests"
$testTempDir = Join-Path $root "Geo.Python\obj\test-tmp"
$null = New-Item -ItemType Directory -Path $testTempDir -Force
$previousTemp = $env:TEMP
$previousTmp = $env:TMP
$env:CAMBER_PROGRESS = "0"
$env:TEMP = $testTempDir
$env:TMP = $testTempDir
# Some GUI tests share setup helpers by importing sibling test modules by their
# filename. Keep both the package root and test directory importable.
$env:PYTHONPATH = "$pythonDir$([IO.Path]::PathSeparator)$pythonTestsDir"
$testModules = @(& git -C $root ls-files --cached --others --exclude-standard -- "Geo.Python/python/tests/test_*.py" |
    Where-Object { Test-Path (Join-Path $root $_) } |
    ForEach-Object { $_ -replace '^Geo\.Python/python/', '' -replace '/', '.' -replace '\.py$', '' })
if ($LASTEXITCODE -ne 0) { throw "Could not enumerate Python tests from the Git worktree." }
if ($testModules.Count -eq 0) { throw "No non-ignored Python tests found." }

# unittest discovery also imports locally ignored example tests (such as the
# unfinished bike-model tests). Use Git's tracked/unignored file set so those
# local-only files remain available without breaking the repository test run.
Push-Location $pythonDir
try {
if ($python -is [array]) {
    & $python[0] $python[1] -m unittest @testModules -v
} else {
    & $python -m unittest @testModules -v
}
} finally {
    Pop-Location
    if ($null -eq $previousTemp) { Remove-Item Env:TEMP -ErrorAction SilentlyContinue } else { $env:TEMP = $previousTemp }
    if ($null -eq $previousTmp) { Remove-Item Env:TMP -ErrorAction SilentlyContinue } else { $env:TMP = $previousTmp }
}
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host ""
Write-Host "All tests passed." -ForegroundColor Green
