param([switch]$Test)
$ErrorActionPreference = 'Stop'
$compiler = Get-Command g++ -ErrorAction SilentlyContinue
if (-not $compiler) {
    throw 'g++ was not found. Install a Windows MinGW-w64 C++ toolchain and add its bin folder to PATH.'
}
$buildDirectory = Join-Path $PSScriptRoot 'build'
New-Item -ItemType Directory -Force -Path $buildDirectory | Out-Null
$source = Join-Path $PSScriptRoot 'src/main.cpp'
$includeDirectory = Join-Path $PSScriptRoot 'include'
$executable = Join-Path $buildDirectory 'scara_simulator.exe'
& $compiler.Source -std=c++17 -O2 -Wall -Wextra -static -municode -mwindows "-I$includeDirectory" $source -o $executable -lgdi32 -luser32
if ($LASTEXITCODE -ne 0) { throw 'Simulator compilation failed.' }
Write-Host "Built $executable"
if ($Test) {
    $testExecutable = Join-Path $buildDirectory 'kinematics_tests.exe'
    & $compiler.Source -std=c++17 -O2 -Wall -Wextra -static "-I$includeDirectory" (Join-Path $PSScriptRoot 'tests/kinematics_tests.cpp') -o $testExecutable
    if ($LASTEXITCODE -ne 0) { throw 'Test compilation failed.' }
    & $testExecutable
    if ($LASTEXITCODE -ne 0) { throw 'Kinematics tests failed.' }
}
