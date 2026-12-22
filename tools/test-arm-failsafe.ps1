param([string]$Compiler = 'C:\msys64\ucrt64\bin\gcc.exe')
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if (Test-Path -LiteralPath $Compiler) {
    $env:PATH = (Split-Path -Parent $Compiler) + ';' + $env:PATH
}
$testOutput = Join-Path $root 'build-release'
New-Item -ItemType Directory -Path $testOutput -Force | Out-Null
$exe = Join-Path $testOutput 'arm_failsafe_test.exe'
& $Compiler -std=c11 -Wall -Wextra -Werror "$root/tests/arm_failsafe_test.c" -o $exe
if ($LASTEXITCODE -ne 0) { throw 'arm_failsafe_test compilation failed' }
& $exe
if ($LASTEXITCODE -ne 0) { throw 'arm_failsafe_test failed' }
