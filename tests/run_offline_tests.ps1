param([string]$Compiler = 'g++', [switch]$BuildOnly)
$ErrorActionPreference = 'Stop'
$outputDir = Join-Path $PSScriptRoot 'audit-build'
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
$executables = @()
foreach ($test in Get-ChildItem (Join-Path $PSScriptRoot '*_tests.cpp')) {
    $exe = Join-Path $outputDir ($test.BaseName + '.exe')
    $argsList = @('-std=c++17','-O0','-Wall','-Wextra',$test.FullName,'-o',$exe)
    & $Compiler @argsList
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $($test.Name)" }
    $executables += $exe
}
if ($BuildOnly) { exit 0 }
foreach ($test in $executables) {
    & $test
    if ($LASTEXITCODE -ne 0) { throw "Test failed: $test" }
}
Write-Output "PASS: $($executables.Count) test executables"
