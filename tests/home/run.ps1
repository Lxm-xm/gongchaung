$ErrorActionPreference="Stop"
Push-Location -LiteralPath "$PSScriptRoot\..\.."
try {
    $out = Join-Path ([System.IO.Path]::GetTempPath()) ("gongxun-test-" + [guid]::NewGuid())
    New-Item -ItemType Directory -Path $out | Out-Null
    foreach ($test in @("home","chassis")) {
        $src = @("tests/home/feedback.c")
        if ($test -eq "chassis") { $src = @("tests/chassis/feedback.c","app/chassis.c","app/odom.c","app/nav.c") }
        gcc -std=c11 -Wall -Itests/chassis -Itests/imu -Iapp -Ibsp -Ilink @src bsp/emm_v5.c bsp/emm_v5_wrap.c bsp/crane_home.c -lm -o "$out\$test.exe"
        if ($LASTEXITCODE) { throw "$test build failed" }
        & "$out\$test.exe"
        if ($LASTEXITCODE) { throw "$test test failed" }
        Remove-Item -LiteralPath "$out\$test.exe"
    }
    Remove-Item -LiteralPath $out
    python -B tests/home/serial_test.py
    if ($LASTEXITCODE) {throw "serial test failed"}
    python -B tools/serial_debug.py --selftest
    if ($LASTEXITCODE) {throw "selftest failed"}
} finally { Pop-Location }
