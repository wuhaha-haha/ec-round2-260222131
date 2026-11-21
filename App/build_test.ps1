# 核心逻辑一键编译+跑测试（Windows / MinGW gcc）
# 用法：powershell -ExecutionPolicy Bypass -File .\build_test.ps1
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$gcc  = 'D:\mingw\bin\gcc.exe'
if (-not (Test-Path $gcc)) { $gcc = 'gcc' }

New-Item -ItemType Directory -Force -Path "$here\build" | Out-Null

& $gcc -std=c11 -O1 -g -Wall -Wextra `
    -I "$here\inc" -I "$here\port" `
    "$here\test\test_main.c" "$here\port\bsp_stub.c" `
    "$here\src\config.c" "$here\src\protocol.c" "$here\src\servo_map.c" `
    "$here\src\interp.c" "$here\src\tx_ring.c" "$here\src\control.c" `
    "$here\src\as5600.c" "$here\src\base_ctrl.c" `
    -lm -o "$here\build\test_core.exe"
if ($LASTEXITCODE -ne 0) { throw "编译失败" }

& "$here\build\test_core.exe"
exit $LASTEXITCODE
