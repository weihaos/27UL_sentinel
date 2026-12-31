# Run from any directory with a host GCC or pass -Compiler C:\path\to\gcc.exe.
param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'

$gcc = (Get-Command -Name $Compiler -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../../../..')).Path
$exe = Join-Path ([IO.Path]::GetTempPath()) ("sentinel-can-" + [Guid]::NewGuid().ToString('N') + '.exe')
$savedPath = $env:PATH
try {
    $env:PATH = (Split-Path -Parent $gcc) + [IO.Path]::PathSeparator + $savedPath
    foreach ($board in 'chassis', 'gimbal') {
        $src = Join-Path $root "shaobing_${board}_board/basic_framework_mc02"
        $flags = @(
            '-std=c11', '-pedantic', '-Wall', '-Wextra', '-Werror', '-O2', '-fstack-protector-strong'
            "-I$PSScriptRoot/mocks", "-I$src/bsp/can", "-I$src/modules/can_comm"
            "-I$src/modules/algorithm", "-I$src/modules/daemon"
        )
        if ($board -eq 'chassis') { $flags += '-DCHASSIS' }
        $sourceFiles = @(
            "$PSScriptRoot/test_can.c", "$src/bsp/can/bsp_can.c"
            "$src/modules/can_comm/can_comm.c", "$src/modules/algorithm/crc8.c"
        )
        & $gcc @flags @sourceFiles -o $exe
        if ($LASTEXITCODE -ne 0) { throw "Failed to build CAN replay for $board" }
        # 12 sizes per process to stay within the board's 14 standard filters.
        foreach ($first in 1, 13, 25, 37, 49) {
            & $exe $first
            if ($LASTEXITCODE -ne 0) { throw "CAN replay failed for $board from payload length $first" }
        }
        Write-Output "PASS $board CAN replay (FIFO, HAL errors, CRC/DLC, timeout, wrap, 284 interrupted sends)"
    }
}
finally {
    $env:PATH = $savedPath
    if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe -Force }
}
