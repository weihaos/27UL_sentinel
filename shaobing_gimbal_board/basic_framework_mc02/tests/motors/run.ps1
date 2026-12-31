param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$exe = Join-Path ([IO.Path]::GetTempPath()) ("sentinel-motors-" + [guid]::NewGuid() + '.exe')
Push-Location (Join-Path $PSScriptRoot '../..')
try {
    $argsList = @(
        '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-fshort-enums', '-UNDEBUG',
        '-Itests/motors/mocks', '-Ibsp/can', '-Imodules', '-Imodules/motor',
        '-Imodules/algorithm', '-Imodules/daemon', '-Imodules/motor/DJImotor', '-Imodules/motor/LKmotor',
        'tests/motors/test_motors.c', 'modules/motor/DJImotor/dji_motor.c',
        'modules/motor/LKmotor/LK6010.c', 'modules/algorithm/controller.c', '-lm', '-o', $exe
    )
    & $Compiler @argsList
    if ($LASTEXITCODE -ne 0) { throw 'Motor regression build failed' }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw 'Motor regression failed' }
}
finally {
    Pop-Location
    if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
}
