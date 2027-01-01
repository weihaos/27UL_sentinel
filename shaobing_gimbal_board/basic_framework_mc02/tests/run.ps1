param([string]$Compiler = 'gcc', [string]$EdgeCsv, [switch]$SkipHomeModel)
$ErrorActionPreference = 'Stop'
function Invoke-SentinelTest([string]$Name, [string[]]$Options, [string[]]$Cases) {
    $exe = Join-Path ([IO.Path]::GetTempPath()) ("sentinel-$Name-" + [guid]::NewGuid() + '.exe')
    try {
        & $Compiler -std=gnu11 -Wall -Wextra -Werror -O2 -fshort-enums -UNDEBUG @Options -lm -o $exe
        if ($LASTEXITCODE) { throw "$Name build failed" }
        if ($Cases) {
            foreach ($case in $Cases) {
                & $exe $case
                if ($LASTEXITCODE) { throw "$Name regression failed at $case" }
            }
        } else {
            & $exe
            if ($LASTEXITCODE) { throw "$Name regression failed" }
        }
    } finally {
        if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
    }
}
$Compiler = (Get-Command $Compiler -CommandType Application | Select-Object -First 1).Source
$savedPath = $env:Path
Push-Location (Join-Path $PSScriptRoot '..')
try {
    $env:Path = (Split-Path -Parent $Compiler) + [IO.Path]::PathSeparator + $savedPath
    $links = @('-Itests/links/mocks', '-Ibsp/usart', '-Imodules/master_machine', '-Imodules/remote',
        'bsp/usart/bsp_usart.c', 'modules/master_machine/master_process.c',
        'modules/master_machine/seasky_protocol.c', 'modules/remote/remote_control.c')
    $control = @('-Itests/control/mocks', '-Iapplication', '-Iapplication/cmd', '-Iapplication/gimbal',
        '-Iapplication/shoot', '-Ibsp/can', '-Imodules', '-Imodules/motor', '-Imodules/algorithm',
        '-Imodules/daemon', '-Imodules/motor/DJImotor', '-Imodules/motor/LKmotor',
        '-Imodules/message_center', '-Imodules/can_comm',
        'modules/message_center/message_center.c', 'modules/algorithm/dual_yaw.c',
        'modules/motor/DJImotor/dji_motor.c', 'modules/motor/LKmotor/LK6010.c',
        'modules/algorithm/controller.c')
    $control += $links + @('-Itests/motors/mocks')
    if ($SkipHomeModel) { $control += '-DSKIP_HOME_MODEL' }
    Invoke-SentinelTest 'control' ($control + 'tests/control/test_control.c')
    $switch = $control + 'tests/control/test_switch.c'
    $edges = @('case,ms,source,live,clear,yaw_goal,yaw_ref,big_ref,big_dps,small_ref,small_ff_dps,pitch_ref,Kbig_per_s,Ksmall_per_s,Kpitch_per_s,pitch_I,big0,big1,small0,small1,pitch0,pitch1')
    $edges += Invoke-SentinelTest 'switch' $switch @('held','loss','no_fire','race','world','worldneg','wrap','wrapneg','clip')
    $edges += Invoke-SentinelTest 'continuous' ($switch + '-DVISION_YAW_WRAPPED=0') @('wrap','clip')
    if ($EdgeCsv) { Set-Content -LiteralPath $EdgeCsv -Encoding Ascii -Value $edges }
    'PASS switching: hold, timeout, reacquisition, mode 0, gap, wrap policies and small-axis clipping'
    Invoke-SentinelTest 'links' ($links + @('tests/links/test_links.c'))
    Invoke-SentinelTest 'links-mode0' ($links + @('tests/links/test_links.c','-DVISION_NO_FIRE_HAS_TARGET=1'))
    & "$PSScriptRoot/motors/run.ps1" -Compiler $Compiler
    Invoke-SentinelTest 'chassis' @('../../shaobing_chassis_board/basic_framework_mc02/tests/test_chassis_guard.c')
    & '../../shaobing_chassis_board/basic_framework_mc02/tests/can/run.ps1' -Compiler $Compiler
} finally {
    $env:Path = $savedPath
    Pop-Location
}
