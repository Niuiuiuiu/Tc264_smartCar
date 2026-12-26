# Host-only regression. Keep the hardware stubs and executable outside the ADS project.
$ErrorActionPreference = 'Stop'
$build = Join-Path ([IO.Path]::GetTempPath()) ("tc264-test-" + [guid]::NewGuid())
$headers = @('IfxStm.h', 'IfxStm_reg.h', 'zf_common_interrupt.h', 'zf_driver_exti.h',
    'zf_driver_gpio.h', 'zf_driver_pwm.h', 'zf_driver_encoder.h', 'zf_device_mt9v03x_double.h')
$exe = Join-Path $build 'test_line_follow.exe'
New-Item -ItemType Directory -Path $build | Out-Null
Push-Location (Split-Path $PSScriptRoot -Parent)
try {
    foreach ($header in $headers) {
        New-Item -ItemType File -Path (Join-Path $build $header) | Out-Null
    }
    @'
#include <stdint.h>
typedef int pwm_channel_enum, gpio_pin_enum, encoder_index_enum, encoder_channel1_enum, encoder_channel2_enum;
#define MT9V03X_1_H 120
#define MT9V03X_1_W 188
extern uint8_t mt9v03x_image_1[MT9V03X_1_H][MT9V03X_1_W];
extern uint32_t MODULE_STM0;
#define mt9v03x_finish_flag_1 1
#define mt9v03x_double_init(camera) 0
#define IfxStm_getFrequency(stm) 1000U
#define IfxStm_getLower(stm) (*(stm))
#define __dsync() ((void)0)
#define interrupt_global_disable() 0U
#define interrupt_global_enable(saved) ((void)(saved))
#define gpio_get_level(pin) 0
#define exti_flag_get(pin) 0
'@ | Set-Content -Encoding ascii (Join-Path $build 'host.h')

    gcc -std=c99 -O2 -Wall -Werror -Wno-unknown-pragmas -Wno-array-parameter `
        -I $build -include host.h -I code -I code/Lib/Lib_pid -I code/Lib/Lib_filter `
        -I code/Lib/Lib_Typedef -I code/Lib/Lib_math -x c tools/line_follow_test.c.in `
        code/line_follow_task.c code/line_detect.c code/ipm.c code/pure_pursuit.c -lm -o $exe
    if ($LASTEXITCODE -ne 0) { throw 'Host build failed' }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw 'Line following regression failed' }
}
finally {
    Pop-Location
    foreach ($file in ($headers + @('host.h', 'test_line_follow.exe'))) {
        $path = Join-Path $build $file
        if (Test-Path -LiteralPath $path) { Remove-Item -LiteralPath $path }
    }
    [IO.Directory]::Delete($build)
}
