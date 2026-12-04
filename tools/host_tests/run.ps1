param([string]$CC = 'gcc')

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$code = Join-Path $root 'code'
$stubs = Join-Path $PSScriptRoot 'stubs'
$exe = Join-Path ([IO.Path]::GetTempPath()) ('tc264-line-follow-' + [guid]::NewGuid().ToString('N') + '.exe')

try {
    & $CC -std=c99 -Wall -Wextra -Werror -pedantic '-DLINE_FOLLOW_ENABLE=1' `
        '-I' $code '-I' $stubs '-x' 'c' `
        (Join-Path $PSScriptRoot 'line_follow_test.c.in') `
        (Join-Path $code 'pure_pursuit.c') `
        (Join-Path $code 'line_follow_task.c') `
        (Join-Path $code 'line_detect.c') `
        (Join-Path $code 'ipm.c') '-lm' '-o' $exe
    if ($LASTEXITCODE -ne 0) { throw "Host build failed ($LASTEXITCODE)" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "Host tests failed ($LASTEXITCODE)" }
}
finally {
    if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
}