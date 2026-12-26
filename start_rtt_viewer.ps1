param([switch]$Sim)
$ErrorActionPreference = 'Stop'
$studio = Join-Path $PSScriptRoot 'tools/rm-wireless-rtt-studio'
$transport = if ($Sim) { 'sim' } else { 'openocd' }
$env:CMAKE_GENERATOR = 'MinGW Makefiles'
Push-Location $studio
try {
    if (!(Test-Path '.venv/Scripts/rm-wireless-rtt-studio.exe')) {
        uv sync --locked
        if ($LASTEXITCODE) { throw '工作台依赖安装失败' }
    }
    & ./.venv/Scripts/rm-wireless-rtt-studio.exe qt --transport $transport
    if ($LASTEXITCODE) { throw 'RTT 工作台启动失败' }
} finally {
    Pop-Location
}
