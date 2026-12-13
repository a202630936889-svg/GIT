param([string]$ToolchainBin)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true

if (-not $ToolchainBin) {
    $gcc = Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue
    if ($gcc) {
        $ToolchainBin = Split-Path $gcc.Source
    } else {
        $gcc = Get-ChildItem 'C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins\*gnu-tools*\tools\bin\arm-none-eabi-gcc.exe' |
            Sort-Object FullName -Descending | Select-Object -First 1
        if (-not $gcc) { throw 'Pass -ToolchainBin with the GNU Arm toolchain bin directory.' }
        $ToolchainBin = $gcc.DirectoryName
    }
}

$out = Join-Path $PSScriptRoot 'hex'
New-Item -ItemType Directory -Force $out | Out-Null
$elf = Join-Path $out 'car_f427_fixed.elf'
$mdk = Join-Path $PSScriptRoot 'MDK-ARM'
[xml]$project = Get-Content -Raw -LiteralPath (Join-Path $mdk 'car_f427.uvprojx')
$sources = @($project.SelectNodes('//File/FilePath') |
    ForEach-Object { $_.InnerText } |
    Where-Object { $_ -like '*.c' } |
    ForEach-Object { (Resolve-Path -LiteralPath (Join-Path $mdk $_)).Path })
$sources += (Join-Path $PSScriptRoot 'gcc/init.c')
$sources += (Join-Path $PSScriptRoot 'Drivers/CMSIS/Device/ST/STM32F4xx/Source/Templates/gcc/startup_stm32f427xx.s')

$includeDirs = @('Core/Inc', 'User', 'Drivers/STM32F4xx_HAL_Driver/Inc', 'Drivers/STM32F4xx_HAL_Driver/Inc/Legacy',
    'Drivers/CMSIS/Device/ST/STM32F4xx/Include', 'Drivers/CMSIS/Include')
$includes = $includeDirs | ForEach-Object { '-I' + (Join-Path $PSScriptRoot $_) }
$options = @(
    '-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard',
    '-std=c11', '-Os', '-g3', '-Wall', '-Wextra', '-ffunction-sections', '-fdata-sections',
    '-DUSE_HAL_DRIVER', '-DSTM32F427xx', '-DUSER_VECT_TAB_ADDRESS', '-DHSE_VALUE=12000000U',
    '-nostartfiles', '--specs=nano.specs', '-Wl,--gc-sections',
    "-Wl,-Map,$out/car_f427_fixed.map", '-T', (Join-Path $PSScriptRoot 'gcc/stm32f427ii.ld')
)

& (Join-Path $ToolchainBin 'arm-none-eabi-gcc.exe') @options @includes @sources -o $elf
& (Join-Path $ToolchainBin 'arm-none-eabi-objcopy.exe') -O ihex $elf (Join-Path $out 'car_f427_fixed.hex')
& (Join-Path $ToolchainBin 'arm-none-eabi-objcopy.exe') -O binary $elf (Join-Path $out 'car_f427_fixed.bin')
& (Join-Path $ToolchainBin 'arm-none-eabi-size.exe') $elf
