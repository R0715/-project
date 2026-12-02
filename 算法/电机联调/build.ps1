param(
    [string]$ArmBin = $env:ARM_GCC_BIN,
    [string]$CmsisRoot = $env:STM32F1_CMSIS,
    [ValidateSet('r08', 'wheeltec', 'both')]
    [string]$Pinout = 'both',
    [switch]$SlowDecay,
    [ValidateRange(-1, 1)]
    [int]$SwapAB = -1,
    [ValidateSet('-1', '1')]
    [int]$LeftDriveSign = 1,
    [ValidateSet('-1', '1')]
    [int]$RightDriveSign = 1,
    [ValidateSet('-1', '1')]
    [int]$LeftEncoderSign = 1,
    [ValidateSet('-1', '1')]
    [int]$RightEncoderSign = 1
)

$ErrorActionPreference = 'Stop'
if (-not $ArmBin) {
    $compiler = Get-Command arm-none-eabi-gcc -ErrorAction SilentlyContinue
    if ($compiler) {
        $ArmBin = Split-Path -Parent $compiler.Source
    } else {
        $ArmBin = 'D:/RT-ThreadStudio/repo/Extract/ToolChain_Support_Packages/ARM/GNU_Tools_for_ARM_Embedded_Processors/10.2.1/bin'
    }
}
if (-not $CmsisRoot) {
    $CmsisRoot = 'D:/RT-ThreadStudio/repo/Extract/Chip_Support_Packages/RealThread/STM32F1/0.1.9/libraries/CMSIS'
}

$ArmBin = (Resolve-Path -LiteralPath $ArmBin).Path
$CmsisRoot = (Resolve-Path -LiteralPath $CmsisRoot).Path
$toolSuffix = if ($IsWindows -or $PSVersionTable.PSEdition -eq 'Desktop') { '.exe' } else { '' }
$gcc = Join-Path $ArmBin "arm-none-eabi-gcc$toolSuffix"
$objcopy = Join-Path $ArmBin "arm-none-eabi-objcopy$toolSuffix"
$size = Join-Path $ArmBin "arm-none-eabi-size$toolSuffix"
$coreInclude = Join-Path $CmsisRoot 'Include'
$deviceInclude = Join-Path $CmsisRoot 'Device/ST/STM32F1xx/Include'
if (-not (Test-Path -LiteralPath $gcc -PathType Leaf)) {
    throw 'Arm GNU Toolchain not found. Provide -ArmBin for its bin directory.'
}
if (-not (Test-Path -LiteralPath (Join-Path $deviceInclude 'stm32f1xx.h') -PathType Leaf) -or
    -not (Test-Path -LiteralPath (Join-Path $coreInclude 'core_cm3.h') -PathType Leaf)) {
    throw 'STM32F1 CMSIS headers not found. Provide -CmsisRoot for the CMSIS directory.'
}

$profiles = if ($Pinout -eq 'both') { @('r08', 'wheeltec') } else { @($Pinout) }
$decayName = if ($SlowDecay) { 'slow' } else { 'fast' }
$decay = [int][bool]$SlowDecay
Push-Location -LiteralPath $PSScriptRoot
try {
    New-Item -ItemType Directory -Path 'build' -Force | Out-Null
    foreach ($profile in $profiles) {
        $profileId = if ($profile -eq 'r08') { 1 } else { 2 }
        $swap = if ($SwapAB -eq -1) { [int]($profile -eq 'wheeltec') } else { $SwapAB }
        $name = "motor_bench_${profile}_${decayName}"
        $elf = "build/$name.elf"
        $hex = "build/$name.hex"

        & $gcc -mcpu=cortex-m3 -mthumb -std=c11 -Os -Wall -Wextra -Wconversion -Werror `
            -ffunction-sections -fdata-sections -ffreestanding -nostartfiles --specs=nosys.specs `
            -DSTM32F103xB "-DMOTOR_PINOUT=$profileId" "-DMOTOR_SLOW_DECAY=$decay" `
            -DMOTOR_PWM_LIMIT=120 -DMOTOR_BRAKE_ON_STOP=0 `
            "-DBENCH_SWAP_AB=$swap" "-DBENCH_LEFT_DRIVE_SIGN=$LeftDriveSign" `
            "-DBENCH_RIGHT_DRIVE_SIGN=$RightDriveSign" "-DBENCH_LEFT_ENCODER_SIGN=$LeftEncoderSign" `
            "-DBENCH_RIGHT_ENCODER_SIGN=$RightEncoderSign" -isystem $coreInclude -isystem $deviceInclude `
            -T stm32f103c8.ld '-Wl,--gc-sections' "-Wl,-Map,build/$name.map" `
            startup.S bench.c motor_stm32.c -o $elf
        if ($LASTEXITCODE -ne 0) { throw "Firmware build failed: $name" }
        & $objcopy -O ihex $elf $hex
        if ($LASTEXITCODE -ne 0) { throw "HEX conversion failed: $name" }
        & $size $elf
        if ($LASTEXITCODE -ne 0) { throw "Firmware size check failed: $name" }
    }
} finally {
    Pop-Location
}
