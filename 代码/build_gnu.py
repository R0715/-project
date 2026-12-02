"""使用 PATH 中的 arm-none-eabi-gcc 一键构建整车固件 car_firmware.hex（兼容 Windows 中文路径）。"""

from pathlib import Path
from shutil import copyfile
from subprocess import run

SOURCES = (
    ("Start", ("stm32f1xx.h", "startup.c", "stm32f103c8.ld")),
    ("System", ("sys_tick.h", "sys_tick.c", "debug_uart.h", "debug_uart.c")),
    ("HARDWARE/MOTOR", ("motor.h", "motor_stm32.h", "motor_stm32.c")),
    ("HARDWARE/SENSOR", ("r08_avoidance.h", "r08_avoidance.c")),
    (
        "Control",
        (
            "car_control.h",
            "car_control.c",
            "car_drive.h",
            "car_drive.c",
            "line_follow.h",
            "line_follow.c",
            "line_follow_motor.h",
            "line_follow_motor.c",
        ),
    ),
    ("User", ("car_config.h", "stm32f1xx_it.h", "stm32f1xx_it.c", "main.c")),
)


def main() -> None:
    root = Path(__file__).resolve().parent
    build = root / ".build" / "gnu"
    build.mkdir(parents=True, exist_ok=True)

    c_files = []
    for folder, names in SOURCES:
        for name in names:
            copyfile(root / folder / name, build / name)
            if name.endswith(".c"):
                c_files.append(name)

    run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m3",
            "-mthumb",
            "-std=c11",
            "-Os",
            "-ffreestanding",
            "-ffunction-sections",
            "-fdata-sections",
            "-fno-stack-protector",
            "-DMOTOR_PINOUT=1",
            "-DMOTOR_SLOW_DECAY=1",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-nostdlib",
            "-I.",
            "-Wl,--gc-sections",
            "-T",
            "stm32f103c8.ld",
            *c_files,
            "-lgcc",
            "-o",
            "car_firmware.elf",
        ],
        cwd=build,
        check=True,
    )
    run(
        ["arm-none-eabi-objcopy", "-O", "ihex", "car_firmware.elf", "car_firmware.hex"],
        cwd=build,
        check=True,
    )
    copyfile(build / "car_firmware.hex", root / "car_firmware.hex")


if __name__ == "__main__":
    main()
