"""Build sensor_test.hex with Arm GNU Toolchain on PATH."""

from pathlib import Path
from shutil import copyfile
from subprocess import run


def main():
    bench = Path(__file__).resolve().parent
    line = bench.parent / "灰度循迹"
    avoidance = bench.parent / "超声波避障"
    build = bench / ".build" / "gnu"
    build.mkdir(parents=True, exist_ok=True)
    copyfile(bench.parent / "motor.h", build.parent / "motor.h")

    # Older Windows GCC builds cannot open Unicode paths in compiler arguments.
    for folder, filenames in (
        (bench, ("startup.c", "sensor_test.c", "stm32f1xx.h", "stm32f103c8.ld")),
        (line, ("line_follow.c", "line_follow.h")),
        (avoidance, ("r08_avoidance.c", "r08_avoidance.h",
                     "car_control.c", "car_control.h", "car_drive.h")),
    ):
        for filename in filenames:
            copyfile(folder / filename, build / filename)

    run(
        [
            "arm-none-eabi-gcc", "-mcpu=cortex-m3", "-mthumb", "-std=c11",
            "-Os", "-ffreestanding", "-ffunction-sections", "-fdata-sections",
            "-fno-stack-protector", "-Wall", "-Wextra", "-Werror", "-nostdlib",
            "-I.", "-Wl,--gc-sections", "-T", "stm32f103c8.ld",
            "startup.c", "sensor_test.c", "line_follow.c", "r08_avoidance.c",
            "car_control.c", "-lgcc", "-o", "sensor_test.elf",
        ],
        cwd=build, check=True,
    )
    run(
        ["arm-none-eabi-objcopy", "-O", "ihex", "sensor_test.elf", "sensor_test.hex"],
        cwd=build, check=True,
    )
    copyfile(build / "sensor_test.hex", bench / "sensor_test.hex")


if __name__ == "__main__":
    main()
