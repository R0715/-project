"""Build both CH1 orientations of the STM32F103C8 PA6 autonomous line follower."""

import argparse
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", type=Path, help="directory containing Arm GNU tools")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent

    def tool(name: str) -> str:
        if args.toolchain is None:
            return name
        suffix = ".exe" if sys.platform == "win32" else ""
        return str(args.toolchain.resolve() / (name + suffix))

    sources = sorted((root / "src").iterdir())
    with TemporaryDirectory(prefix="pa6-auto-") as build:
        for source in sources:
            shutil.copyfile(source, Path(build) / source.name)

        for side, ch1_is_left in (("left", 1), ("right", 0)):
            name = f"line_follow_auto_pa6_ch1_{side}"
            subprocess.run(
                [tool("arm-none-eabi-gcc"), "-mcpu=cortex-m3", "-mthumb", "-std=c11",
                 "-Os", "-ffreestanding", "-ffunction-sections", "-fdata-sections",
                 "-Wall", "-Wextra", "-Wconversion", "-Werror", "-nostdlib", "-I.",
                 "-DMOTOR_PINOUT=2", "-DMOTOR_SLOW_DECAY=1", "-DMOTOR_BRAKE_ON_STOP=1",
                 "-DMOTOR_PWM_LIMIT=340", f"-DCH1_IS_LEFT={ch1_is_left}",
                 "-T", "stm32f103c8.ld", "-Wl,--gc-sections",
                 *(source.name for source in sources if source.suffix == ".c"), "-lgcc",
                 "-o", f"{name}.elf"],
                cwd=build, check=True,
            )
            subprocess.run(
                [tool("arm-none-eabi-objcopy"), "-O", "ihex", f"{name}.elf", f"{name}.hex"],
                cwd=build, check=True,
            )
            output = root / f"{name}.hex"
            shutil.copyfile(Path(build) / output.name, output)
            print(output)


if __name__ == "__main__":
    main()
