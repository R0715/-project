"""Build the R08-FT full-pin verification firmware (r08_ft_pin_check.hex)."""

import argparse
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

COMMON_FLAGS = [
    "-std=c11",
    "-Os",
    "-ffreestanding",
    "-Wall",
    "-Wextra",
    "-Wconversion",
    "-Werror",
    "-DMOTOR_PINOUT=3",
    "-DMOTOR_SLOW_DECAY=1",
    "-DMOTOR_BRAKE_ON_STOP=1",
    "-DMOTOR_PWM_LIMIT=340",
    "-DPA6_AVOIDANCE=1",
]

SRC_FILES = [
    "startup.c",
    "sys_tick.c",
    "debug_uart.c",
    "motor_stm32.c",
    "pa6_sonar.c",
    "line_follow.c",
]


def tool_path(toolchain: Path | None, name: str) -> str:
    if toolchain is None:
        return name
    suffix = ".exe" if sys.platform == "win32" else ""
    return str(toolchain.resolve() / (name + suffix))


def build_with_gcc(root: Path, output: Path, toolchain: Path | None) -> None:
    src_dir = root / "src"
    pin_check_c = Path(__file__).resolve().parent / "pin_check.c"
    with TemporaryDirectory(prefix="r08-ft-pin-check-") as tmp:
        build_dir = Path(tmp)
        for item in src_dir.iterdir():
            shutil.copyfile(item, build_dir / item.name)
        shutil.copyfile(pin_check_c, build_dir / "pin_check.c")

        c_files = [*SRC_FILES, "pin_check.c"]
        subprocess.run(
            [
                tool_path(toolchain, "arm-none-eabi-gcc"),
                "-mcpu=cortex-m3",
                "-mthumb",
                "-ffunction-sections",
                "-fdata-sections",
                "-nostdlib",
                "-I.",
                *COMMON_FLAGS,
                "-T",
                "stm32f103c8.ld",
                "-Wl,--gc-sections",
                *c_files,
                "-lgcc",
                "-o",
                "r08_ft_pin_check.elf",
            ],
            cwd=build_dir,
            check=True,
        )
        subprocess.run(
            [
                tool_path(toolchain, "arm-none-eabi-objcopy"),
                "-O",
                "ihex",
                "r08_ft_pin_check.elf",
                "r08_ft_pin_check.hex",
            ],
            cwd=build_dir,
            check=True,
        )
        output.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(build_dir / "r08_ft_pin_check.hex", output)


def build_with_clang(root: Path, output: Path) -> None:
    src_dir = root / "src"
    pin_check_dir = Path(__file__).resolve().parent
    clang = subprocess.check_output(["xcrun", "--find", "clang"], text=True).strip()
    ld = subprocess.check_output(["xcrun", "--find", "ld"], text=True).strip()
    with TemporaryDirectory(prefix="r08-ft-pin-check-") as tmp:
        build_dir = Path(tmp)
        objs = []
        for name in SRC_FILES:
            obj = build_dir / f"{Path(name).stem}.o"
            subprocess.run(
                [
                    clang,
                    "-target",
                    "armv7m-apple-ios",
                    "-fno-pic",
                    "-fno-pie",
                    "-fno-stack-protector",
                    "-fno-common",
                    "-I",
                    str(src_dir),
                    *COMMON_FLAGS,
                    "-c",
                    str(src_dir / name),
                    "-o",
                    str(obj),
                ],
                check=True,
            )
            objs.append(str(obj))

        pin_obj = build_dir / "pin_check.o"
        subprocess.run(
            [
                clang,
                "-target",
                "armv7m-apple-ios",
                "-fno-pic",
                "-fno-pie",
                "-fno-stack-protector",
                "-fno-common",
                "-I",
                str(src_dir),
                *COMMON_FLAGS,
                "-c",
                str(pin_check_dir / "pin_check.c"),
                "-o",
                str(pin_obj),
            ],
            check=True,
        )
        objs.append(str(pin_obj))

        macho = build_dir / "r08_ft_pin_check.macho"
        subprocess.run(
            [
                ld,
                "-arch",
                "armv7m",
                "-static",
                "-e",
                "_Reset_Handler",
                "-u",
                "_vector_table",
                "-dead_strip",
                "-no_uuid",
                "-segalign",
                "0x20",
                "-segaddr",
                "__VECTORS",
                "0x08000000",
                "-segaddr",
                "__TEXT",
                "0x08000400",
                "-segaddr",
                "__DATA",
                "0x20000000",
                "-o",
                str(macho),
                *objs,
            ],
            check=True,
        )
        output.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(
            [
                sys.executable,
                str(pin_check_dir / "macho_to_hex.py"),
                str(macho),
                str(output),
            ],
            check=True,
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", type=Path, help="directory containing Arm GNU tools")
    parser.add_argument("--output", type=Path, help="output HEX path")
    parser.add_argument("--clang", action="store_true", help="force macOS Xcode clang + ld")
    args = parser.parse_args()

    root = Path(__file__).resolve().parent.parent
    output = args.output.resolve() if args.output else root / "固件" / "r08_ft_pin_check.hex"

    use_clang = args.clang
    if not use_clang and args.toolchain is None and shutil.which("arm-none-eabi-gcc") is None:
        if sys.platform == "darwin":
            use_clang = True

    if use_clang:
        build_with_clang(root, output)
    else:
        build_with_gcc(root, output, args.toolchain)
    print(output)


if __name__ == "__main__":
    main()
