"""Build both CH1 orientations of the PA6 autonomous line follower with corner handling."""

import argparse
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", type=Path, help="directory containing Arm GNU tools")
    parser.add_argument("--sample-ms", type=int, choices=(5, 10), default=10,
                        help="gray sensor sampling interval in milliseconds")
    parser.add_argument("--loss-confirm-ms", type=int, choices=(0, 15), default=0,
                        help="all-white confirmation interval in milliseconds")
    parser.add_argument("--loss-probe-ms", type=int, choices=(0, 100, 3000), default=0,
                        help="slow probing interval after a confirmed all-white reading")
    parser.add_argument("--loss-wait-ms", type=int, choices=(0, 3000), default=0,
                        help="braked wait for a valid line after the probe interval")
    args = parser.parse_args()
    if args.loss_wait_ms and not args.loss_probe_ms:
        parser.error("--loss-wait-ms requires a nonzero --loss-probe-ms")
    root = Path(__file__).resolve().parent
    output_dir = root / "build"
    output_dir.mkdir(exist_ok=True)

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
            name = f"line_follow_auto_pa6_ch1_{side}_corner"
            if args.sample_ms == 5:
                name += "_200hz"
            if args.loss_confirm_ms:
                name += f"_loss{args.loss_confirm_ms}ms"
            if args.loss_probe_ms:
                name += f"_probe{args.loss_probe_ms}ms"
            if args.loss_wait_ms:
                name += f"_wait{args.loss_wait_ms}ms"
            subprocess.run(
                [tool("arm-none-eabi-gcc"), "-mcpu=cortex-m3", "-mthumb", "-std=c11",
                 "-Os", "-ffreestanding", "-ffunction-sections", "-fdata-sections",
                 "-Wall", "-Wextra", "-Wconversion", "-Werror", "-nostdlib", "-I.",
                 "-DMOTOR_PINOUT=2", "-DMOTOR_SLOW_DECAY=1", "-DMOTOR_BRAKE_ON_STOP=1",
                 "-DMOTOR_PWM_LIMIT=340", f"-DCH1_IS_LEFT={ch1_is_left}",
                 f"-DLINE_SAMPLE_MS={args.sample_ms}",
                 f"-DLINE_LOSS_CONFIRM_MS={args.loss_confirm_ms}",
                 f"-DLINE_LOSS_PROBE_MS={args.loss_probe_ms}",
                 f"-DLINE_LOSS_WAIT_MS={args.loss_wait_ms}",
                 "-T", "stm32f103c8.ld", "-Wl,--gc-sections",
                 *(source.name for source in sources if source.suffix == ".c"), "-lgcc",
                 "-o", f"{name}.elf"],
                cwd=build, check=True,
            )
            subprocess.run(
                [tool("arm-none-eabi-objcopy"), "-O", "ihex", f"{name}.elf", f"{name}.hex"],
                cwd=build, check=True,
            )
            output = output_dir / f"{name}.hex"
            shutil.copyfile(Path(build) / output.name, output)
            print(output)


if __name__ == "__main__":
    main()
