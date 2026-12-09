"""Build the PA6 line follower, with optional ultrasonic avoidance."""

import argparse
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", type=Path, help="directory containing Arm GNU tools")
    parser.add_argument("--output-dir", type=Path, help="HEX output directory (default: build/)")
    parser.add_argument("--pinout", choices=("r08-ft", "pa6"), default="r08-ft",
                        help="hardware pinout (default: r08-ft)")
    parser.add_argument("--ch1", choices=("left", "right", "both"), default="both",
                        help="position of CH1 on the car (default: build both)")
    parser.add_argument("--sample-ms", type=int, choices=(5, 10), default=10,
                        help="gray sensor sampling interval in milliseconds")
    parser.add_argument("--loss-confirm-ms", type=int, choices=(0, 15, 40, 80), default=0,
                        help="all-white confirmation interval in milliseconds")
    parser.add_argument("--loss-probe-ms", type=int, choices=(0, 100, 3000), default=0,
                        help="slow probing interval after a confirmed all-white reading")
    parser.add_argument("--loss-wait-ms", type=int, choices=(0, 3000), default=0,
                        help="braked wait for a valid line after the probe interval")
    parser.add_argument("--with-avoidance", action="store_true",
                        help="add three-sensor avoidance or sonar check if encoder counts are unset")
    parser.add_argument("--encoder-left-counts", type=int,
                        help="measured left encoder counts per wheel revolution (1-65535)")
    parser.add_argument("--encoder-right-counts", type=int,
                        help="measured right encoder counts per wheel revolution (1-65535)")
    parser.add_argument("--encoder-left-sign", type=int, choices=(-1, 1),
                        help="measured left encoder count sign when driving forward (required with counts)")
    parser.add_argument("--encoder-right-sign", type=int, choices=(-1, 1),
                        help="measured right encoder count sign when driving forward (required with counts)")
    args = parser.parse_args()
    if args.loss_wait_ms and not args.loss_probe_ms:
        parser.error("--loss-wait-ms requires a nonzero --loss-probe-ms")
    encoder_counts = (args.encoder_left_counts, args.encoder_right_counts)
    encoder_signs = (args.encoder_left_sign, args.encoder_right_sign)
    if not args.with_avoidance and any(value is not None for value in encoder_counts + encoder_signs):
        parser.error("encoder options require --with-avoidance")
    if (encoder_counts[0] is None) != (encoder_counts[1] is None):
        parser.error("supply both --encoder-left-counts and --encoder-right-counts")
    if (encoder_signs[0] is None) != (encoder_signs[1] is None):
        parser.error("supply both --encoder-left-sign and --encoder-right-sign")
    if any(value is not None and not 1 <= value <= 65535 for value in encoder_counts):
        parser.error("encoder counts must be in 1-65535")
    if args.encoder_left_counts is not None and args.encoder_left_sign is None:
        parser.error("calibrated builds require --encoder-left-sign and --encoder-right-sign")

    avoidance_flags = []
    avoidance_suffix = ""
    if args.with_avoidance:
        avoidance_flags = [
            "-DPA6_AVOIDANCE=1",
            f"-DPA6_ENCODER_LEFT_COUNTS={args.encoder_left_counts or 0}",
            f"-DPA6_ENCODER_RIGHT_COUNTS={args.encoder_right_counts or 0}",
            f"-DPA6_ENCODER_LEFT_SIGN={args.encoder_left_sign or 1}",
            f"-DPA6_ENCODER_RIGHT_SIGN={args.encoder_right_sign or 1}",
        ]
        avoidance_suffix = "_avoidance" if args.encoder_left_counts is not None else "_avoidance_sonar_check"

    motor_pinout = 3 if args.pinout == "r08-ft" else 2
    pinout_slug = "r08_ft" if args.pinout == "r08-ft" else "pa6"

    root = Path(__file__).resolve().parent
    output_dir = args.output_dir.resolve() if args.output_dir else root / "build"
    output_dir.mkdir(parents=True, exist_ok=True)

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
            if args.ch1 not in (side, "both"):
                continue
            name = f"line_follow_auto_{pinout_slug}_ch1_{side}_corner"
            if args.sample_ms == 5:
                name += "_200hz"
            if args.loss_confirm_ms:
                name += f"_loss{args.loss_confirm_ms}ms"
            if args.loss_probe_ms:
                name += f"_probe{args.loss_probe_ms}ms"
            if args.loss_wait_ms:
                name += f"_wait{args.loss_wait_ms}ms"
            name += avoidance_suffix
            subprocess.run(
                [tool("arm-none-eabi-gcc"), "-mcpu=cortex-m3", "-mthumb", "-std=c11",
                 "-Os", "-ffreestanding", "-ffunction-sections", "-fdata-sections",
                 "-Wall", "-Wextra", "-Wconversion", "-Werror", "-nostdlib", "-I.",
                 f"-DMOTOR_PINOUT={motor_pinout}", "-DMOTOR_SLOW_DECAY=1", "-DMOTOR_BRAKE_ON_STOP=1",
                 "-DMOTOR_PWM_LIMIT=340", f"-DCH1_IS_LEFT={ch1_is_left}",
                 f"-DLINE_SAMPLE_MS={args.sample_ms}",
                 f"-DLINE_LOSS_CONFIRM_MS={args.loss_confirm_ms}",
                 f"-DLINE_LOSS_PROBE_MS={args.loss_probe_ms}",
                 f"-DLINE_LOSS_WAIT_MS={args.loss_wait_ms}",
                 *avoidance_flags,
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
