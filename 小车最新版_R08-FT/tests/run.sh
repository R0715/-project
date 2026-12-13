#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
flags="-Isrc -std=c11 -Wall -Wextra -Werror -DMOTOR_PINOUT=3 -DMOTOR_PWM_LIMIT=340 -DCH1_IS_LEFT=1 -DLINE_SAMPLE_MS=5 -DLINE_LOSS_CONFIRM_MS=40 -DLINE_LOSS_PROBE_MS=3000 -DLINE_LOSS_WAIT_MS=3000"
avoid="-DPA6_AVOIDANCE=1 -DPA6_ENCODER_LEFT_COUNTS=869 -DPA6_ENCODER_RIGHT_COUNTS=876 -DPA6_ENCODER_LEFT_SIGN=1 -DPA6_ENCODER_RIGHT_SIGN=-1"
# Neither legacy pinouts nor a reversed sensor bar may silently produce a firmware.
printf '#include "car_config.h"\n' | cc -Isrc -E -x c - >/dev/null
for opt in -DMOTOR_PINOUT=1 -DMOTOR_PINOUT=2 -DCH1_IS_LEFT=0; do
    if printf '#include "car_config.h"\n' | cc -Isrc -E -x c "$opt" - >/dev/null 2>&1; then
        echo "Unexpectedly accepted $opt" >&2
        exit 1
    fi
done
echo "PASS R08-FT pinout guards"
for t in auto integrated line_follow obstacle_avoidance rejoin vision_uart pwm pin_check; do
    opts=""
    case $t in
        auto) opts="src/vision_recovery.c" ;;
        integrated) opts="$avoid src/finish_line.c src/obstacle_avoidance.c src/vision_recovery.c" ;;
        obstacle_avoidance|rejoin) opts="src/obstacle_avoidance.c" ;;
        pin_check) opts="$avoid" ;;
        pwm) opts="-Wno-asm-operand-widths src/pwm.c" ;;
    esac
    cc $flags $opts "tests/test_$t.c" src/line_follow.c -lm -o "$out/$t"
    "$out/$t"
    echo "PASS $t"
done
if [ "${1:-}" = --arm ]; then
    for mode in "" "$avoid"; do
        for source in src/*.c; do
            clang --target=arm-none-eabi -mcpu=cortex-m3 -mthumb -ffreestanding -Os \
                $flags $mode -Wconversion -c "$source" -o "$out/$(basename "$source").o"
        done
        echo "PASS Cortex-M3 objects $mode"
    done
fi
