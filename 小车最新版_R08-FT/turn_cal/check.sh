#!/bin/sh
set -eu
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
cc -std=c11 -Wall -Wextra -Werror cal.c test_cal.c -o "$out/state"
"$out/state"
for t in modes/PIVOT_*.c modes/ARC_*.c; do
    cc -std=c11 -Wall -Wextra -Werror -I../src cal.c test_app.c "$t" -o "$out/app"
    "$out/app"
done
cc -std=c11 -Wall -Wextra -Werror -Wno-asm-operand-widths -I../src test_straight.c -o "$out/straight"
"$out/straight"
python3 -B test_fit.py
python3 -B build.py --check
