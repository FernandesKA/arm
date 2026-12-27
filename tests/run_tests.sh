#!/bin/sh
set -eu

ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd "$ROOT"

CC=${CC:-/usr/bin/cc}
mkdir -p build/host-tests

"$CC" -std=c11 -Wall -Wextra -Werror \
  -I Core/Inc \
  tests/test_servo_logic.c Core/Src/servo_logic.c \
  -lm -o build/host-tests/test_servo_logic
./build/host-tests/test_servo_logic

python3 -m unittest discover -s tests -p 'test_*.py' -v
