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

"$CC" -std=c11 -Wall -Wextra -Werror \
  -I tests/stubs -I Core/Inc \
  tests/test_protocol.c Core/Src/servo_protocol.c Core/Src/servo_logic.c \
  -lm -o build/host-tests/test_protocol
./build/host-tests/test_protocol

python3 -m unittest discover -s tests -p 'test_*.py' -v
