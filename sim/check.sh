#!/usr/bin/env bash
# Build the firmware and the emulator, then run every test.
#
#   sim/check.sh                   build + tests
#   sim/check.sh --gui             build + tests, then open the emulator window
#   sim/check.sh --gui --no-tests  build, then open the window at once
#   sim/check.sh --clean           clean build of the firmware and the core first
#
# Exit code is 0 only when the firmware builds, the core builds and all tests pass.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
ENV=nanoatmega328
GUI=0
CLEAN=0
TESTS=1
for arg in "$@"; do
    case "$arg" in
        --gui) GUI=1 ;;
        --clean) CLEAN=1 ;;
        --no-tests) TESTS=0 ;;
        -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
        *) echo "unknown option: $arg" >&2; exit 2 ;;
    esac
done

step() { printf '\n\033[1;34m== %s\033[0m\n' "$*"; }
fail() { printf '\033[1;31mFAIL: %s\033[0m\n' "$*" >&2; exit 1; }

step "Tools"
PIO="$(command -v pio || true)"
[ -n "$PIO" ] || PIO="$HOME/.platformio/penv/bin/pio"
[ -x "$PIO" ] || fail "PlatformIO not found (pio)"
command -v make >/dev/null || fail "make not found"
command -v gcc >/dev/null || fail "gcc not found"
[ -f /usr/include/simavr/sim_avr.h ] || fail "simavr headers not found: sudo apt install simavr libsimavr-dev"
python3 -c "import pytest" 2>/dev/null || fail "pytest not found: sudo apt install python3-pytest"
if [ "$GUI" = 1 ]; then
    PYGAME_HIDE_SUPPORT_PROMPT=1 python3 -W ignore -c "import pygame" 2>/dev/null || fail "pygame not found: sudo apt install python3-pygame"
fi
echo "pio: $PIO"

step "Firmware ($ENV)"
cd "$ROOT"
[ "$CLEAN" = 1 ] && "$PIO" run -e "$ENV" -t clean >/dev/null
if ! OUT="$("$PIO" run -e "$ENV" 2>&1)"; then
    echo "$OUT" | tail -30
    fail "firmware build failed"
fi
echo "$OUT" | grep -E "src/Gauges.cpp:.*(warning|error)|RAM:|Flash:|SUCCESS" || true

step "Emulator core"
[ "$CLEAN" = 1 ] && make -C "$HERE" clean >/dev/null
make -C "$HERE" || fail "core build failed"

step "Smoke run"
# "|| true": with pipefail an empty grep or head closing the pipe early
# would end the script here without a message
BANNER="$(printf 'speed 0\nwait 100\n' | "$HERE/prelude_sim" ".pio/build/$ENV/firmware.elf" 2>/dev/null \
          | grep -o '"uart":"[^"]*"' | head -1 || true)"
[ -n "$BANNER" ] || fail "no serial output from the firmware"
echo "$BANNER"

if [ "$TESTS" = 1 ]; then
    step "Tests"
    echo "All firmware scenarios run in parallel first (about 45 s, no output meanwhile)..."
    cd "$HERE"
    python3 -m pytest -q tests || fail "tests failed"
    printf '\n\033[1;32mOK: firmware, core and tests\033[0m\n'
else
    printf '\n\033[1;33mTests skipped (--no-tests)\033[0m\n'
fi

if [ "$GUI" = 1 ]; then
    step "Window"
    echo "Space = mode button, D = dimmer, R = restart, Esc = quit"
    exec python3 -W ignore "$HERE/gui.py"
fi
