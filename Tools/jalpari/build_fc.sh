#!/usr/bin/env bash
# Build Jalpari ArduSub for the CUAV 7-Nano. Output: build/CUAV-7-Nano/bin/ardusub.apj
set -e
# ArduPilot ARM toolchain unpacked in ~/opt (or /opt by install-prereqs)
for d in "$HOME/opt" /opt; do [ -d "$d/gcc-arm-none-eabi-10-2020-q4-major/bin" ] && export PATH="$d/gcc-arm-none-eabi-10-2020-q4-major/bin:$PATH"; done
cd "$(dirname "$0")/../.."
BOARD=${BOARD:-CUAV-7-Nano}
./waf configure --board "$BOARD"
./waf sub
ls -la "build/$BOARD/bin/ardusub.apj"
