#!/usr/bin/env bash
# Makes road_marks_aarch64.so on a Jetson Orin, the only computer that runs it (tools/jetlink/hud_marks.py). It is kept in git because
# a Jetson gets its programs from the comma and need not have a compiler. To be run again whenever core.cc changes.
set -e
cd "$(dirname "$0")"
sum=$(sha256sum core.cc | cut -d ' ' -f 1)
g++ -std=c++17 -O3 -ffast-math -fno-finite-math-only -mcpu=cortex-a78ae -fPIC -Wall -Wextra -DRM_SOURCE="\"$sum\"" -c core.cc -o core.o
g++ -shared -s core.o -o road_marks_aarch64.so      # without -ffast-math, which would change the arithmetic of the whole program
rm core.o
