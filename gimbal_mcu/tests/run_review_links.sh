#!/bin/bash
# Builds and runs the link review cases. A FAIL is a confirmed defect.
set -e
cd "$(dirname "$0")/../.."
build=${BUILD:-build/gimbal_mcu/review}
mkdir -p "$build"
g++ -std=gnu++17 -Wall -Wextra -fno-exceptions -fno-rtti -Iinclude -g -O1 -fsanitize=address,undefined \
    -DGIMBAL_ALGORITHM_PID_MIN gimbal_mcu/tests/review_links.cpp gimbal_mcu/protocols/*.cpp gimbal_mcu/core/*.cpp \
    gimbal_mcu/boards/sim_a8/profile.cpp -o "$build/review_links" -lm
"$build/review_links" "$@"
