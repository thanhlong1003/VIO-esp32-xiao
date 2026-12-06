#!/usr/bin/env bash
# Builds the host-side tests with the system C++ compiler (no CMake or ESP-IDF needed).
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
FLAGS="-std=c++17 -O2 -Wall -Wextra -I../components/planar_vo/include -I../components/mavlink_lite/include"
c++ $FLAGS synthetic_test.cpp ../components/planar_vo/src/*.cpp -o build/synthetic_test
c++ $FLAGS mavlink_test.cpp ../components/mavlink_lite/src/*.cpp -o build/mavlink_test
echo "built: host/build/synthetic_test host/build/mavlink_test"
