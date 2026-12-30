#!/bin/sh
# Build and run the tests on this computer.
set -e
cd "$(dirname "$0")"
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
src=../components/rotator_controller/rotator_core.cpp
for t in test_lsm_check test_as5600 test_rotator_core test_replay; do
   g++ -std=gnu++20 -O1 -Wall -Wextra -fsanitize=address,undefined -o "$out/$t" "$t.cpp" $src
   "$out/$t"
done
