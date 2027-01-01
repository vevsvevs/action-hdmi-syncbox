#!/bin/sh
# Run from any directory. Only a C++17 compiler is required.
set -eu
cd "$(dirname "$0")"
build=$(mktemp -d ./.hdmi-syncbox.XXXXXXXX)
trap 'rm -rf "$build"' EXIT
for test in test_*.cpp; do
  "${CXX:-c++}" -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror "$test" -o "$build/test"
  "$build/test"
  echo "Passed $test"
done
