#!/bin/sh
set -eu
cd "$(dirname "$0")"
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
for sketch in velocity_control pid_tuning encoder_stream; do
    "${CXX:-c++}" -std=c++11 -Wall -Wextra -pedantic -Ihost "$sketch.cpp" -o "$build/$sketch"
    "$build/$sketch"
    echo "PASS  $sketch"
done
