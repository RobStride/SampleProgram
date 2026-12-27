#!/usr/bin/env bash
# Host tests only. Run with bash tests/run.sh and GCC 12 or newer on Linux.
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
g++ -std=c++98 -fsyntax-only -Itests/hal -IRS -x c++ Src/main.c
g++ -std=c++98 -O2 -ftrivial-auto-var-init=pattern -Itests/hal -c RS/Robstride01.cpp -o "$build/driver.o"
for file in tests/test_*.cpp; do
    g++ -std=c++17 -O2 -Itests/hal "$file" "$build/driver.o" -o "$build/test"
    "$build/test"
    echo "PASS $file"
done
