#!/usr/bin/env sh
set -eu

cmake -S tests -B build-host -GNinja
cmake --build build-host --parallel
ctest --test-dir build-host --output-on-failure
