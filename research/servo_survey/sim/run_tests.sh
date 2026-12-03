#!/bin/sh
# Build the host simulation of wall_line_follower.ino and run every scenario.
# Usage: sim/run_tests.sh [--strict] [--seeds N] [--trace DIR]
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wno-unused-variable -Wno-unused-but-set-variable -o /tmp/sim_wall sim.cpp
/tmp/sim_wall "$@"
