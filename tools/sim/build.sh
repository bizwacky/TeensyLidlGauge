#!/bin/sh
# Build the virtual gauge (see sim_main.cpp). Needs only a C++17 compiler.
#   tools/sim/build.sh [output-file]      default: tools/sim/build/sim
# SRC_DIR=<dir> builds against another copy of the firmware sources, and
# CXXFLAGS adds flags, which is how the tests build an older firmware.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
src=${SRC_DIR:-"$here/../../src"}
out=${1:-"$here/build/sim"}
mkdir -p "$(dirname "$out")"
set -- "$here/sim_main.cpp" "$src/fram_log.cpp" "$src/fram.cpp" \
    "$src/alarms.cpp" "$src/pdm.cpp" "$src/vehicle_data.cpp"
# The impact-capture store and the motion code came with the IMU: an older
# copy of the sources (built with -DSIM_LEGACY) has neither.
for f in fram_events.cpp motion.cpp; do
    if [ -f "$src/$f" ]; then set -- "$@" "$src/$f"; fi
done
${CXX:-c++} -std=gnu++17 -O1 -Wall -Wextra -Wno-unused-parameter ${CXXFLAGS:-} \
    -I"$here/fake" -I"$src" "$@" -o "$out"
