#!/bin/sh
# Compiles the simulation to WebAssembly for the project page. Needs Emscripten.
# Usage: tools/build_web.sh <output folder>
set -e
cd "$(dirname "$0")/.."
emcc -O3 -std=c++17 -ffp-contract=off -Iengine/include engine/apps/live_web.cpp engine/src/fluid.cpp engine/src/plant.cpp engine/src/lane_controller.cpp engine/src/actuator.cpp \
  -s MODULARIZE=1 -s EXPORT_NAME=ActuatorEngine -s ALLOW_MEMORY_GROWTH=1 -s FILESYSTEM=0 -s DYNAMIC_EXECUTION=0 -s ENVIRONMENT=web,node \
  -s EXPORTED_FUNCTIONS=_live_create,_live_command,_live_load,_live_break,_live_bypass,_live_offset,_live_equalize,_live_step,_live_state \
  -s EXPORTED_RUNTIME_METHODS=HEAPF32 -o "$1/actuator-engine.js"
ls -la "$1"/actuator-engine.*
