# Electro-Hydrostatic Actuator

A simulated flight control surface moved by two electro-hydrostatic actuators. In each one a variable-speed motor drives a small pump that moves a hydraulic cylinder. Both push together, watch themselves, and let go when they break.

The project is built in three parts:

1. **One actuator**: motor, pump, oil with entrained air, valves and reservoir, and the current, speed and position loops with pressure feedback.
2. **Two on one surface**: horn linkage, force fight and equalizing, sensor voting, and a monitor that moves a failed lane to bypass.
3. **Heat and spread**: oil temperature over a flight, faults and force fight over randomly drawn actuators, and false alarms.

Project page, with the simulation running live: https://whoistristanwilson.com/electro-hydrostatic-actuator/

## Results

- A runaway motor is switched off in {runawayMs} ms. The surface moves by at most {runawayWorst}° in {draws} random cases, against {runawayFree}° without the monitor.
- Equalizing cuts the largest static force fight from {fightAlone} kN to {fightEven} N, over {fightDraws} random actuators.
- No false alarm in {alarmHours} hours of flying, spread over {alarmDraws} random actuators.
- The position gain has a margin of {gainMargin} to the point where the surface rings on its oil.
- With a dead lane whose bypass valve is stuck shut, its motor weighs {reflected} tonnes at the rod.

## Running It

Needs CMake and a C++17 compiler.

```
cmake -S engine -B build
cmake --build build
./build/eha_tests
./build/act --fault runaway               # break one lane
./build/act --fault runaway --unwatched   # without the monitor
./build/act --fault "seal leak" --load 1500 --log > run.csv
./build/study                             # every study, about a quarter of an hour, or name one
```

Then `python3 tools/export_web_data.py <site page folder> <site projects.json>` writes the page's data and this README from `results/`.

## Layout

- `engine/include/eha/parameters.hpp`: every tunable value
- `engine/src/plant.cpp`: motor, pump, oil, valves, reservoir, linkage and surface
- `engine/src/fluid.cpp`, `engine/include/eha/fluid.hpp`: compressibility with entrained air, and viscosity
- `engine/src/lane_controller.cpp`: control loops, equalizing, sensor choice and the monitor
- `engine/src/actuator.cpp`: both lanes with their sensors, bypass valves and injected faults
- `engine/src/heat.cpp`: losses and the slow temperature model
- `engine/src/measure.cpp`: frequency response, stiffness and the oil column
- `engine/apps`: `act` runs one case, `study` the published studies, `live_web` is the page's interface
- `tests`: {testCount} automated tests
- `tools`: the WebAssembly build and the page's data export
